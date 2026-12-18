#!/usr/bin/env python3
"""Checks that `rfl dump` decodes every message exactly like the reference library.

Reads each recording twice: once with rfl, once with the `mcap` and
`mcap-ros2-support` packages, and compares topic, times, type and every field.

usage: compare_decode.py [recording ...]     (default: every file under fixtures/)
"""

import json
import math
import subprocess
import sys
from pathlib import Path

from mcap.reader import NonSeekingReader
from mcap_ros2.decoder import DecoderFactory

ROOT = Path(__file__).resolve().parent.parent
RFL = ROOT / "target" / "release" / "rfl"


def plain(v):
    """Turns a decoded message into plain lists and dicts, as JSON would hold it."""
    if hasattr(v, "__slots__"):
        return {name: plain(getattr(v, name)) for name in v.__slots__}
    if isinstance(v, (bytes, bytearray)):
        return list(v)
    if isinstance(v, (list, tuple)) or type(v).__name__ == "array":
        return [plain(x) for x in v]
    if isinstance(v, float) and not math.isfinite(v):
        return None  # JSON has no infinity or not-a-number
    return v


def reference(path):
    """Messages in file order. A file that is cut off gives what came before the cut."""
    out = []
    with open(path, "rb") as f:
        reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()])
        try:
            for schema, channel, message, decoded in reader.iter_decoded_messages(log_time_order=False):
                out.append({
                    "topic": channel.topic,
                    "log_time": message.log_time,
                    "publish_time": message.publish_time,
                    "sequence": message.sequence,
                    "type": schema.name,
                    "msg": plain(decoded),
                })
        except Exception as e:  # the reference stops with an error at a cut-off end
            print(f"  note: reference reader stopped early on {path.name}: {type(e).__name__}")
    return out


def ours(path):
    res = subprocess.run([RFL, "dump", path], capture_output=True, text=True)
    if res.returncode != 0:
        raise SystemExit(f"rfl dump failed on {path}: {res.stderr}")
    return [json.loads(line) for line in res.stdout.splitlines()]


def main():
    paths = [Path(p) for p in sys.argv[1:]] or sorted((ROOT / "fixtures").rglob("*.mcap"))
    if not RFL.exists():
        raise SystemExit("build first: cargo build --release")
    bad = messages = 0
    for path in paths:
        want, got = reference(path), ours(path)
        messages += len(got)
        if want == got:
            continue
        bad += 1
        print(f"DIFFERENT {path}: reference has {len(want)} messages, rfl has {len(got)}")
        for i, (w, g) in enumerate(zip(want, got)):
            if w != g:
                print(f"  first difference at message {i}:\n    reference: {json.dumps(w)[:600]}\n    rfl:       {json.dumps(g)[:600]}")
                break
    print(f"{len(paths) - bad} of {len(paths)} recordings decode identically ({messages} messages)")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
