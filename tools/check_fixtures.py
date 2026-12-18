#!/usr/bin/env python3
"""Runs `rfl check` on every recording in fixtures/manifest.json and compares
the findings with the ones the manifest expects. Also runs each check twice to
confirm the report is byte-for-byte the same.
"""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RFL = ROOT / "target" / "release" / "rfl"


def main():
    if not RFL.exists():
        raise SystemExit("build first: cargo build --release")
    manifest = json.loads((ROOT / "fixtures" / "manifest.json").read_text())
    bad = 0
    for name, expected in manifest.items():
        cmd = [RFL, "check", "--json", ROOT / "fixtures" / name]
        res = subprocess.run(cmd, capture_output=True, text=True)
        again = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode not in (0, 1):
            bad += 1
            print(f"FAIL {name}: rfl exited with {res.returncode}: {res.stderr.strip()}")
            continue
        got = sorted(f["code"] for f in json.loads(res.stdout)["findings"])
        problems = []
        if got != sorted(expected):
            problems.append(f"expected {sorted(expected)}, got {got}")
        if res.stdout != again.stdout:
            problems.append("two runs gave different reports")
        if (res.returncode == 1) != bool(got):
            problems.append(f"exit code {res.returncode} does not match the findings")
        if problems:
            bad += 1
            print(f"FAIL {name}: " + "; ".join(problems))
        else:
            print(f"ok   {name}: {got or 'no findings'}")
    print(f"{len(manifest) - bad} of {len(manifest)} recordings give the expected findings")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
