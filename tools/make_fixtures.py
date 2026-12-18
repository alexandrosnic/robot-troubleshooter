#!/usr/bin/env python3
"""Writes the test recordings into fixtures/.

Two kinds:
  fixtures/*.mcap         one small robot recording per fault, plus healthy ones.
                          fixtures/manifest.json lists the findings each must give.
  fixtures/random/*.mcap  messages of random types with random values, to compare
                          the decoder against the reference library.

The `mcap` and `mcap-ros2-support` packages are used only to write these files.
Everything is generated from fixed seeds, so two runs give the same files.
"""

import argparse
import json
import math
import random
import re
import struct
from pathlib import Path

from mcap.writer import CompressionType
from mcap_ros2._dynamic import serialize_dynamic
from mcap_ros2.writer import Writer

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "fixtures"
SEP = "=" * 80
T0 = 1_700_000_000 * 10**9  # start of every recording, in nanoseconds
DURATION = 10.0

DEFS = {
    "builtin_interfaces/Time": "int32 sec\nuint32 nanosec",
    "std_msgs/Header": "builtin_interfaces/Time stamp\nstring frame_id",
    "std_msgs/String": "string data",
    "geometry_msgs/Vector3": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Point": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Quaternion": "float64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1",
    "geometry_msgs/Transform": "Vector3 translation\nQuaternion rotation",
    "geometry_msgs/TransformStamped": "std_msgs/Header header\nstring child_frame_id\nTransform transform",
    "geometry_msgs/Twist": "Vector3 linear\nVector3 angular",
    "geometry_msgs/Pose": "Point position\nQuaternion orientation",
    "geometry_msgs/PoseWithCovariance": "Pose pose\nfloat64[36] covariance",
    "geometry_msgs/TwistWithCovariance": "Twist twist\nfloat64[36] covariance",
    "tf2_msgs/TFMessage": "geometry_msgs/TransformStamped[] transforms",
    "sensor_msgs/LaserScan": (
        "# Single scan from a planar laser range-finder\n"
        "std_msgs/Header header\nfloat32 angle_min\nfloat32 angle_max\nfloat32 angle_increment\n"
        "float32 time_increment\nfloat32 scan_time\nfloat32 range_min\nfloat32 range_max\n"
        "float32[] ranges\nfloat32[] intensities"
    ),
    "sensor_msgs/Imu": (
        "std_msgs/Header header\ngeometry_msgs/Quaternion orientation\nfloat64[9] orientation_covariance\n"
        "geometry_msgs/Vector3 angular_velocity\nfloat64[9] angular_velocity_covariance\n"
        "geometry_msgs/Vector3 linear_acceleration\nfloat64[9] linear_acceleration_covariance"
    ),
    "nav_msgs/Odometry": (
        "std_msgs/Header header\nstring child_frame_id\n"
        "geometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist"
    ),
}

PRIMITIVES = [
    "bool", "byte", "char", "int8", "uint8", "int16", "uint16", "int32", "uint32",
    "int64", "uint64", "float32", "float64", "string",
]


def field_types(text):
    """Yields the base type of every field line in a definition."""
    for line in text.splitlines():
        line = line.split("#")[0].strip()
        if line and "=" not in line.split()[1]:
            yield re.split(r"[\[<]", line.split()[0])[0]


def schema_text(name, defs=DEFS):
    """The definition of `name` followed by everything it depends on."""
    order, todo = [], [name]
    while todo:
        cur = todo.pop(0)
        if cur in order:
            continue
        order.append(cur)
        pkg = cur.split("/")[0]
        for base in field_types(defs[cur]):
            if base not in PRIMITIVES:
                todo.append(base if "/" in base else f"{pkg}/{base}")
    parts = [defs[name]]
    for dep in order[1:]:
        parts.append(f"{SEP}\nMSG: {dep}\n{defs[dep]}")
    return "\n".join(parts) + "\n"


def full_name(name):
    pkg, ty = name.split("/")
    return f"{pkg}/msg/{ty}"


def qos_words(reliability, durability):
    return (
        f"- history: keep_last\n  depth: 10\n  reliability: {reliability}\n  durability: {durability}\n"
        "  deadline:\n    sec: 0\n    nsec: 0\n  lifespan:\n    sec: 0\n    nsec: 0\n"
        "  liveliness: automatic\n  liveliness_lease_duration:\n    sec: 0\n    nsec: 0\n"
        "  avoid_ros_namespace_conventions: false\n"
    )


def qos_numbers(reliability, durability):
    """The form older recorders (Humble) write."""
    rel = {"reliable": 1, "best_effort": 2}[reliability]
    dur = {"transient_local": 1, "volatile": 2}[durability]
    return (
        f"- history: 3\n  depth: 0\n  reliability: {rel}\n  durability: {dur}\n"
        "  deadline:\n    sec: 9223372036\n    nsec: 854775807\n"
        "  liveliness: 1\n  avoid_ros_namespace_conventions: false\n"
    )


class Bag:
    def __init__(self, path, compression=CompressionType.ZSTD, qos=qos_words, defs=DEFS):
        self.file = open(path, "wb")
        self.writer = Writer(self.file, chunk_size=16 * 1024, compression=compression)
        self.qos = qos
        self.defs = defs
        self.schemas = {}
        self.channels = {}
        self.pending = []

    def schema(self, type_name):
        """Returns (schema, encoder) for a type, registering it on first use."""
        if type_name not in self.schemas:
            schema = self.writer.register_msgdef(full_name(type_name), schema_text(type_name, self.defs))
            encoder = serialize_dynamic(schema.name, schema.data.decode())[schema.name]
            self.schemas[type_name] = (schema, encoder)
        return self.schemas[type_name]

    def declare(self, topic, type_name, profiles=(("reliable", "volatile"),), key=None):
        """Creates the topic, as a recorder does when it first sees it."""
        schema, encoder = self.schema(type_name)
        meta = {"offered_qos_profiles": "".join(self.qos(r, d) for r, d in profiles)}
        channel = self.writer._writer.register_channel(
            topic=topic, message_encoding="cdr", schema_id=schema.id, metadata=meta
        )
        self.channels[key or topic] = (channel, encoder)

    def add(self, key, t, msg):
        self.pending.append((t, len(self.pending), key, msg))

    def close(self):
        for t, seq, key, msg in sorted(self.pending, key=lambda p: (p[0], p[1])):
            channel, encoder = self.channels[key]
            self.writer._writer.add_message(
                channel_id=channel, log_time=t, publish_time=t, sequence=seq, data=encoder(msg)
            )
        self.writer.finish()
        self.file.close()


def stamp(t):
    return {"sec": t // 10**9, "nanosec": t % 10**9}


def header(t, frame):
    return {"stamp": stamp(t), "frame_id": frame}


def transform(t, parent, child):
    return {
        "header": header(t, parent),
        "child_frame_id": child,
        "transform": {"translation": {"x": 0.1, "y": 0.0, "z": 0.2}, "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
    }


def ticks(rate, start=0.0, end=DURATION):
    n = int(round((end - start) * rate))
    return [T0 + int(round((start + i / rate) * 1e9)) for i in range(n)]


def robot(path, compression=CompressionType.ZSTD, qos=qos_words, **k):
    """Writes a 10 s recording of a small mobile robot. Keyword arguments break one thing."""
    bag = Bag(path, compression, qos)
    lag = 2_000_000  # a message is recorded 2 ms after it was stamped

    if not k.get("no_tf"):
        bag.declare("/tf_static", "tf2_msgs/TFMessage", [("reliable", "transient_local")])
        bag.declare("/tf", "tf2_msgs/TFMessage")
        static = k.get("static_edges", [("base_link", "laser"), ("base_link", "imu_link")])
        bag.add("/tf_static", T0, {"transforms": [transform(T0, p, c) for p, c in static]})
        moving = [("map", "odom"), ("odom", "base_link")] + k.get("extra_tf", [])
        for t in ticks(20):
            bag.add("/tf", t, {"transforms": [transform(t - lag, p, c) for p, c in moving]})

    bag.declare("/scan", "sensor_msgs/LaserScan", [("best_effort", "volatile")])
    for t in ticks(10, end=k.get("scan_stops_at", DURATION)):
        bag.add("/scan", t, {
            "header": header(t - lag, k.get("scan_frame", "laser")),
            "angle_min": -1.57, "angle_max": 1.57, "angle_increment": 0.0175,
            "time_increment": 0.0, "scan_time": 0.1, "range_min": 0.1, "range_max": 12.0,
            "ranges": [1.0 + 0.01 * i for i in range(180)], "intensities": [],
        })

    bag.declare("/imu", "sensor_msgs/Imu", [("best_effort", "volatile")])
    gap = k.get("imu_gap", (0, 0))
    for t in ticks(100):
        if gap[0] <= (t - T0) / 1e9 < gap[1]:
            continue
        head = header(0 if k.get("imu_zero_stamps") else t - lag, "imu_link")
        bag.add("/imu", t, {
            "header": head,
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            "orientation_covariance": [0.0] * 9,
            "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.01},
            "angular_velocity_covariance": [0.0] * 9,
            "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.81},
            "linear_acceleration_covariance": [0.0] * 9,
        })

    bag.declare("/odom", "nav_msgs/Odometry")
    for t in ticks(50):
        # With simulation time, stamps count from the start of the simulation.
        stamped = (t - T0) + 100 * 10**9 if k.get("odom_sim_time") else t - lag
        bag.add("/odom", t, {
            "header": header(stamped, "odom"),
            "child_frame_id": "base_link",
            "pose": {"pose": {"position": {"x": 1.0, "y": 2.0, "z": 0.0}, "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}, "covariance": [0.0] * 36},
            "twist": {"twist": {"linear": {"x": 0.2, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.1}}, "covariance": [0.0] * 36},
        })

    profiles = [("reliable", "volatile")]
    if k.get("cmd_vel_two_publishers"):
        profiles.append(("best_effort", "volatile"))
    bag.declare("/cmd_vel", "geometry_msgs/Twist", profiles)
    for t in ticks(10):
        bag.add("/cmd_vel", t, {"linear": {"x": 0.2, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.1}})

    if k.get("cmd_vel_second_type"):
        bag.declare("/cmd_vel", "std_msgs/String", key="cmd_vel_text")
        for t in ticks(10):
            bag.add("cmd_vel_text", t + 1, {"data": "forward"})

    if k.get("silent_topic"):
        bag.declare("/bumper", "std_msgs/String")

    bag.close()


# File name -> (keyword arguments for robot(), findings the checks must give).
FAULTS = {
    "healthy": ({}, []),
    "healthy_lz4": ({"compression": CompressionType.LZ4}, []),
    "healthy_uncompressed": ({"compression": CompressionType.NONE}, []),
    "healthy_old_qos": ({"qos": qos_numbers}, []),
    "tf_two_parents": ({"extra_tf": [("map", "base_link")]}, ["TF_MULTIPLE_PARENTS"]),
    "tf_loop": ({"extra_tf": [("base_link", "map")]}, ["TF_LOOP"]),
    "tf_disconnected": ({"static_edges": [("base", "laser"), ("base_link", "imu_link")]}, ["TF_DISCONNECTED"]),
    "frame_not_in_tf": ({"scan_frame": "lidar_link"}, ["FRAME_NOT_IN_TF"]),
    "no_tf": ({"no_tf": True}, ["NO_TF_RECORDED"]),
    "topic_silent": ({"silent_topic": True}, ["TOPIC_SILENT"]),
    "topic_stopped": ({"scan_stops_at": 4.0}, ["TOPIC_STOPPED"]),
    "topic_gaps": ({"imu_gap": (3.0, 5.0)}, ["TOPIC_GAPS"]),
    "clock_mixed": ({"odom_sim_time": True}, ["CLOCK_MIXED"]),
    "stamp_zero": ({"imu_zero_stamps": True}, ["STAMP_ZERO"]),
    "qos_mixed": ({"cmd_vel_two_publishers": True}, ["QOS_MIXED_PUBLISHERS"]),
    "type_conflict": ({"cmd_vel_second_type": True}, ["TYPE_CONFLICT"]),
}


# ---- random messages -------------------------------------------------------

INT_RANGE = {
    "byte": (0, 255), "char": (0, 255), "int8": (-128, 127), "uint8": (0, 255),
    "int16": (-2**15, 2**15 - 1), "uint16": (0, 2**16 - 1),
    "int32": (-2**31, 2**31 - 1), "uint32": (0, 2**32 - 1),
    "int64": (-2**63, 2**63 - 1), "uint64": (0, 2**64 - 1),
}
LETTERS = "abcXYZ 0189_/-éжß日本"


def random_type(rng, defs, pkg, depth):
    """Adds a new random message type to `defs` and returns its fields."""
    name = f"{pkg}/T{len(defs)}"
    defs[name] = ""  # reserve the name
    fields, lines = [], ["# generated", "int32 SOME_CONSTANT=5"]
    for i in range(rng.randint(0, 6)):
        if depth < 3 and rng.random() < 0.3:
            base, sub = random_type(rng, defs, pkg, depth + 1)
            written = base if rng.random() < 0.5 else base.split("/")[1]
        else:
            base, sub = rng.choice(PRIMITIVES), None
            written = base + ("<=8" if base == "string" and rng.random() < 0.2 else "")
        arity = rng.choice(["one", "one", "fixed", "seq", "bounded"])
        size = rng.randint(1, 4)
        suffix = {"one": "", "fixed": f"[{size}]", "seq": "[]", "bounded": "[<=4]"}[arity]
        default = " 3" if arity == "one" and base == "int32" and rng.random() < 0.3 else ""
        lines.append(f"{written}{suffix} f{i}{default}  # field {i}")
        fields.append((f"f{i}", base, sub, arity, size))
    defs[name] = "\n".join(lines)
    return name, fields


def random_scalar(rng, base):
    if base == "bool":
        return rng.random() < 0.5
    if base in INT_RANGE:
        lo, hi = INT_RANGE[base]
        return rng.choice([lo, hi, 0, rng.randint(lo, hi)])
    if base == "float32":
        v = rng.choice([0.0, 1.5, -2.25, rng.uniform(-1e6, 1e6), math.inf])
        return struct.unpack("<f", struct.pack("<f", v))[0]
    if base == "float64":
        return rng.choice([0.0, -0.0, rng.uniform(-1e12, 1e12), rng.random(), math.inf, -math.inf, math.nan])
    return "".join(rng.choice(LETTERS) for _ in range(rng.choice([0, 1, 3, 8])))


def random_value(rng, base, sub, arity, size):
    def one():
        return {n: random_value(rng, b, s, a, z) for n, b, s, a, z in sub} if sub is not None else random_scalar(rng, base)

    if arity == "one":
        return one()
    n = size if arity == "fixed" else rng.randint(0, 4)
    values = [one() for _ in range(n)]
    return bytes(values) if base in ("byte", "char", "uint8") else values


def random_bag(path, seed):
    rng = random.Random(seed)
    defs = dict(DEFS)
    compression = rng.choice([CompressionType.ZSTD, CompressionType.LZ4, CompressionType.NONE])
    bag = Bag(path, compression, defs=defs)
    t = T0
    for i in range(5):
        name, fields = random_type(rng, defs, f"pkg{i}", 0)
        bag.declare(f"/random/t{i}", name)
        for _ in range(20):
            t += rng.randint(1, 10**7)
            bag.add(f"/random/t{i}", t, {n: random_value(rng, b, s, a, z) for n, b, s, a, z in fields})
    bag.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--random", type=int, default=50, help="number of random-message recordings (default 50)")
    args = ap.parse_args()

    (OUT / "random").mkdir(parents=True, exist_ok=True)
    manifest = {}
    for name, (knobs, expected) in FAULTS.items():
        robot(OUT / f"{name}.mcap", **knobs)
        manifest[f"{name}.mcap"] = expected

    # A recording whose end is missing, as after a crash or a full disk.
    whole = (OUT / "healthy_uncompressed.mcap").read_bytes()
    (OUT / "cut_off.mcap").write_bytes(whole[: int(len(whole) * 0.6)])
    manifest["cut_off.mcap"] = []

    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    for i in range(args.random):
        random_bag(OUT / "random" / f"random_{i:03}.mcap", seed=i)
    print(f"wrote {len(manifest)} robot recordings and {args.random} random ones to {OUT}")


if __name__ == "__main__":
    main()
