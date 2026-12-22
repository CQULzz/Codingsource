"""Read-only coverage audit for the two paired CDR ZIP layouts, without ROS.

Version 1 is the initial observation. N intervals require N+1 measured poses
and N+1 observations. A terminal command receipt is checked by the outer
execution audit, never inferred from the presence of a terminal observation.
"""
from argparse import ArgumentParser
from hashlib import sha256
import json
from math import atan2, dist, isfinite, remainder, tau
from pathlib import Path
from struct import calcsize, unpack
from zipfile import ZipFile

import numpy as np

TICK = 100_000_000
SIZE, CELL = 241, .04
HT, ODOM = "/scout/ht", "/scout/odom"
EPS = 1.e-7


def require(ok, message):
    if not ok:
        raise ValueError(message)


def unique(items):
    obj = dict(items)
    require(len(obj) == len(items), "duplicate JSON key")
    return obj


def digest(path):
    h = sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


class CDR:
    """Little-endian CDR1. Alignment starts after the encapsulation header."""
    def __init__(self, raw, ns):
        require(raw[:4] == b"\0\1\0\0", "expected CDR_LE")
        self.data = memoryview(raw)[4:]
        self.at = 0
        sec, nano = self.number("i"), self.number("I")
        require(nano < 10**9 and sec * 10**9 + nano == ns and self.string() == "map",
                f"CDR stamp/frame mismatch at {ns}")

    def take(self, n):
        start = self.at
        self.at += n
        require(self.at <= len(self.data), "short CDR message")
        return self.data[start:self.at]

    def number(self, code):
        width = calcsize("<" + code)
        self.at += -self.at % width
        return unpack("<" + code, self.take(width))[0]

    def string(self):
        raw = bytes(self.take(self.number("I")))
        require(raw.endswith(b"\0") and b"\0" not in raw[:-1], "bad CDR string")
        return raw[:-1].decode("utf8")


def same_pose(a, b):
    return (dist(a[:2], b[:2]) < EPS and isfinite(a[2]) and isfinite(b[2])
            and abs(remainder(a[2]-b[2], tau)) < EPS)


def check_odom(raw, ns, entity):
    c = CDR(raw, ns)
    require(c.string() == "base_footprint", "bad odom child frame")
    x, y, z, qx, qy, qz, qw = (c.number("d") for _ in range(7))
    require(abs(qx*qx + qy*qy + qz*qz + qw*qw - 1.) < 1.e-6 and
            c.at + (36+6+36)*8 == len(c.data), "invalid odometry")
    yaw = atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
    require(same_pose((x, y, yaw), entity["odom_xyyaw"]) and abs(z-entity["z"]) < EPS,
            f"CDR odometry disagrees with entity at {ns}")


def measured(raw, ns):
    """Return two world index arrays. The wire runs along -x first, then -y."""
    c = CDR(raw, ns)
    res, lx, ly, x, y, z, qx, qy, qz, qw = (c.number("d") for _ in range(10))
    require((res, lx, ly, qx, qy, qz, qw) == (CELL, SIZE*CELL, SIZE*CELL, 0., 0., 0., 1.)
            and all(isfinite(v) for v in (x, y, z)) and
            all(abs(v/CELL-round(v/CELL)) < 1.e-5 for v in (x, y)), "unaligned HT geometry")
    keys = [c.string() for _ in range(c.number("I"))]
    basic = [c.string() for _ in range(c.number("I"))]
    require(len(set(keys)) == len(keys) == c.number("I") and basic == ["h"]
            and {"me", "h", "ph", "ob"} <= set(keys), "bad HT layer metadata")
    arrays = {}
    for key in keys:
        dims = [(c.string(), c.number("I"), c.number("I")) for _ in range(c.number("I"))]
        require(dims == [("column_index", SIZE, SIZE**2), ("row_index", SIZE, SIZE)] and
                c.number("I") == 0 and c.number("I") == SIZE**2, "unexpected HT layout")
        data = c.take(4 * SIZE**2)
        if key in ("me", "h", "ob", "ph", "fresh", "hard", "expired"):
            arr = np.frombuffer(data, dtype="<f4").reshape(SIZE, SIZE)
            if key != "h":
                require(np.all((arr == 0) | (arr == 1)), "nonbinary HT mask")
                arr = arr.astype(bool)
            arrays[key] = arr
    require(c.number("H") == c.number("H") == 0 and c.at == len(c.data), "HT buffer/trailer")
    me = arrays["me"]
    require(not (me & (~arrays["ph"] | arrays["ob"] | ~np.isfinite(arrays["h"]))).any()
            and not (arrays.get("fresh", False) & ~me).any()
            and not (arrays.get("hard", False) & ~arrays["ob"]).any()
            and not (arrays.get("expired", False) & (me | arrays["ob"])).any(), "invalid HT support")
    j, i = np.nonzero(me)
    return round(x/CELL) + SIZE//2 - i, round(y/CELL) + SIZE//2 - j


def check_trajectory(trajectory):
    for version, row in enumerate(trajectory, 1):
        ns = version*TICK
        require(row["stamp_ns"] == ns and same_pose(row["odom_xyyaw"], (row["x"], row["y"], row["yaw"])),
                f"entity time/pose mismatch at v{version}")
        if version == 1:
            require(row.get("source_version") is None and row.get("source_status") is None, "initial source")
            continue
        require(row["source_version"] == version-1 and row["nav_ack_ns"] == ns-TICK,
                f"source version/ack mismatch at v{version}")
        status = row.get("source_status")
        if status is not None:
            require(status["version"] == version-1 and status["stamp_ns"] == ns-TICK and
                    (not status["ok"] or row["source_plan_ns"] == ns-TICK) and
                    same_pose(status["measured_pose"], trajectory[version-2]["odom_xyyaw"]),
                    f"source status mismatch at v{version}")


def index_frames(index, n_entities):
    require(index["tick_ns"] == TICK, "wrong observation period")
    frames = {}
    names = set()
    for key, pair in index["frames"].items():
        ns = int(key)
        require(str(ns) == key and ns > 0 and ns % TICK == 0 and ns <= n_entities*TICK,
                "observation without an entity at its stamp")
        require(pair.keys() <= {HT, ODOM}, "unexpected observation topic")
        v = ns//TICK
        frames[v] = pair
        for topic, item in pair.items():
            if "expected_count" in index:
                require(item["topic"] == topic and item["stamp_ns"] == ns and
                        item["name"] == f"{ns}/{topic.split('/')[-1]}.cdr" and
                        type(item["seq"]) is int and item["seq"] > 0 and item["received_ns"] > 0,
                        "inconsistent observation index entry")
            require(item["name"] not in names, "duplicate CDR member reference")
            names.add(item["name"])
    prefix = 0
    while len(frames.get(prefix+1, {})) == 2:
        prefix += 1
    total = sum(len(row) == 2 for row in frames.values())
    require(prefix == index["count"] and total == index.get("total_pairs", index["count"]),
            "archive prefix/total mismatch")
    if "expected_count" in index:
        n = index["expected_count"]
        require(n >= max(frames, default=0) and index["continuous_pairs"] == prefix
                and index["paired_frames"] == total, "incorrect declared observation counts")
        for topic in (HT, ODOM):
            absent = [v*TICK for v in range(1, n+1) if topic not in frames.get(v, {})]
            require(absent == index["missing_ns"][topic] and
                    index["counts"].get(topic, 0) == n-len(absent), "incorrect declared observation loss")
    return frames, names, prefix


def payload(archive, item):
    name = item["name"]
    require(archive.getinfo(name).file_size == item["bytes"], f"CDR size mismatch: {name}")
    raw = archive.read(name)
    require(sha256(raw).hexdigest() == item["sha256"], f"CDR digest mismatch: {name}")
    return raw


def audit_observations(index_path, archive_path, trajectory, *, intervals=1200):
    """Check every pair, accumulate only the uninterrupted prefix, never pad gaps.

    Malformed indices, altered bytes and inconsistent poses raise ValueError.
    A valid short archive or a declared gap returns complete=False. The final
    observation needs its own CDR, but no motion or next pose after it.
    """
    require(type(intervals) is int and intervals > 0, "invalid interval count")
    expected = intervals+1
    index_raw = Path(index_path).read_bytes()
    index = json.loads(index_raw, object_pairs_hook=unique)
    archive_path = Path(archive_path)
    check_trajectory(trajectory)
    frames, names, prefix = index_frames(index, len(trajectory))
    archive_hash = digest(archive_path)
    require(archive_hash == index["sha256"] and archive_path.stat().st_size == index["compressed_bytes"],
            "archive digest/size mismatch")
    counts, rejected = [], []
    cells = set()
    compared = 0
    with ZipFile(archive_path) as archive:
        members = archive.namelist()
        require(len(members) == len(names) and set(members) == names, "CDR member list mismatch")
        if "expected_count" in index:
            seq = sorted((entry["seq"], entry["name"]) for pair in frames.values() for entry in pair.values())
            require(len({n for n, _ in seq}) == len(seq) and [name for _, name in seq] == members,
                    "CDR sequence mismatch")
        for v in sorted(frames):
            pair, ns = frames[v], v*TICK
            if ODOM in pair:
                check_odom(payload(archive, pair[ODOM]), ns, trajectory[v-1])
            if HT in pair:
                x, y = measured(payload(archive, pair[HT]), ns)
            if v > prefix:
                continue
            cells.update(zip(x.tolist(), y.tolist()))
            counts.append(len(cells))
            status = trajectory[v].get("source_status") if v < len(trajectory) else None
            if status is not None:
                if not status["ok"]:
                    rejected.append(v)
                require(status["measured_cells"] == len(cells) and
                        abs(status["measured_m2"] - len(cells)/625) < 1.e-7,
                        f"measured coverage mismatch at v{v}")
                compared += 1
    total = sum(len(row) == 2 for row in frames.values())
    complete = prefix == len(trajectory) == expected == index.get("expected_count", expected)
    return dict(complete=complete, intervals=intervals, expected_count=expected,
                cell_counts=counts, paired_count=prefix, total_pairs=total,
                entity_count=len(trajectory), archive_sha256=archive_hash,
                index_sha256=sha256(index_raw).hexdigest(), tick_ns=TICK,
                right_censored=prefix < expected,
                first_missing_version=prefix+1 if prefix < expected else None,
                last_observed_version=prefix or None, observed_intervals=max(0, prefix-1),
                overrun_entities=max(0, len(trajectory)-expected),
                missing_cdr_versions=[v for v in range(1, len(trajectory)+1) if len(frames.get(v, {})) < 2],
                partial_topics={str(v):sorted(pair) for v,pair in frames.items() if len(pair) < 2},
                checked_after_gap=total-prefix, compared_embedded_status=compared,
                rejected_versions_with_embedded_status=rejected)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path)
    parser.add_argument("--intervals", type=int, default=1200)
    args = parser.parse_args()
    with (args.index.parent/"trajectory.jsonl").open() as stream:
        track = [json.loads(line, object_pairs_hook=unique) for line in stream]
    result = audit_observations(args.index, args.index.with_suffix(".zip"), track, intervals=args.intervals)
    print(json.dumps(result, allow_nan=False, separators=(",", ":")))
