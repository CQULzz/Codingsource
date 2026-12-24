"""Compare paired Scout launch logs over the same completed control window."""
import argparse
import json
from pathlib import Path
import re

import numpy as np


def without_times(value):
    if isinstance(value, dict):
        return {k: without_times(v) for k, v in value.items()
                if k not in ("map_ms", "planner_ms", "scoring_ms", "wall_ns")}
    if isinstance(value, list):
        return [without_times(v) for v in value]
    return value


def frequency(times):
    stamps = times[3:]  # the first three observations still count for equivalence
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("non-increasing wall clock")
    return (len(stamps)-1) * 1.e9 / (stamps[-1]-stamps[0])


def latency(values):
    return dict(zip(("median", "mean", "p95", "max"),
                    map(float, (np.median(values), np.mean(values),
                                np.percentile(values, 95), max(values)))))


def read(directory, mode, count):
    with (directory / (mode + ".jsonl")).open() as stream:
        events = [r for r in map(json.loads, stream) if r["topic"] == "navigation_status"]
    rows = [r["result"] for r in events[:count]]
    if len(rows) != count or [r["version"] for r in rows] != list(range(1, count+1)):
        raise ValueError("incomplete navigation window")
    report = dict(navigation_hz=frequency([r["received_ns"] for r in events[:count]]),
                  navigation_ms=latency([r["map_ms"]+r["planner_ms"] for r in rows[3:]]))
    evidence = {"navigation": without_times(rows)}
    if mode == "replay":
        pattern = re.compile(r"\[INFO\] \[(\d+)\.(\d{9})\] \[scout_perception\]: (\{.*\})")
        ack = []
        with (directory / "replay.log").open() as stream:
            for line in stream:
                match = pattern.search(line)
                if match:
                    message = json.loads(match[3])
                    if "process_to_ack_ms" in message:
                        ack.append((int(match[1]+match[2]), message))
        ack = ack[:count]
        if [(a["frame"], a["ack_ns"]) for _, a in ack] != [
                (r["version"], r["stamp_ns"]) for r in rows]:
            raise ValueError("missing or mismatched acknowledgement")
        report.update(ack_hz=frequency([t for t, _ in ack]),
                      process_to_ack_ms=latency([a["process_to_ack_ms"] for _, a in ack[3:]]))
    else:
        with (directory / "exploration-sim" / "trajectory.jsonl").open() as stream:
            poses = list(map(json.loads, stream))[:count+1]
        if len(poses) != count+1:
            raise ValueError("missing entity readback")
        for pose, result, following in zip(poses, rows, poses[1:]):
            if (pose["stamp_ns"] != result["stamp_ns"] or
                    following["source_version"] != result["version"] or
                    following["nav_ack_ns"] != result["stamp_ns"]):
                raise ValueError("control receipt does not match the preceding observation")
        report["entity_hz"] = frequency([r["wall_ns"] for r in poses])
        evidence["entity"] = without_times(poses)
    return report, evidence


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=("replay", "exploration"))
    p.add_argument("before", type=Path)
    p.add_argument("after", type=Path)
    p.add_argument("--frames", required=True, type=int, help="common navigation version count")
    args = p.parse_args()
    if args.frames < 5:
        p.error("need at least two samples after three warm-up frames")
    before, reference = read(args.before, args.mode, args.frames)
    after, candidate = read(args.after, args.mode, args.frames)
    for name, values in reference.items():
        for i, (a, b) in enumerate(zip(values, candidate[name]), 1):
            if a != b:
                raise ValueError(f"{name} differs at frame {i}")
    print(json.dumps(dict(frames=args.frames, mode=args.mode, warmup=3,
                          before=before, after=after), indent=2))
