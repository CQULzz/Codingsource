#!/usr/bin/env python3
"""Cross-check actual Scout ROS messages and same-stamp GPU acknowledgements."""
import argparse
from collections import Counter
import json
from math import isclose, isfinite, dist, atan2, sin, cos
from pathlib import Path
from statistics import median


def require(test, detail):
    if not test:
        raise ValueError(detail)


def check(events, console, frames):
    rows = [json.loads(text) for text in events.read_text().splitlines()]
    require(all("error" not in row for row in rows), "malformed ROS message")
    proc = []
    for line in console.read_text().splitlines():
        if "[scout_perception]: {" in line:
            proc.append(json.loads(line.split("[scout_perception]: ", 1)[1]))
    gpu = [r for r in proc if "process_publish_ms" in r]
    ack = [r for r in proc if "ack_ns" in r]
    stamps = [r["ns"] for r in gpu]
    require(any(bool(r.get("weight_sha256")) and r.get("device") for r in proc), "missing device or model identity")
    require(len(stamps) == frames and sorted(set(stamps)) == stamps, "missing or nonmonotonic GPU frames")
    require([r["ack_ns"] for r in ack] == stamps, "missing or reordered planner acknowledgements")
    # Both lines come from the replay process. Cross-topic arrival times at the
    # independent recorder have no role in this round trip.
    for i, (page, response) in enumerate(zip(gpu, ack, strict=True), 1):
        require(page["source"] == "bag" and page["frame"] == response["frame"] == i,
                f"incorrect replay counter at frame {i}")
        elapsed, published = response["process_to_ack_ms"], page["process_publish_ms"]
        require(isfinite(elapsed) and 0 <= published <= elapsed,
                f"invalid processing or acknowledgement duration at frame {i}")
    grouped = {}
    for row in rows:
        grouped.setdefault(row["topic"], []).append(row)
    for name in ("points", "odom", "ht", "elevation"):
        topic = grouped.get(name, [])
        require([r["stamp_ns"] for r in topic] == stamps, f"unpaired {name}")
        require(all(r["frame"] == "map" for r in topic), f"incorrect frame on {name}")
    for i, row in enumerate(grouped["ht"]):
        require(set(f"s{k}" for k in range(8)).issubset(row["layers"]), f"missing HT8 at frame {i+1}")
        require(isclose(row["resolution"], .04, abs_tol=1e-6), f"not 4 cm at frame {i+1}")
        require(row["all_eight_valid"] == gpu[i]["scored"], f"valid score count mismatch at frame {i+1}")
        require(row["direction_varies"] > 0, f"no directional variation at frame {i+1}")
    plans = [r["result"] for r in grouped.get("navigation_status", [])]
    paths = grouped.get("path", [])
    require(len(plans) == len(paths), "mismatched path and planner publications")
    require(list(dict.fromkeys(p["stamp_ns"] for p in plans)) == stamps, "incomplete planner timestamps")
    first = {}
    land = grouped.get("untraversed", [])
    if land:
        require(len(land) == len(plans), "missing scanned and undriven map")
        for plan, grid in zip(plans, land):
            require(plan["stamp_ns"] == grid["stamp_ns"], "unmatched undriven map stamp")
            require(plan["untraversed_cells"] == grid["marked_cells"], "undriven grid count mismatch")
            require(isclose(plan["untraversed_m2"], grid["marked_cells"] * .04**2, abs_tol=1.e-5),
                    "undriven grid area mismatch")
            require(plan["untraversed_m2"] <= plan["measured_m2"], "undriven exceeds measured area")
    for p, msg in zip(plans, paths):
        require(p["stamp_ns"] == msg["stamp_ns"] and msg["frame"] == "map", "inconsistent path header")
        require(p["prior_cells"] == 0, "simulation prior in replay")
        require(p["path_poses"] == msg["poses"] and p["ok"] == bool(msg["poses"]), "inconsistent path validity")
        require(p["status"] != "input_rejected", "input protocol rejected")
        if p["ok"]:
            require(isclose(p["path_m"], msg["length_xy_m"], abs_tol=1e-4), "length mismatch")
            require(dist(p["measured_pose"][:2], msg["start"][:2]) < 1e-5, "path does not start at measured pose")
            if "end_yaw" in msg and p.get("requested_goal") and not p.get("intermediate", False):
                x, y, yaw = p["requested_goal"]
                require(dist((x,y), msg["end"][:2]) < 1e-5, "continuous final position mismatch")
                diff = msg["end_yaw"] - yaw
                require(abs(atan2(sin(diff), cos(diff))) < 1e-5, "continuous final yaw mismatch")
        first.setdefault(p["stamp_ns"], p)
    require([p["version"] for p in first.values()] == list(range(1, frames + 1)), "non-contiguous map versions")
    last = first[stamps[-1]]
    return {
        "frames": frames, "same_stamp_ack": len(ack),
        "states": dict(Counter(p["status"] for p in first.values())),
        "last": {key: last[key] for key in ("stamp_ns", "status", "sites", "unvisited_sites",
                        "good_arcs", "target", "path_poses", "path_m", "connectors", "prior_cells")},
        "measured_m2": last.get("measured_m2"),
        "undriven_m2": last.get("untraversed_m2"),
        "directional_cells_last": grouped["ht"][-1]["direction_varies"],
        "timing_ms": {"gpu_pipeline_median": median(r["pipeline_ms"] for r in gpu),
                      "ht_median": median(r["ht_ms"] for r in gpu),
                      "process_to_ack_median": median(r["process_to_ack_ms"] for r in ack),
                      "process_to_ack_max": max(r["process_to_ack_ms"] for r in ack)},
        "goal_inputs": [g["xyz"] for g in grouped.get("goal_pose", [])],
        "additional_plans": len(plans) - len(first),
        "last_published": {k: plans[-1][k] for k in ("version", "status", "target", "path_poses", "path_m")}
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("events", type=Path, help="record:=... JSONL from the audit node")
    parser.add_argument("console", type=Path, help="launch output from the same run")
    parser.add_argument("--frames", type=int, default=48)
    args = parser.parse_args()
    print(json.dumps(check(args.events, args.console, args.frames), indent=2, ensure_ascii=False))
