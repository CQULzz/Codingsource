#!/usr/bin/env python3
"""Compare two chronological auto-goal ROS replays using their independent audits."""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path

from check_replay import check, require


def load(stem, frames, profile):
    events, console = stem.with_suffix(".jsonl"), stem.with_suffix(".log")
    report = check(events, console, frames)
    require(not report["goal_inputs"] and not report["additional_plans"], "manual goal or extra query")
    data = defaultdict(list)
    for line in events.read_text().splitlines():
        row = json.loads(line)
        del row["received_ns"]
        data[row.pop("topic")].append(row.get("result", row))
    plans = data["navigation_status"]
    # The pre-repair replay has no profile field and used the original planner.
    require(all(r.get("search_profile", "baseline") == profile for r in plans), "wrong search profile")
    require(any(r.get("auto_locked") for r in plans), "not an automatically locked replay")
    identity = [json.loads(x.split("[scout_perception]: ", 1)[1]) for x in console.read_text().splitlines()
                if "[scout_perception]: {" in x and ("weight_sha256" in x or "enu_origin_m" in x)]
    require(len(identity) == 2, "missing GPU or bag metadata")
    meta = {k: identity[0][k] for k in ("weight_sha256", "mapper_profile", "model_sha256",
                                      "variance_profile", "variance_tick_ns", "variance_per_tick")}
    meta.update(identity[1])
    return data, meta, {p.name: sha256(p.read_bytes()).hexdigest() for p in (events, console)}


def compare(a, b, frames):
    left, meta, lhash = load(a, frames, "baseline")
    right, other, rhash = load(b, frames, "repair")
    require(meta == other, "unmatched GPU configuration or bag origin")
    topics = ("points", "odom", "ht", "elevation", "goal", "untraversed")
    for topic in topics:
        require(left[topic] and left[topic] == right[topic], "unmatched ROS summaries: " + topic)
    fixed = ("stamp_ns", "version", "measured_pose", "grid_root", "target",
             "auto_locked", "measured_cells", "observed_cells", "scored", "veto", "sites")
    audit = ("status", "changes", "path_poses", "path_m", "word", "connectors", "directional_gates",
             "gate_margin", "swept_measured_cells", "swept_unsupported_cells", "swept_prior_cells",
             "repair_attempts", "repair_connections", "repair_expansions")
    result = dict(frames=frames, hashes=dict(baseline=lhash, repair=rhash), matched_topics=topics,
                  matched_metadata=meta, compared_fields=fixed, changed_actions=[], recovered=[], lost=[],
                  note="Matched ROS summaries are not a bitwise comparison of tensors or an execution trial.")
    pairs = list(zip(left["navigation_status"], right["navigation_status"], strict=True))
    for i, (old, new) in enumerate(pairs, 1):
        require(all(old[k] == new[k] for k in fixed), f"map, pose or goal mismatch at {i}")
        if old["auto_locked"]:
            require(old["requested_goal"] == new["requested_goal"], f"different locked goal at {i}")
        if new["ok"]:
            require(new["swept_measured_cells"] > 0 and not new["swept_unsupported_cells"] and
                    not new["swept_prior_cells"] and new["directional_gates"] > 0,
                    f"unsupported repair path at {i}")
        if old["word"] != new["word"]:
            result["changed_actions"].append(i)
        if old["ok"] != new["ok"]:
            result["recovered" if new["ok"] else "lost"].append(i)
    result["locked_at"] = next(p["version"] for p, _ in pairs if p.get("auto_locked"))
    result["around_changes"] = []
    around = {j for i in result["changed_actions"] for j in (i-1, i, i+1) if 1 <= j <= frames}
    for j in sorted(around):
        old, new = pairs[j-1]
        result["around_changes"].append(dict(version=j, stamp_ns=old["stamp_ns"], target=old["target"],
            baseline={k: old[k] for k in audit if k in old}, repair={k: new[k] for k in audit}))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path, help="baseline .jsonl and .log stem")
    parser.add_argument("repair", type=Path, help="repair .jsonl and .log stem")
    parser.add_argument("--frames", type=int, default=55)
    args = parser.parse_args()
    print(json.dumps(compare(args.baseline, args.repair, args.frames), indent=2, allow_nan=False))
