"""Regenerate evidence/tare/adapter_summary.json from the two original offline replays."""
from hashlib import sha256
import json
from math import dist, remainder, tau
from pathlib import Path

from offline_waypoints import EVIDENCE, ROOT, replay, subset, summarize
from scout_navigation.motion import geometry
from waypoint_adapter import require


def stable(events):
    """Match JSON representation, ignoring only per-run map and planner runtimes."""
    rows = json.loads(json.dumps(events, allow_nan=False))
    for row in rows:
        if row.get("navigation"):
            del row["navigation"]["map_ms"], row["navigation"]["planner_ms"]
    return rows


def check_run(label, archive):
    with archive.open() as lines:
        archived = [json.loads(line) for line in lines]
    events = list(replay(label))
    summary = dict(event="summary", label=label, **summarize(events))
    require(stable(events + [summary]) == stable(archived), f"{label} changed on replay")
    maps = [row for row in events if row["event"] == "map"]
    require([row["frame"] for row in maps] == list(range(1, 22)), "missing map")
    require(all(not row["executed"] and not row["prior_cells"] for row in maps), "execution or prior")
    first = next(row for row in maps if row["outcome"] == "rejected")
    body, _ = geometry((0., 0.), (*first["body_xyyaw"], 0), (0., 0.))
    reason, cell, _ = first["ingress_why"]
    a, b = summary["hints"][1:]
    return dict(non_timing_fields_identical=True, recorded=subset(maps[:15]),
                held_without_new_tare=subset(maps[15:20]), expired=subset(maps[20:]),
                expired_source=maps[20]["expired_source"], first_refusal_frame=first["frame"],
                first_refusal_reason=reason, first_refusal_cell=cell, first_refusal_cell_on_body=cell in body,
                max_transform_difference=max(row["transform_error"] for row in maps),
                v10_to_v15=dict(same_waypoint_xyz=a["sensor_xyz"] == b["sensor_xyz"],
                                goal_xy_delta_m=dist(a["goal"][:2], b["goal"][:2]),
                                goal_abs_yaw_delta_rad=abs(remainder(a["goal"][2]-b["goal"][2], tau))))


def build():
    files = list((ROOT/"src/scout_navigation/scout_navigation").glob("*.py"))
    files.append(ROOT/"src/scout_perception/scout_perception/bag.py")
    files.extend(Path(__file__).with_name(name).resolve() for name in (
        "adapter_summary.py", "waypoint_adapter.py", "offline_waypoints.py", "test_waypoint_adapter.py"))
    runs = {}
    for label in ("upstream15", "real15"):
        archive = EVIDENCE/f"{label}_adapter.jsonl"
        runs[label] = check_run(label, archive)
        files.extend((archive, EVIDENCE/label/"observations.jsonl", EVIDENCE/label/"inputs.json"))
    hashes = {str(path.relative_to(ROOT)): sha256(path.read_bytes()).hexdigest() for path in files}
    return dict(sha256=hashes, runs=runs, dispatch=False, simulation_prior=False)


if __name__ == "__main__":
    print(json.dumps(build(), sort_keys=True, indent=2, allow_nan=False))
