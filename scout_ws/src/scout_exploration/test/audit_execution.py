"""Read complete simulation logs without replaying observations or starting ROS."""
import argparse
from collections import Counter
from itertools import groupby
import json
from math import cos, hypot, sin
from pathlib import Path
from statistics import median


def longest(flags):
    return max((sum(1 for _ in g) for value, g in groupby(flags) if value), default=0)


def outside(q):
    """Distance from initial prior centre to the padded footprint at one pose."""
    c, s = cos(q["yaw"]), sin(q["yaw"])
    x = abs(q["x"]*c + q["y"]*s)
    y = abs(-q["x"]*s + q["y"]*c)
    return hypot(max(x-.485, 0.), max(y-.37, 0.)) > 3.


def audit(folder):
    def load(name):
        with (folder / name).open() as f:
            yield from map(json.loads, f)

    nav = [x["result"] for x in load("audit.jsonl") if x["topic"] == "navigation_status"]
    track = list(load("trajectory.jsonl"))
    assert nav and track and track[0]["x"] == track[0]["y"] == 0.
    assert all(y["stamp_ns"]-x["stamp_ns"] == 100_000_000 and x["version"]+1 == y["version"]
               and x["measured_cells"] <= y["measured_cells"] for x, y in zip(nav, nav[1:]))
    assert all(abs(x["measured_cells"]*.04**2-x["measured_m2"]) < 1.e-5 for x in nav)
    assert all(y["stamp_ns"]-x["stamp_ns"] == 100_000_000 for x, y in zip(track, track[1:]))
    latest = {x["stamp_ns"]: x for x in nav}
    moved = [q for q in track if q["signed_m"] or q["turn_rad"]]
    unconfirmed = [q["stamp_ns"] for q in moved
                   if not (q["nav_ack_ns"] == q["source_plan_ns"] == q["stamp_ns"]-100_000_000
                           and latest.get(q["source_plan_ns"], {}).get("ok")
                           and latest[q["source_plan_ns"]]["version"] == q["source_version"])]
    # A carried plan repeats the original decision. Count the first dispatch only.
    plans = [x for x in nav if x["status"] == "verified" and x.get("exploration_choice")
             and x["version"] == x["decision_version"]]
    assert len(plans) == len({x["decision_id"] for x in plans})
    legs = []
    for i, start in enumerate(plans):
        nxt = plans[i+1] if i+1 < len(plans) else None
        stop = nxt or nav[-1]
        tr = [q for q in track if q["stamp_ns"] > start["stamp_ns"]
              and (nxt is None or q["stamp_ns"] <= nxt["stamp_ns"])]
        choice = start["exploration_choice"]
        menu = choice.get("same_menu")
        if menu:
            for label in ("rate", "approx"):
                assert menu["first_diff_"+label] == (choice["end"] != menu[label+"_end"])
        succ = start.get("successor")
        follow = None
        if nxt and succ:
            follow = nxt["exploration_choice"]["end"][:3] == choice["next_goal"][:3]
        legs.append(dict(version=start["version"], decision_id=start["decision_id"],
                         policy=choice.get("policy"), goal_type=start["goal_type"], target=start["target"],
                         unvisited=choice["unvisited"], candidates=start["exploration_candidates"],
                         planner_ms=start["planner_ms"], trials=start["continuation_trials"],
                         verified=start["verified_continuations"], successor=succ,
                         next_choice_equals_successor=follow, same_menu=menu,
                         gain=choice["gain"], predicted_union=choice["predicted_union"],
                         measured_m2=start["measured_m2"],
                         delta_m2=round(stop["measured_m2"]-start["measured_m2"], 6),
                         forward_m=round(sum(max(q["signed_m"], 0.) for q in tr), 6),
                         reverse_m=round(sum(max(-q["signed_m"], 0.) for q in tr), 6),
                         reached=any(q["state"] == "reached" for q in tr),
                         next_feedback=nxt.get("last_feedback") if nxt else None,
                         swept_prior_cells=start["swept_prior_cells"], prior_gates=start["prior_gates"]))
    def stamp(q):
        return q["stamp_ns"] / 1.e9

    def peak(field):
        return max((x[field] for x in nav if x.get(field) is not None), default=None)

    measured = [x["measured_cells"] for x in nav]
    compared = [leg["same_menu"] for leg in legs if leg["same_menu"]]
    return dict(scene=folder.name, nav_records=len(nav), track_poses=len(track),
                nav_statuses=dict(Counter(x["status"] for x in nav)),
                track_states=dict(Counter(q["state"] for q in track)),
                motion_records=len(moved), unconfirmed_motion_ns=unconfirmed,
                stamps_s=[stamp(track[0]), stamp(track[-1])],
                last_nav_s=stamp(nav[-1]), last_entity=track[-1]["odom_xyyaw"],
                measured_cells=[measured[0], measured[-1]],
                measured_m2=[nav[0]["measured_m2"], nav[-1]["measured_m2"]],
                distance_m=round(sum(abs(q["signed_m"]) for q in track), 6),
                reverse_m=round(sum(max(-q["signed_m"], 0.) for q in track), 6),
                longest_no_motion_ticks=longest(not (q["signed_m"] or q["turn_rad"]) for q in track[1:]),
                longest_no_translation_ticks=longest(not q["signed_m"] for q in track[1:]),
                longest_no_new_measured_ticks=longest(x == y for x, y in zip(measured, measured[1:])),
                first_center_outside_s=next((stamp(q) for q in track if hypot(q["x"], q["y"]) > 3), None),
                first_padded_body_outside_s=next((stamp(q) for q in track if outside(q)), None),
                last_executed_prior_s=max((stamp(x) for x in nav if x.get("executed_prior_cells")), default=None),
                max_executed_unsupported=peak("executed_unsupported_cells"),
                max_executed_hard=peak("executed_hard_cells"),
                missing_execution_sweeps=sum(x.get("executed_support_cells") is None for x in nav),
                trials=sum(x["trials"] for x in legs), verified=sum(x["verified"] for x in legs),
                selected_verified=sum(bool((x["successor"] or {}).get("verified")) for x in legs),
                same_menu_logged=len(compared),
                changed_rate=sum(x["first_diff_rate"] for x in compared) if compared else None,
                changed_approx=sum(x["first_diff_approx"] for x in compared) if compared else None,
                median_fresh_planner_ms=median(x["planner_ms"] for x in legs) if legs else None,
                legs=legs)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(audit(parser.parse_args().folder), indent=2, allow_nan=False))
