#!/usr/bin/env python3
"""Read-only Indoor/Tunnel mission audit. No ROS installation or device required.

Compare record:=FILE with trajectory.jsonl from sim_record_dir:=DIR after shutdown.
Each readback at t+100 ms belongs to the decision at t. The final scan has no
following control and may be only partially observed when the operator stops.
Exit 0 for a verified task, 1 for an unmet goal, 2 for incomplete/invalid evidence.
"""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import re
import sys


STEP = 100_000_000
EPS = 2e-7                     # execute_path.py physical pose check
GOAL_EPS = 1e-5                # engine.py final pose check
TOPICS = ("odom", "points", "elevation", "ht", "path", "navigation_status", "execution_status")
HALF_L, HALF_W, PRIOR = .485, .37, 3.   # navigation lattice with the margin


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def pose(row):
    return [row["x"], row["y"], row["yaw"]]


def same(a, b, tol=EPS):
    return bool(a and b and len(a) >= 3 and len(b) >= 3
                and all(finite(x) for x in (*a[:3], *b[:3]))
                and math.dist(a[:2], b[:2]) <= tol
                and abs(math.remainder(a[2] - b[2], math.tau)) <= tol)


def outside(p, home, distance):
    """Exact axial translation of a closed box relative to the fixed initial disk.

    In body coordinates lateral separation stays constant. The forbidden range
    of longitudinal centres is [-limit, limit], including tangencies.
    """
    x, y = p[0] - home[0], p[1] - home[1]
    c, s = math.cos(p[2]), math.sin(p[2])
    u, v = x*c + y*s, max(0., abs(y*c - x*s) - HALF_W)
    lo, hi = sorted((u, u + distance))
    if v > PRIOR + EPS:
        return abs(distance), True
    limit = HALF_L + math.sqrt(max(0., (PRIOR + EPS)**2 - v*v))
    overlap = max(0., min(hi, limit) - max(lo, -limit))
    return max(0., abs(distance) - overlap), lo > limit or hi < -limit


def records(path):
    def number(text):
        value = float(text)
        require(math.isfinite(value), f"non-finite number: {text}")
        return value

    def unique(pairs):
        obj = {}
        for key, value in pairs:
            require(key not in obj, f"duplicate JSON key: {key}")
            obj[key] = value
        return obj

    with Path(path).open(encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            require(line.endswith("\n"), f"{path}:{line_no}: incomplete JSONL line")
            try:
                row = json.loads(line, object_pairs_hook=unique, parse_constant=number, parse_float=number)
            except ValueError as exc:
                raise ValueError(f"{path}:{line_no}: {exc}") from exc
            require(isinstance(row, dict) and "error" not in row, f"{path}:{line_no}: bad record")
            yield row


def index_events(events, n):
    pages = defaultdict(lambda: defaultdict(list))
    last = {}
    for row in records(events):
        topic = row["topic"]
        require(isinstance(topic, str) and topic != "goal_pose", "invalid topic or external goal input")
        if topic not in TOPICS:
            continue
        data = row["result"] if topic.endswith("_status") else row
        t = data["stamp_ns"]
        require(type(t) is int and STEP <= t <= n*STEP and t % STEP == 0,
                f"{topic}: stamp {t} outside the trajectory")
        multi = topic == "execution_status"
        require(t > last.get(topic, 0) or (multi and t == last.get(topic)),
                f"{topic}: duplicate or reordered stamp {t}")
        last[topic] = t
        if not topic.endswith("_status"):
            require(data["frame"] == "map", f"v{t//STEP} {topic}: not in map")
        pages[t][topic].append(data)
    return pages


def execution_matches(event, r):
    # Multiple notifications can share a stamp. Path and ACK callbacks can be
    # interleaved with the readback. A refusal need not have seen the empty Path yet.
    return (event["state"] == r["state"] and event["reason"] == r["reason"]
            and event["nav_ack_ns"] == r["nav_ack_ns"]
            and event["path_stamp_ns"] == r["source_plan_ns"]
            and (event.get("source_version") == r["source_version"]
                 or (r["state"] == "stopped" and event["nav_ack_ns"] != event["path_stamp_ns"])))


def verify_observations(v, ev, r):
    if ev["odom"]:
        od = ev["odom"][0]
        require(same(od["xyz"][:2]+[od["yaw"]], pose(r)) and finite(od["xyz"][2])
                and abs(od["xyz"][2]-r["z"]) <= EPS,
                f"v{v} odometry differs from the entity")
    if ev["points"]:
        count = ev["points"][0]["points"]
        require(type(count) is int and count == r["points"], f"v{v} cloud count")
    if ev["elevation"]:
        count = ev["elevation"][0]["points"]
        require(type(count) is int and count > 0, f"v{v} empty elevation")
    if ev["ht"]:
        ht = ev["ht"][0]
        require(isinstance(ht["layers"], list) and abs(ht["resolution"]-.04) < 1e-6 and
                {"me", "v", "ob", *(f"s{i}" for i in range(8))} <= set(ht["layers"]),
                f"v{v} incomplete HT8 or wrong resolution")
    if ev["execution_status"]:
        # Every callback at this stamp must report the same body, even when
        # one good readback is followed by several Path/ACK state changes.
        for e in ev["execution_status"]:
            ack, path = e["nav_ack_ns"], e["path_stamp_ns"]
            require(e["sync_nav"] is True and same(e["entity_xyyaw"], pose(r))
                    and e["state"] in ("idle", "tracking", "reached", "stopped", "rejected")
                    and isinstance(e["reason"], str) and type(e["waypoint"]) is int and e["waypoint"] >= 0
                    and all(type(t) is int and (t == -1 or 0 < t <= v*STEP and t % STEP == 0)
                            for t in (ack, path)), f"v{v} conflicting execution status or pose")
            if ack == path and ack > 0:
                require(type(e.get("source_version")) is int and e["source_version"]*STEP == ack,
                        f"v{v} missing or wrong bound execution version")
            else:
                require("source_version" not in e, f"v{v} unbound execution version")
        require(any(execution_matches(e, r) for e in ev["execution_status"]),
                f"v{v} no matching execution readback")


def verify_plan(v, s, r, paths):
    require(type(s["version"]) is int and s["version"] == v and
            all(type(s[k]) is int and s[k] == v*STEP for k in ("stamp_ns", "map_ns", "plan_ns")),
            f"v{v} decision version or stamp")
    require(type(s["ok"]) is bool and isinstance(s["status"], str) and s["status"]
            and s["status"] != "input_rejected"
            and same(s["measured_pose"], pose(r)), f"v{v} invalid verdict or measured root")
    cells = s["measured_cells"]
    require(type(cells) is int and cells >= 0 and finite(s["measured_m2"])
            and abs(s["measured_m2"] - cells*.04**2) < 1e-5,
            f"v{v} measured area inconsistent with unique measured cells")
    count = s["path_poses"]
    require(type(count) is int and count >= 0 and s["ok"] == bool(count)
            and finite(s["path_m"]) and s["path_m"] >= 0
            and re.fullmatch(r"[FR+\-]*", s["word"]) and len(s["word"]) == max(0, count-1),
            f"v{v} inconsistent path count, action word or verdict")
    if s["ok"]:
        require(all(type(s[k]) is int and s[k] == 0 for k in ("swept_unsupported_cells", "swept_hard_cells")),
                f"v{v} published route reports missing support or a hard obstacle")
        if s.get("final_goal") is not None:
            require(same(s["target"], s["final_goal"], GOAL_EPS)
                    and type(s["intermediate"]) is bool and type(s["at_final_goal"]) is bool,
                    f"v{v} inconsistent final goal or flags")
            if s["at_final_goal"]:
                require(not s["intermediate"] and not s["word"]
                        and same(s["final_goal"], pose(r), GOAL_EPS), f"v{v} false final goal claim")
    if paths:
        p = paths[0]
        require(type(p["poses"]) is int and p["poses"] == count, f"v{v} path count does not match decision")
        if count:
            end = p["end"][:2] + [p["end_yaw"]]
            target = s["intermediate_target"] if s.get("intermediate") else s["target"]
            require(same(p["start"][:2]+[p["start_yaw"]], pose(r), GOAL_EPS)
                    and same(end, target, GOAL_EPS) and same(end, s.get("planned_end", end), GOAL_EPS)
                    and abs(p["start"][2]-r["z"]) <= EPS and abs(p["end"][2]-r["z"]) <= EPS
                    and finite(p["length_xy_m"]) and abs(p["length_xy_m"] - s["path_m"]) < 1e-5
                    and p["length_xy_m"] + GOAL_EPS >= math.dist(p["start"][:2], end[:2]),
                    f"v{v} path start, endpoint or length mismatch")
    return cells


def verify_control(v, r, nxt, s, speed=.6, turn_rate=1.2):
    """Check the action that actually led to nxt. A rejected plan may only hold."""
    d, a = nxt["signed_m"], nxt["turn_rad"]
    require(finite(d) and finite(a) and abs(d) <= .1*speed + EPS and abs(a) <= .1*turn_rate + EPS
            and not (d and a), f"v{v} invalid or combined movement")
    x, y, h = pose(r)
    expected = [x + d*math.cos(h), y + d*math.sin(h), h + a]
    require(same(expected, pose(nxt)) and abs(nxt["z"] - r["z"]) <= EPS,
            f"v{v} action and next physical pose disagree")
    require(type(nxt["source_version"]) is int and nxt["source_version"] == v
            and type(nxt["nav_ack_ns"]) is int and nxt["nav_ack_ns"] == v*STEP
            and type(nxt["source_plan_ns"]) is int and (nxt["source_plan_ns"] == -1 or
                0 < nxt["source_plan_ns"] <= v*STEP and nxt["source_plan_ns"] % STEP == 0),
            f"v{v} wrong acknowledgement stamp or source version")
    if not s["ok"]:
        require(not (d or a) and nxt["state"] == "stopped", f"v{v} movement or execution after refusal")
        return
    require(nxt["source_plan_ns"] == v*STEP, f"v{v} stale path stamp")
    if d or a:
        require(nxt["state"] == "tracking" and s["word"]
                and abs(d) <= s["path_m"] + GOAL_EPS, f"v{v} movement without a usable path")
        # The executor skips tiny residual waypoints. Summary logs have no
        # interior coordinates, so do not assume word[0] was always consumed.
        if d:
            require(("F" if d > 0 else "R") in s["word"], f"v{v} contradictory travel direction")
        elif not set(s["word"]) & {"F", "R"}:
            require(("+" if a > 0 else "-") in s["word"], f"v{v} contradictory pivot direction")
        require(nxt["cloud_sha256"] != r["cloud_sha256"], f"v{v} unchanged cloud during motion")
    else:
        require(nxt["state"] == "reached" and nxt["reason"] == "all_waypoints",
                f"v{v} no stopped execution receipt")


def check(mode, events, trajectory, goal=None, require_outside_prior=False, sim_speed=.6, sim_turn_rate=1.2):
    rows = list(records(trajectory))
    n = len(rows)
    require(n >= 2, "need at least two physical readbacks")
    require(mode in ("navigation", "exploration", "return"), "invalid mission mode")
    require(finite(sim_speed) and 0 < sim_speed <= 1. and finite(sim_turn_rate)
            and 0 < sim_turn_rate <= math.pi/2, "invalid simulator speed or turn limit")
    require(goal is None or (mode == "navigation" and len(goal) == 3 and all(map(finite, goal))),
            "--goal requires navigation and a finite X Y YAW")
    pages = index_events(events, n)
    first, last = rows[0], rows[-1]
    home = pose(first)
    receipts = "source_status" in first
    require(same(home, [0., 0., 0.]) and first["state"] == "idle"
            and all(finite(first[k]) for k in ("signed_m", "turn_rad"))
            and all(type(first[k]) is int for k in ("source_plan_ns", "nav_ack_ns"))
            and first["signed_m"] == first["turn_rad"] == 0
            and first["source_plan_ns"] == first["nav_ack_ns"] == -1
            and first["source_version"] is None and first.get("source_status") is None,
            "expected a stationary uncommanded first scan at the simulator origin")
    missing, refusals = defaultdict(list), Counter()
    distance = reverse = turns = outside_m = 0.
    full = intermediate = 0
    first_area = cells = final_stop = stop = reselected = switch = delay = None
    outbound = inbound = False
    goals = []
    issues = []
    scene = None
    for v, r in enumerate(rows, 1):
        require(type(r["stamp_ns"]) is int and r["stamp_ns"] == v*STEP, f"v{v} non-contiguous time")
        require(same(pose(r), r["odom_xyyaw"]) and finite(r["z"]) and isinstance(r["reason"], str),
                f"v{v} entity vs odometry or invalid state")
        require(type(r["points"]) is int and 0 < r["points"] <= 48845
                and re.fullmatch("[0-9a-f]{64}", r["cloud_sha256"]), f"v{v} invalid scan identity")
        require(("source_status" in r) == receipts, f"v{v} mixed source_status formats")
        ev = pages[v*STEP]
        gaps = [k for k in TOPICS if not ev[k]]
        if v < n:
            for k in gaps:
                missing[k].append(v)
        verify_observations(v, ev, r)
        for event in ev["execution_status"]:
            scene = scene or event["scene"]
            require(scene in ("indoor", "tunnel") and event["scene"] == scene, f"v{v} mixed scenes")
        published = ev["navigation_status"][0] if ev["navigation_status"] else None
        if v == n:
            # There is no next interval. Never use a tail-only decision to claim arrival.
            if published is not None:
                verify_plan(v, published, r, ev["path"])
            break
        nxt = rows[v]
        s = nxt.get("source_status") if receipts else published
        require(isinstance(s, dict), f"v{v} missing decision or source_status for control")
        if receipts and published is not None:
            # True == 1 in Python. JSON equality must distinguish their types.
            require(json.dumps(s, sort_keys=True) == json.dumps(published, sort_keys=True),
                    f"v{v} source_status differs from published decision")
        total = verify_plan(v, s, r, ev["path"])
        require(cells is None or total >= cells, f"v{v} decreasing measured coverage")
        if ev["ht"]:
            measured = ev["ht"][0]["me"]
            require(type(measured) is int and 0 <= measured <= total
                    and total <= (cells or 0) + measured, f"v{v} HT me vs unique coverage")
        cells = total
        if first_area is None:
            first_area = cells
        verify_control(v, r, nxt, s, sim_speed, sim_turn_rate)
        d, a = nxt["signed_m"], nxt["turn_rad"]
        length = math.dist(pose(nxt)[:2], pose(r)[:2])
        distance += length
        reverse += length if d < 0 else 0.
        turns += abs(math.remainder(nxt["yaw"] - r["yaw"], math.tau))
        if d:
            part, entire = outside(pose(r), home, math.copysign(length, d))
            outside_m += part
            full += int(entire and length > EPS)
        if not s["ok"]:
            refusals[s["status"]] += 1
        stopped = s["ok"] and not d and not a and not s["word"]
        target = s.get("target")
        if s["ok"] and s.get("intermediate") and same(pose(nxt), s["intermediate_target"], GOAL_EPS):
            intermediate += 1
        handoff = s.get("handoff") or {}
        phase = handoff.get("phase")
        if mode == "navigation" and (phase or "exploration_choice" in s):
            if "not a fixed navigation run" not in issues:
                issues.append("not a fixed navigation run")
        if mode == "return" and handoff:
            delay = handoff["return_after_ns"] if delay is None else delay
            require(type(handoff["return_after_ns"]) is int and delay > 0 and handoff["return_after_ns"] == delay
                    and type(handoff["start_ns"]) is int and handoff["start_ns"] == STEP and same(handoff["home"], home)
                    and abs(handoff.get("home_z", first["z"])-first["z"]) <= EPS,
                    f"v{v} invalid timer or changed home")
            due = 1 + (delay + STEP - 1)//STEP
            active = v >= due
            require(phase == ("return_home" if active else "exploration")
                    and (not active or all(type(handoff[k]) is int for k in ("switch_version", "return_trigger_ns")))
                    and handoff["switch_version"] == (due if active else None)
                    and handoff["return_trigger_ns"] == (due*STEP if active else None),
                    f"v{v} inconsistent return transition")
            if active and switch is None:
                switch = v
                if math.dist(home[:2], pose(r)[:2]) <= GOAL_EPS:
                    issues.append("already at home when the timer fired")
        elif mode == "return" and "missing timed handoff" not in issues:
            issues.append("missing timed handoff")
        auto = s.get("exploration_choice")
        if auto and s.get("decision_status") == "selected" and s["ok"] and phase in (None, "exploration"):
            decision = s["decision_version"]
            require(isinstance(auto, dict) and isinstance(auto.get("policy"), str)
                    and type(decision) is int and 1 <= decision <= v, f"v{v} invalid autonomous selection")
            outbound |= abs(d) > EPS
            if stop and not reselected and decision >= stop["feedback_version"] and abs(d) > EPS and not same(
                    target, stop["target"], GOAL_EPS):
                reselected = dict(decision_version=decision, feedback_version=v+1, target=target)
            if not stop and outbound and stopped and same(target, pose(nxt), GOAL_EPS):
                stop = dict(decision_version=decision, feedback_version=v+1, target=target)
        if mode == "navigation" or (mode == "return" and phase == "return_home"):
            if s.get("final_goal") is not None:
                goals.append(s["final_goal"])
            if mode == "return":
                inbound |= abs(d) > EPS
            if (stopped and s.get("at_final_goal") is True and s.get("intermediate") is False
                    and same(s.get("final_goal"), pose(nxt), GOAL_EPS)):
                final_stop = final_stop or v+1
            else:
                final_stop = None
    if distance <= EPS:
        issues.append("no actual translation")
    if mode == "exploration":
        if not stop:
            issues.append("no confirmed autonomous station stop")
        if not reselected:
            issues.append("no different autonomous selection followed by translation")
        if cells <= first_area:
            issues.append("no new measured cells")
    else:
        if mode == "return":
            goal = home
            if not (outbound and switch and inbound):
                issues.append("no proven autonomous departure and timed return movement")
        elif goal is None and goals:
            goal = goals[0]
        if not goals or not all(same(g, goal, GOAL_EPS) for g in goals):
            issues.append("missing, changed or unexpected final goal")
        if not final_stop or not same(pose(last), goal, GOAL_EPS):
            issues.append("final goal not confirmed by a subsequent stationary reached readback")
    if require_outside_prior and not full:
        issues.append("no complete translation interval with the whole vehicle outside the 3 m prior")
    return dict(ok=not issues and not missing, mode=mode, mission_satisfied=not issues,
                evidence_complete=not missing, issues=issues, missing_consumed_versions=dict(missing),
                unconsumed_tail_missing=gaps, source_status_recorded=receipts, scene=scene,
                physical_frames=n, controlled_intervals=n-1, refused_intervals=dict(refusals),
                assumed_sim_speed=sim_speed, assumed_sim_turn_rate=sim_turn_rate,
                last_xyyaw=pose(last), goal=goal, final_stop_feedback_version=final_stop,
                intermediate_endpoint_hits=intermediate, autonomous_stop=stop, resumed_motion=reselected,
                return_switch_version=switch, distance_m=round(distance, 8), reverse_m=round(reverse, 8),
                absolute_turn_rad=round(turns, 8), measured_cells=cells,
                measured_m2=round(cells*.04**2, 5), initial_measured_m2=round(first_area*.04**2, 5),
                gained_measured_m2=round((cells-first_area)*.04**2, 5),
                outside_prior_m=round(outside_m, 8), whole_outside_translation_intervals=full,
                scope="Audit summaries and entity readbacks only. Coverage uses planner unique measured "
                      "cells, excludes prior-only cells. Outside uses a 0.97 x 0.74 m box and fixed 3 m "
                      "disk. No raw grid, interior waypoint or physical safety verification.")


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--mode", required=True, choices=("navigation", "exploration", "return"))
    cli.add_argument("--events", type=Path, required=True, help="audit JSONL from record:=")
    cli.add_argument("--trajectory", type=Path, required=True, help="trajectory.jsonl in sim_record_dir")
    cli.add_argument("--goal", type=float, nargs=3, metavar=("X", "Y", "YAW"),
                     help="fixed navigation target in metres and radians, otherwise use logged final_goal")
    cli.add_argument("--require-outside-prior", action="store_true",
                     help="require one full translation interval outside 3 m with the 0.97 x 0.74 m box")
    cli.add_argument("--sim-speed", type=float, default=.6, help="launched sim_speed in m/s (default 0.6)")
    cli.add_argument("--sim-turn-rate", type=float, default=1.2, help="launched sim_turn_rate in rad/s (default 1.2)")
    try:
        result = check(**vars(cli.parse_args(argv)))
        code = 2 if not result["evidence_complete"] else int(not result["ok"])
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        return code
    except (OSError, ValueError, KeyError, IndexError, TypeError, OverflowError, AttributeError) as exc:
        print(json.dumps(dict(ok=False, error=str(exc)), ensure_ascii=False))
        return 2


if __name__ == "__main__":
    sys.exit(main())
