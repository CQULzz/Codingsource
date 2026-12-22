"""Offline Tunnel scoring. The first matched observation defines task time zero.

The caller authenticates the files, controller, terminal receipt and HT archive.
Here completeness concerns only the supplied time series. Never extrapolate a
missing map from the previous measurement or from an unpaired entity readback.
"""
from bisect import bisect_left
from collections import Counter
from itertools import groupby
from math import cos, hypot, isfinite, sin
from numbers import Integral, Real
from statistics import median

if __package__:
    from .compare_closed_loop import near, retrace
else:
    from compare_closed_loop import near, retrace


TICK = 100_000_000
LEVELS = range(25, 201, 25)


def _number(x):
    return isinstance(x, Real) and not isinstance(x, bool) and isfinite(x)


def _count(n):
    return isinstance(n, Integral) and not isinstance(n, bool) and n >= 0


def _prefix(track, nav, limit, independent):
    """Return the continuous measurement prefix and its acknowledged motions.

    An older recording may also have a final movement authorized by the last
    measured frame, but no measurement for its endpoint.
    """
    cells, poses, problems = [], [], []
    for i in range(limit):
        v = i+1
        if i >= len(track):
            problems.append("missing_entity")
            break
        q = track[i]
        if (not isinstance(q, dict) or q.get("stamp_ns") != v*TICK
                or not all(_number(q.get(k)) for k in ("x","y","yaw","signed_m","turn_rad"))):
            problems.append("invalid_entity")
            break
        if not i and (q["signed_m"] or q["turn_rad"] or q.get("source_version") is not None
                      or q.get("source_status") is not None):
            problems.append("invalid_initial_readback")
            break
        if i:
            prev = nav[i-1]
            if (q.get("source_version") != i or q.get("nav_ack_ns") != i*TICK
                    or (prev["ok"] and q.get("source_plan_ns") != i*TICK)
                    or ("source_status" in q and q["source_status"] != prev)):
                problems.append("unmatched_source")
                break
            if not prev["ok"] and (q["signed_m"] or q["turn_rad"]):
                problems.append("motion_after_refusal")
                break
        poses.append(q)
        if i >= len(nav):
            problems.append("missing_status")
            break
        x = nav[i]
        if (not isinstance(x, dict) or x.get("version") != v or x.get("stamp_ns") != v*TICK
                or x.get("map_ns", v*TICK) != v*TICK or x.get("plan_ns", v*TICK) != v*TICK
                or type(x.get("ok")) is not bool):
            problems.append("invalid_status")
            break
        n = x.get("measured_cells")
        if (not _count(n) or (cells and n < cells[-1]) or not _number(x.get("measured_m2"))
                or abs(n/625 - x["measured_m2"]) > 1.e-7):
            problems.append("invalid_cumulative_area")
            break
        if independent is not None:
            if i >= len(independent) or not _count(independent[i]):
                problems.append("missing_ht_count")
                break
            if independent[i] != n:
                problems.append("ht_count_mismatch")
                break
        cells.append(int(n))
    if any(len(stream) > limit for stream in (track, nav, independent) if stream is not None):
        problems.append("outside_horizon")
    return cells, poses, problems


def _first(version, stop):
    return dict(version=version, time_s=(version-1)/10 if version else None,
                censored=version is None, observed_until_s=(stop-1)/10 if stop else None)


def _exits(poses):
    """Minimum distance to a closed oriented rectangle at each measured pose."""
    exits = {}
    for label, a, b in (("center", 0., 0.), ("whole_body", .465, .35),
                        ("planner_envelope", .485, .37)):
        version = None
        for v, q in enumerate(poses, 1):
            x, y, c, s = q["x"], q["y"], cos(q["yaw"]), sin(q["yaw"])
            if hypot(max(abs(x*c+y*s)-a, 0.), max(abs(-x*s+y*c)-b, 0.)) > 3.+1.e-9:
                version = v
                break
        exits[label] = _first(version, len(poses))
    return exits


def _runs(flags):
    """Version v labels the interval from v to v+1, including its end readback."""
    spans = []
    for yes, group in groupby(enumerate(flags, 1), key=lambda p: p[1]):
        if yes:
            ticks = [v for v, _ in group]
            spans.append(dict(start_version=ticks[0], end_version=ticks[-1]+1,
                              intervals=len(ticks), duration_s=len(ticks)/10,
                              ongoing_at_cutoff=ticks[-1] == len(flags)))
    total = sum(s["intervals"] for s in spans)
    longest = max((s["intervals"] for s in spans), default=0)
    return dict(observed_intervals=len(flags), total_intervals=total, total_s=total/10,
                longest_intervals=longest, longest_s=longest/10, runs=spans)


def _episodes(events, endpoints, last, *, same_version=False):
    """Each outcome has its own clock. A repeat cannot reset a pending episode."""
    rows = []
    for start in events:
        if rows and (rows[-1]["end_version"] is None or start < rows[-1]["end_version"]):
            rows[-1]["repeat_versions"].append(start)
            continue
        i = bisect_left(endpoints, start if same_version else start+1)
        end = endpoints[i] if i < len(endpoints) else None
        rows.append(dict(start_version=start, end_version=end, repeat_versions=[],
                         delay_s=(end-start)/10 if end is not None else None,
                         followup_s=max(0, (end if end is not None else last)-start)/10,
                         censored=end is None))
    resolved = sum(not row["censored"] for row in rows)
    return dict(episodes=rows, recovered=resolved, censored=len(rows)-resolved,
                fraction=resolved/len(rows) if rows else None)


def _events(nav, poses, cells):
    # A proposal at the terminal observation did not command an entity step.
    issued = nav[:max(0, len(poses)-1)]
    fresh, withdrawn, invalid, feedback, refusals = [], [], set(), {}, []
    for x in nav:
        v = x["version"]
        n = x.get("changes", {}).get("withdrawn", 0)
        if n:
            withdrawn.append(dict(version=v, edges=n, carried=x.get("revalidated")))
        f = x.get("last_feedback")
        if f and f.get("decision_id") not in feedback:
            feedback[f["decision_id"]] = f
            if f["outcome"] == "invalidated":
                invalid.add(f["version"])
        if x.get("execution") == "invalidated" and (v == 1 or nav[v-2].get("execution") != "invalidated"):
            invalid.add(v)
        if v > len(issued):
            continue
        if not x["ok"]:
            refusals.append(dict(version=v, status=x.get("status"), causes=x.get("decision_causes", [])))
        elif (x.get("decision_version") == v and x.get("decision_status") == "selected") or (
                "decision_version" not in x and x.get("status") in ("verified", "verified_prefix")):
            fresh.append(x)
    moved = [v for v, q in enumerate(poses[1:], 2) if q["signed_m"]]
    growth = [v for v, (a, b) in enumerate(zip(cells, cells[1:]), 2) if b > a]
    def recovery(starts):
        return dict(new_plan=_episodes(starts, [x["version"] for x in fresh], len(issued), same_version=True),
                    translation=_episodes(starts, moved, len(poses)),
                    measured_growth=_episodes(starts, growth, len(cells)))
    # Only an explicit invalidation identifies loss of the active suffix.
    # Aggregate edge counts do not tell which path contained those edges.
    triggers = sorted(v for v in invalid if 1 <= v <= len(nav))
    refusal_runs = _runs([not x["ok"] for x in issued])
    return dict(new_dispatch_versions=[x["version"] for x in fresh],
                refusal_events=refusals, refusal_statuses=dict(Counter(x["status"] for x in refusals)),
                refusals=refusal_runs, invalidations=triggers, withdrawals=withdrawn,
                withdrawn_edges=sum(r["edges"] for r in withdrawn), feedback=list(feedback.values()),
                recovery=dict(invalidation=recovery(triggers),
                              withdrawal=recovery([r["version"] for r in withdrawn]),
                              refusal=recovery([r["start_version"] for r in refusal_runs["runs"]])))


def _outcomes(issued, moves, arrivals, feedback):
    """A next target is observable only after an acknowledged first station."""
    choices = [x for x in issued if x.get("decision_version") == x["version"] and x["ok"]
               and x.get("decision_status") == "selected" and x.get("exploration_choice")]
    closed = {f["decision_id"]: f["outcome"] for f in feedback}
    reached = {issued[v-2].get("decision_id"): v for v in arrivals}
    rows = []
    for i, x in enumerate(choices):
        v, did, c = x["version"], x["decision_id"], x["exploration_choice"]
        arrival = reached.get(did)
        nxt = choices[i+1] if i+1 < len(choices) else None
        terminal = closed.get(did)
        if arrival is not None:
            outcome = "reached"
        elif terminal and terminal != "reached":
            outcome = terminal
        elif nxt or terminal or issued[-1].get("decision_id") != did:
            outcome = "unconfirmed"
        elif moves and moves[-1].get("state") in ("stopped","fault","rejected","failed"):
            outcome = moves[-1]["state"]
        else:
            outcome = "censored"
        goal = c.get("next_goal")
        same = next_v = None
        if goal and arrival and nxt and nxt["version"] >= arrival:
            next_v = nxt["version"]
            same = tuple(goal[:3]) == tuple(nxt["exploration_choice"]["end"][:3])
        rows.append(dict(version=v, decision_id=did, outcome=outcome, arrival_version=arrival,
                         next_goal=goal, next_selection_version=next_v, same_pose=same))
    predicted = [r for r in rows if r["next_goal"]]
    observed = [r for r in predicted if r["same_pose"] is not None]
    return dict(dispatches=rows, outcomes=dict(Counter(r["outcome"] for r in rows)),
                successors=dict(predicted=len(predicted), observable=len(observed),
                                matched=sum(r["same_pose"] for r in observed),
                                not_matched=sum(not r["same_pose"] for r in observed),
                                no_opportunity=len(predicted)-len(observed)))


def metrics(trajectory, statuses, *, intervals=1200, cell_counts=None):
    """Return JSON-safe metrics. No missing interval can contribute to the main AUC."""
    if type(intervals) is not int or intervals < 1:
        raise ValueError("expected a positive integer number of control intervals")
    cells, poses, problems = _prefix(trajectory, statuses, intervals+1, cell_counts)
    nav = statuses[:len(cells)]
    moves = poses[1:]
    complete = not problems and len(cells) == intervals+1
    twice = sum(a+b for a, b in zip(cells, cells[1:]))
    area = twice/12500 if cells else None
    targets = {}
    for level in LEVELS:
        i = bisect_left(cells, level*625)
        targets[str(level)] = _first(i+1 if i < len(cells) else None, len(cells))
    events = _events(nav, poses, cells)
    issued = nav[:len(moves)]
    planning = [x["planner_ms"] for x in issued if _number(x.get("planner_ms"))
                and (x.get("decision_version") == x["version"] or not x.get("revalidated", False))]
    arrivals = [v for v, (q, x) in enumerate(zip(moves, issued), 2)
                if q.get("state") == "reached" and x["ok"] and x.get("target")
                and not (q["signed_m"] or q["turn_rad"])
                and near((q["x"], q["y"], q["yaw"]), x["target"])]
    outcomes = _outcomes(issued, moves, arrivals, events["feedback"])
    return dict(complete=complete, problems=problems, intervals=intervals, prefix_frames=len(cells),
                prefix_intervals=max(0, len(cells)-1), motion_intervals=len(moves),
                independent_counts=cell_counts is not None, twice_cell_sum=twice,
                integral_m2_s=area if complete else None, prefix_integral_m2_s=area,
                initial_m2=cells[0]/625 if cells else None, last_m2=cells[-1]/625 if cells else None,
                new_m2=(cells[-1]-cells[0])/625 if cells else None,
                time_to_area_s={k: v["time_s"] for k,v in targets.items()}, area_events=targets,
                first_crossing=_exits(poses), arrival_versions=arrivals,
                no_growth=_runs([a == b for a,b in zip(cells, cells[1:])]),
                no_translation=_runs([not q["signed_m"] for q in moves]),
                no_motion=_runs([not (q["signed_m"] or q["turn_rad"]) for q in moves]),
                pivot_intervals=sum(not q["signed_m"] and bool(q["turn_rad"]) for q in moves),
                distance_m=sum(abs(q["signed_m"]) for q in moves),
                reverse_m=sum(max(0., -q["signed_m"]) for q in moves),
                retraced_m=sum(retrace(poses)), rotation_rad=sum(abs(q["turn_rad"]) for q in moves),
                planning_median_ms=median(planning) if planning else None,
                planning_max_ms=max(planning, default=None), **events, **outcomes)
