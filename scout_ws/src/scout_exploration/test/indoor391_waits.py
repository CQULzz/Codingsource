"""Read the sealed TARE/Scout hybrid run, without decoding the CDR a second time.

The registered scorer is authoritative for the two-arm comparison. This
companion partitions the 390 issued steps and audits the five-scan hand-offs.
"""
from argparse import ArgumentParser
from collections import Counter
from itertools import groupby
from math import atan2, cos, dist, isfinite, remainder, sin, tau
import json
from pathlib import Path
import sys

WS = Path(__file__).resolve().parents[3]
STUDY = WS/"evidence/exploration/tunnel120_study"
FROZEN = STUDY/"build_frozen/src/scout_exploration/test"
sys.path.insert(0, str(FROZEN))
from indoor391_compare import N, PROTOCOL, describe
from tunnel_compare import TICK, check, lines, read, sealed, sha, terminal
from tunnel_wire import first_motion


DEFAULT = Path("/mnt/data/scout_research_20261219/sim77/tare39_01")
MANIFEST = "0b89bbbc1532b0d9ced5185b33db4f1c6016d172c2ce026adf5b05f55f934ae7"
AXIS_M = .1725
ZERO = ("first_four", "unassigned_later", "assigned_but_denied", "arrived", "other_still")
CLASSES = (*ZERO, "pivot", "translation")
EPS = 1.e-9


def bind(folder):
    # Check sealed text records and both exits. The independent registered
    # scorer checks the binary measurements and the ZIP contents separately.
    check(sha(STUDY/"tare_indoor.json") == MANIFEST, "different registered assets")
    spec = read(STUDY/"tare_indoor.json")
    build = read(folder/"build.json")
    check(spec["protocol"] == PROTOCOL and build == dict(spec["checked"], policy="tare",
          frame_budget=N, parent_frame_budget=1201, adapter_manifest=spec["tare"]), "wrong experiment")
    fb = folder/"feedback"
    bridge = folder/"bridge/evidence/tare"/folder.name
    for name, h in spec["tare"]["adapters"].items():
        check(sha(folder/"bridge/experiments/tare"/name) == h, "adapter drift")
    result, release, sweep = (read(folder/(name+".json")) for name in ("result","released","sweep"))
    check(result["terminal_verified"] is True and result["entity_frames_at_stop"] == N
          and result["reason"] == "terminal_receipt_sealed" and result["safety_ok"] is True
          and result["error"] is None and result["rc"] == 0 and release["GPU_use_released"]
          and release["owned_simulations_running"] == 0, "incomplete observation budget or release")
    track = list(lines(fb/"trajectory.jsonl"))
    last = terminal(fb,track,N)
    closure = sealed(fb,last)
    seal, native = read(fb/"seal.json"), read(folder/"native_check.json")
    check(sweep["poses"] == N and sweep["trajectory_sha256"] == closure["trajectory_sha256"]
          and sweep["ok"] and sweep["mesh_sha256"] == spec["tare"]["mesh_sha256"]
          and seal["chain"]["stage"] == "before_seal" and native["stage"] == "closed"
          and native["exit"] == release["native_exit"] == read(bridge/"exit.json")
          and native["exit"]["all_reaped"] and native["native_groups"] == N//5
          and native["observations"] == N and native["intervals"] == N-1
          and native["terminal_issued"] and not native["terminal_executed"], "incomplete native closure")
    for name in ("native.jsonl","decisions.jsonl","receipts.jsonl","terminal.json"):
        path = bridge/name
        check(sha(path) == seal["chain"]["sha256"][str(path)] == native["sha256"][str(path)],
              "unbound native record "+name)
    nav = [q["source_status"] for q in track[1:]] + [last["source_status"]]
    plans = list(lines(bridge/"decisions.jsonl"))
    check(len(plans) == len(nav) == N and all(p["navigation"] == x and p["tare"] == x["tare"]
          and q["cloud_sha256"] == p["cloud_sha256"] for p,x,q in zip(plans,nav,track)),
          "different bridge decision")
    events = list(lines(bridge/"native.jsonl"))
    check(sum(e["event"]=="startup_excluded" and e["index"]==0 for e in events)==1,
          "unverified startup exclusion")
    return track, nav, events, closure, native, [p["path"] for p in plans]


def bucket(x,q):
    d,a = q["signed_m"],q["turn_rad"]
    v,p = x["version"],x["tare"]
    check(v == q["source_version"] == p["index"] and
          x["stamp_ns"] == q["source_plan_ns"] == q["nav_ack_ns"] == v*TICK and
          q["stamp_ns"] == (v+1)*TICK and isfinite(d) and isfinite(a) and
          not (d and a) and abs(d) <= .0600001 and abs(a) <= .1200001 and
          x["ok"] == bool(x["path_poses"]), "step/permission mismatch")
    if not x["ok"]:
        check(not d and not a and q["state"] == "stopped", "motion on denied step")
        if v < 5:
            check(p["state"] == "await_first" and p["goal"] is None, "startup motion")
            return "first_four"
        return "unassigned_later" if p["goal"] is None else "assigned_but_denied"
    check(v >= 5 and p["goal"] is not None and x["requested_goal"] == p["goal"], "unassigned movement")
    if q["state"] == "reached":
        check(not d and not a, "moving arrival")
        return "arrived"
    return "translation" if d else "pivot" if a else "other_still"


def delta(a,b):
    if a is None or b is None:
        return None
    return [dist(a[:2],b[:2]), abs(remainder(a[2]-b[2],tau))]


def pivot_runs(cats,track,nav):
    runs = []
    for key,group in groupby(range(1,N),lambda v: cats[v-1]):
        if key != "pivot":
            continue
        vs = list(group)
        lo,hi = vs[0],vs[-1]
        xy = track[lo-1]["odom_xyyaw"][:2]
        check(all(dist(xy,track[v]["odom_xyyaw"][:2]) < 2.e-7 for v in vs), "pivot position mismatch")
        turns = [track[v]["turn_rad"] for v in vs]
        groups = sorted({nav[v-1]["tare"]["source_frame"] for v in vs})
        runs.append(dict(source_versions=[lo,hi],task_seconds=[(lo-1)/10,hi/10],xy=xy,ticks=len(vs),
            group_versions=groups,new_groups_within=[v for v in vs if v%5==0],
            signed_turn_rad=sum(turns),abs_turn_rad=sum(map(abs,turns)),
            sign_reversals=[v for v in vs[1:] if track[v]["turn_rad"]*track[v-1]["turn_rad"]<0],
            added_cells=nav[hi]["measured_cells"]-nav[lo-1]["measured_cells"]))
    return runs


def lead(route):
    """Time the fixed, already-issued path only. No subsequent permission is assumed."""
    if not route:
        return [], None
    x,y,h = route[0]
    j,turns = 0,[]
    for _ in range(30*len(route)+1):
        j,d,a = first_motion((x,y,h),route,j)
        if d or not a:
            return turns, (len(turns)+1 if d else None)
        turns.append(a)
        h += a
    raise ValueError("unexpected pivot loop in issued Path")


def transitions(nav,track,events,categories,paths):
    scans = [e for e in events if e["event"] == "input"]
    points = [e for e in events if e["event"] == "way_point"]
    check([e["index"] for e in scans] == list(range(1,N+1)) and
          [e["index"] for e in points] == list(range(5,N+1,5)), "native scan cadence")
    groups = []
    for point in points:
        v = point["index"]
        x = nav[v-1]
        t = x["tare"]
        raw = point["xyz"]
        a = scans[v-1]["axis_xyz"]
        start = track[v-2]
        check(dist(a[:2], [start["x"]+AXIS_M*cos(start["yaw"]),start["y"]+AXIS_M*sin(start["yaw"])])
              < 2.e-7, "incorrect start-of-scan axis")
        if t["state"] == "new":
            h = atan2(raw[1]-a[1],raw[0]-a[0])
            expected = [raw[0]-AXIS_M*cos(h),raw[1]-AXIS_M*sin(h),h]
            check(t["sensor_xyz"] == raw and t["source_frame"] == v and
                  dist(t["goal"],expected) < 1.e-10, "different coordinate conversion")
        stop = min(v+5,N)
        kinds = Counter(categories[v-1:stop-1])
        turns,first = lead(paths[v-1])
        actual = [track[j]["turn_rad"] for j in range(v,stop)]
        matches = len(actual) <= len(turns) and dist(turns[:len(actual)],actual) < 2.e-7
        prev = nav[v-2]
        group = dict(version=v, source_versions=[v,stop-1], task_seconds=[(v-1)/10,(stop-1)/10],
                     native_xyz=raw, state=t["state"], converted_goal=t["goal"],
                     lattice_goal=x.get("lattice_goal"), planned_end=x.get("planned_end"),
                     counts=dict(kinds), cumulative_rotation_rad=sum(abs(q["turn_rad"]) for q in track[v:stop]),
                     distance_m=sum(abs(q["signed_m"]) for q in track[v:stop]),
                     first_command=categories[v-1], entry_status=x["status"],
                     fixed_path_first_translation_tick=first, fixed_path_leading_turns_rad=turns,
                     all_steps_match_leading_turns=matches)
        if groups:
            prior = groups[-1]
            group.update(raw_waypoint_xy_delta_m=dist(raw[:2],prior["native_xyz"][:2]),
                         converted_delta_m_rad=delta(t["goal"],prior["converted_goal"]),
                         lattice_delta_m_rad=delta(x.get("lattice_goal"),prior["lattice_goal"]),
                         preceding_tracking=track[v-1]["state"]=="tracking",
                         previous_to_new_end_m_rad=delta(x.get("planned_end"),prev.get("planned_end")))
        groups.append(group)
    check(sum(sum(g["counts"].values()) for g in groups) == N-5, "five-scan partition")
    def subset(rows):
        return dict(versions=[g["version"] for g in rows],
                    intervals=sum(sum(g["counts"].values()) for g in rows),
                    pivot_ticks=sum(g["counts"].get("pivot",0) for g in rows),
                    initial_pivots=sum(g["first_command"]=="pivot" for g in rows),
                    changed_converted_yaws=sum(g["converted_delta_m_rad"][1]>EPS for g in rows),
                    changed_lattice_yaws=sum(g["lattice_delta_m_rad"] is not None and
                                            g["lattice_delta_m_rad"][1]>EPS for g in rows),
                    changed_ends=sum(g["previous_to_new_end_m_rad"] is not None and
                                     max(g["previous_to_new_end_m_rad"])>EPS for g in rows),
                    ongoing_at_boundary=sum(g["preceding_tracking"] for g in rows))
    comparable = [g for g in groups[1:] if g["converted_delta_m_rad"] is not None]
    repeated = [g for g in comparable if g["raw_waypoint_xy_delta_m"] <= EPS]
    same = [g for g in comparable if g["lattice_delta_m_rad"] is not None
            and max(g["lattice_delta_m_rad"]) <= EPS]
    return dict(all_groups=groups, adjacent_assigned=subset(comparable), repeated_waypoint=subset(repeated),
                changed_waypoint=subset([g for g in comparable if g not in repeated]),
                same_lattice=subset(same), repeated_waypoint_same_lattice=subset([g for g in same if g in repeated]),
                eps_m_or_rad=EPS)


def audit(folder):
    track,nav,events,closure,native,paths = bind(folder.resolve())
    ref = describe(track,nav,"tare")
    cats = [bucket(x,q) for x,q in zip(nav[:-1],track[1:])]
    counts = {k:cats.count(k) for k in CLASSES}
    check(len(cats) == sum(counts.values()) == N-1 and counts["first_four"] == 4
          and sum(counts[k] for k in ZERO) == native["zero_steps"] == ref["zero_motion_intervals"]
          and counts["assigned_but_denied"] == ref["refused_target_intervals"]
          and counts["unassigned_later"]+4 == ref["no_target_intervals"]
          and sum(counts[k] for k in ZERO[:3]) == native["refused_steps"] == ref["no_permission_intervals"]
          and len(ref["reset_versions"]) == native["resets"], "disagreement with registered counts")
    # Each interval includes its own readback. These are descriptive associations,
    # not independent counterfactual changes to coverage.
    cells = [x["measured_cells"] for x in nav]
    rows = {}
    for name,n in counts.items():
        vs = [v for v,k in enumerate(cats,1) if k == name]
        rows[name] = dict(count=n,seconds=n/10,source_versions=vs,
            states=dict(Counter(nav[v-1]["tare"]["state"] for v in vs)),
            statuses=dict(Counter(nav[v-1]["status"] for v in vs)),
            distance_m=sum(abs(track[v]["signed_m"]) for v in vs),
            abs_turn_rad=sum(abs(track[v]["turn_rad"]) for v in vs),
            added_cells=sum(cells[v]-cells[v-1] for v in vs),
            twice_cell_sum=sum(cells[v]+cells[v-1] for v in vs))
    summary = {k:ref[k] for k in ("first_permission","first_motion","first_translation","reset_versions",
        "original_groups","ungrouped_scans","assigned_groups","group_status","any_tracking_arrival_groups",
        "exact_goal_arrival_groups","exact_goal_rate","zero_motion_intervals","no_permission_intervals",
        "terminal_state","arrived_entities")}
    check(sum(x["added_cells"] for x in rows.values()) == cells[-1]-cells[0] and
          all(a<=b for a,b in zip(cells,cells[1:])), "increment partition")
    summary.update(measured_m2_s=sum(x["twice_cell_sum"] for x in rows.values())/12500,
                   last_measured_m2=cells[-1]/625,
                   new_group_wall_ms=round(sum(x["tare"]["waiting_ms"] for x in nav[:-1] if x["version"]%5==0),3),
                   other_issued_wall_ms=round(sum(x["tare"]["waiting_ms"] for x in nav[:-1] if x["version"]%5),3),
                   terminal_bridge_wall_ms=nav[-1]["tare"]["waiting_ms"],
                   reset_requested_at=[e["index"] for e in events if e["event"]=="reset_requested"])
    check([v+1 for v in summary["reset_requested_at"]] == ref["reset_versions"], "stale reset")
    summary["last_gain_version"] = max((i+2 for i,(a,b) in enumerate(zip(cells,cells[1:])) if b>a),
                                        default=None)
    return dict(scope="TARE native five-scan waypoints, Scout planning and execution. "
                "Receipt counts only. No causal attribution or independent CDR decoding.",
                root=str(folder.resolve()),closure=closure,exit_codes=native["exit"]["codes"],
                summary=summary,classes=rows,pivot_runs=pivot_runs(cats,track,nav),
                transitions=transitions(nav,track,events,cats,paths))


if __name__ == "__main__":
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("trial",type=Path,nargs="?",default=DEFAULT)
    print(json.dumps(audit(cli.parse_args().trial),indent=2,allow_nan=False))
