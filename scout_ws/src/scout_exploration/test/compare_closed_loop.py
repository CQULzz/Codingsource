"""Independent frozen 39 s Indoor comparison. Reads only evidence, never DDS."""
import argparse
from collections import Counter, defaultdict
from hashlib import sha256
from itertools import groupby
import json
from math import atan2, ceil, dist, hypot, isclose, remainder, tau
from pathlib import Path
from statistics import median
import tarfile


TICK = 100_000_000
N = 390
CELL_AREA = .04**2
# Frozen scout_navigation/lattice.py. Keep the diagnostic independent of the
# installed ROS stack. Every endpoint and completed duration is cross-checked.
V = ((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
     (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))


def check(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def archive(folder):
    expected = {}
    for line in (folder/"sources.sha256").read_text().splitlines():
        digest, name = line.split(None, 1)
        check(name not in expected, "duplicate source")
        expected[name] = digest
    actual = {}
    with tarfile.open(folder/"src.tar.gz") as tar:
        for f in tar:
            if f.isdir():
                continue
            check(f.isfile() and f.name not in actual, "bad archive member")
            actual[f.name] = sha256(tar.extractfile(f).read()).hexdigest()
    check(actual == expected, "frozen source mismatch")
    return sha(folder/"sources.sha256")


def near(a, b):
    return dist(a[:2], b[:2]) < 1.e-7 and abs(remainder(a[2]-b[2], tau)) < 1.e-7


def read(sim, policy, manifest):
    folder = sim/("indoor_explorelongrviz"+policy+"39")
    files = ("build.json", "cmd.json", "result.json", "trajectory.jsonl", "audit.jsonl", "sweep.json")
    hashes = {name: sha(folder/name) for name in files}
    def obj(name):
        return json.loads((folder/name).read_text())
    def lines(name):
        with (folder/name).open() as f:
            yield from map(json.loads, f)
    build, cmd, end, sweep = map(obj, ("build.json", "cmd.json", "result.json", "sweep.json"))
    check(build["policy"] == policy and build["sources_manifest_sha256"] == manifest
          and build["frame_budget"] == N and build["sim_tick_ns"] == TICK, "wrong build or budget")
    check(end["rc"] == 0 and end["reason"] == "39 s entity budget reached", "run incomplete")
    check(cmd[:4] == ["ros2", "launch", "scout_bringup", "exploration.launch.py"]
          and "policy:="+policy in cmd and "scene:=indoor" in cmd, "incorrect launch")
    check(sweep["ok"] and sweep["trajectory_sha256"] == hashes["trajectory.jsonl"]
          and sweep["poses"] == N, "no matching swept-body audit")
    track = list(lines("trajectory.jsonl"))
    check([q["stamp_ns"] for q in track] == [TICK*i for i in range(1, N+1)], "missing entity data")
    nav = [x["result"] for x in lines("audit.jsonl") if x["topic"] == "navigation_status"]
    check(len(nav) in (N-1, N), "missing or extra feedback")
    for i, x in enumerate(nav, 1):
        q = track[i-1]
        check(x["version"] == i and x["stamp_ns"] == i*TICK == x["map_ns"] == x["plan_ns"],
              "timestamp mismatch")
        check(near(x["measured_pose"], [q["x"], q["y"], q["yaw"]]), "pose mismatch")
        check(isclose(x["measured_cells"]*CELL_AREA, x["measured_m2"], abs_tol=1.e-7)
              and (i == 1 or nav[i-2]["measured_cells"] <= x["measured_cells"]), "invalid coverage")
        if i < N:
            step = track[i]
            check(step["source_version"] == i and step["source_plan_ns"] == step["nav_ack_ns"] == i*TICK,
                  "unmatched execution ack")
            if step["signed_m"] or step["turn_rad"]:
                check(x["ok"], "motion after rejection")
            check(isclose(hypot(step["x"]-q["x"], step["y"]-q["y"]), abs(step["signed_m"]), abs_tol=1.e-7)
                  and abs(remainder(step["yaw"]-q["yaw"]-step["turn_rad"], tau)) < 1.e-7,
                  "motion and entity disagree")
    return dict(policy=policy, log_hashes=hashes, install=build["install_sha256"], mesh=sweep["mesh_sha256"],
                launch=[x for x in cmd if not x.startswith(("policy:=", "record:="))],
                track=track, nav=nav, elapsed_wall_s=end["elapsed"])


def retrace(track):
    """Length travelling on a previously occupied centreline interval in either direction.

    Parameterize each line by its unit direction and signed normal offset.
    Collinear intervals are merged before measuring the newly retraced part.
    Mere crossings, adjacent lanes and pivots contribute zero.
    """
    lines = defaultdict(list)
    result = [0.]
    for p, q in zip(track, track[1:]):
        dx, dy = q["x"]-p["x"], q["y"]-p["y"]
        length = hypot(dx, dy)
        if length < 1.e-8:
            result.append(0.)
            continue
        sign = 1 if dx > 1.e-8 or (abs(dx) <= 1.e-8 and dy > 0) else -1
        u, v = sign*dx/length, sign*dy/length
        key = tuple(round(z, 7) for z in (u, v, -v*p["x"]+u*p["y"]))
        lo, hi = sorted(u*r["x"]+v*r["y"] for r in (p, q))
        old = lines[key]
        result.append(sum(max(0., min(hi,b)-max(lo,a)) for a,b in old))
        merged = []
        for a,b in sorted(old + [[lo,hi]]):
            if not merged or a > merged[-1][1]+1.e-8:
                merged.append([a,b])
            else:
                merged[-1][1] = max(merged[-1][1], b)
        lines[key] = merged
    return result


def longest(indexed):
    runs = []
    for state, group in groupby(indexed, key=lambda pair: pair[1]):
        ticks = [v for v, _ in group]
        if state:
            runs.append((len(ticks), ticks[0], ticks[-1]))
    n, start, end = max(runs, key=lambda row: row[0], default=(0, None, None))
    return dict(ticks=n, first=start, last=end)


def expand(start, word):
    """Integer XY sequence after each translation, heading, gear and 0.1 s ticks."""
    x,y,h,g = start
    path, ticks = [(x,y,h,g)], 0
    for cmd in word:
        check(cmd in "FR+-", "unknown motion")
        dx,dy = V[h]
        if cmd in "+-":
            h = (h+(1 if cmd == "+" else -1)) % 16
            angle = abs(remainder(atan2(V[h][1],V[h][0])-atan2(dy,dx), tau))
            ticks += ceil(angle/.12-1.e-9)
        else:
            g = 1 if cmd == "F" else -1
            x,y = x+g*dx,y+g*dy
            ticks += ceil(hypot(dx,dy)*.04/.06-1.e-9)
            path.append((x,y,h,g))
    return path, ticks+1, [x,y,h,g]  # the final acknowledgement takes one tick


def branch_geometry(a, b, split):
    p, r = (run["nav"][split-1] for run in (a,b))
    c, s = p["exploration_choice"], r["exploration_choice"]
    check(c["continuation"] == "verified" and not p["ingress"] and not r["ingress"],
          "fork does not have a directly comparable two-station alternative")
    x,t1,u = expand(p["grid_root"], p["word"])
    y,t2,v = expand(u, c["next_word"])
    z,tr,w = expand(r["grid_root"], r["word"])
    check(u == c["end"] and v == c["next_end"] and w == s["end"], "fork expansion mismatch")
    xyh = x+y[1:]
    same = [q[:2] for q in xyh] == [q[:2] for q in z]
    opposite = same and all((q[2]-k[2])%16 == 8 and q[3] == -k[3] for q,k in zip(xyh[1:],z[1:]))
    # This is a presence test, not a claim that an earlier scan would observe
    # the same ground cells. Occlusion and map updates remain unobserved here.
    def hit(run, goal):
        place = [a*.04 for a in goal[:2]]
        for j, q in enumerate(run["track"][split:], split+1):
            if dist(q["odom_xyyaw"][:2], place) < 1.e-7:
                return dict(tick=j, pose=q["odom_xyyaw"])
        return None
    return dict(poses_including_root=[len(xyh),len(z)], equal_xy_in_order=same,
                all_translation_headings_and_gears_opposite=opposite,
                xy_lattice_sequence=[q[:2] for q in xyh], intermediate=u,
                pair_intermediate_hit=hit(a,u), rate_intermediate_hit=hit(b,u),
                pair_predicted_terminal=v, rate_terminal=w, pair_later_hit_predicted_xy=hit(a,v),
                rate_terminal_hit=hit(b,w), pair_ticks=[t1,t2], rate_ticks=tr,
                pair_original_gain=c["predicted_union"], rate_original_gain=s["gain"],
                pair_gain_per_tick_second=c["predicted_union"]*10/(t1+t2),
                rate_gain_per_tick_second=s["gain"]*10/tr,
                rate_if_same_two_views_per_tick_second=c["predicted_union"]*10/tr if same else None)


def decisions(run):
    nav, track, policy = run["nav"], run["track"], run["policy"]
    choices = [r for r in nav if r.get("decision_version") == r["version"]
               and r.get("decision_status") == "selected" and r["ok"]]
    check(len({r["decision_id"] for r in choices}) == len(choices), "duplicate decisions")
    check(len(choices) > 0, "no new choices")
    rows = []
    for i, x in enumerate(choices):
        c, v = x["exploration_choice"], x["version"]
        menu = c["same_menu"]
        check(c["policy"] == policy and x["status"] == "verified", "wrong choice")
        for name in ("rate", "approx"):
            check(menu["first_diff_"+name] == (c["end"] != menu[name+"_end"]), "invalid counterfactual")
        if policy == "rate":
            check(not menu["first_diff_rate"] and x["continuation_trials"] == 0, "rate mismatch")
        nxt = choices[i+1] if i+1 < len(choices) else None
        end = nxt["version"] if nxt else len(nav)
        window = track[v:nxt["version"] if nxt else len(track)]
        arrived = [q for q in window if q["state"] == "reached"]
        check(not x["ingress"], "motion time comparison only supports on-lattice starts")
        _,ticks,endpoint = expand(x["grid_root"], x["word"])
        check(endpoint == c["end"], "unmatched endpoint")
        if arrived:
            check(arrived[0]["stamp_ns"] == (v+ticks)*TICK, "tick model not confirmed by arrival")
        check(len(arrived) <= 1 and all(near(q["odom_xyyaw"], x["target"]) for q in arrived),
              "unattributed arrival")
        if nxt and arrived:
            check(nxt["last_feedback"]["decision_id"] == x["decision_id"]
                  and nxt["last_feedback"]["outcome"] == "reached", "missing receipt")
        next_goal = c["next_goal"]
        realized = None
        if next_goal and nxt and arrived:
            actual = nxt["exploration_choice"]["end"]
            realized = dict(next_selection=actual, same_xy=actual[:2] == next_goal[:2],
                            same_pose=actual[:3] == next_goal[:3],
                            separation_m=round(.04*dist(actual[:2], next_goal[:2]), 6))
        rows.append(dict(version=v, pose=x["measured_pose"], measured_m2=x["measured_m2"],
                         end=c["end"], target=x["target"], candidates=x["exploration_candidates"],
                         gain=c["gain"], union=c["predicted_union"], score=c["score"], same_menu=menu,
                         trials=x["continuation_trials"], verified=x["verified_continuations"],
                         next_goal=next_goal, continuation=c["continuation"], realized=realized,
                         selected_approx_next_equal=(next_goal == menu["approx_next"]),
                         planner_ms=x["planner_ms"], reached=bool(arrived), end_tick=end,
                         first_nominal_s=c["ns"]/1.e9, first_control_ticks=ticks,
                         tick_model_checked=bool(arrived),
                         delta_m2=round(nav[end-1]["measured_m2"]-x["measured_m2"], 6),
                         reverse_m=round(sum(max(-q["signed_m"], 0.) for q in window), 6),
                         retraced_m=round(sum(run["repeat"][v:nxt["version"] if nxt else len(track)]), 6)))
    return rows


def metrics(run, start, stop, *, last_motion):
    nav, track = run["nav"], run["track"]
    sample = nav[start-1:stop]
    movement = track[start:last_motion]
    a = [x["measured_m2"] for x in sample]
    plateau = longest((i, x == y) for i,(x,y) in enumerate(zip(a, a[1:]), start+1))
    travelled = sum(abs(q["signed_m"]) for q in movement)
    reverse = sum(max(-q["signed_m"],0.) for q in movement)
    area_time = sum((x+y)*.05 for x,y in zip(a, a[1:]))
    return dict(measured_ticks=[start,stop], motion_ticks=[start+1,last_motion],
                initial_m2=a[0], final_m2=a[-1], new_m2=round(a[-1]-a[0], 6),
                measured_auc_m2s=round(area_time, 6),
                since_start_auc_m2s=round(area_time-a[0]*(stop-start)*.1, 6),
                path_m=round(travelled, 6), reverse_m=round(reverse, 6),
                reverse_fraction=round(reverse/travelled, 6) if travelled else None,
                retraced_m=round(sum(run["repeat"][start:last_motion]), 6),
                rotation_rad=round(sum(abs(q["turn_rad"]) for q in movement), 6),
                no_growth=plateau,
                no_motion=longest((i, not(q["signed_m"] or q["turn_rad"])) for i,q in enumerate(movement,start+1)),
                no_translation=longest((i, not q["signed_m"]) for i,q in enumerate(movement,start+1)),
                zero_gain_ticks=sum(x==y for x,y in zip(a,a[1:])),
                states=dict(Counter(q["state"] for q in movement)))


def compare(sim):
    manifest = archive(sim/"pair_rate_39s")
    a,b = [read(sim, name, manifest) for name in ("pair", "rate")]
    for field in ("install", "mesh", "launch"):
        check(a[field] == b[field], "experiment condition mismatch: "+field)
    def first(field):
        return next((i for i,(x,y) in enumerate(zip(a["nav"],b["nav"]),1) if x[field] != y[field]), None)
    def first_entity(field):
        return next((i for i,(x,y) in enumerate(zip(a["track"],b["track"]),1)
                     if x[field] != y[field]), None)
    diff = {k:first(k) for k in ("target","word","measured_pose","measured_cells","observed_cells",
                                  "scored","veto","sites","grid_root","exploration_candidates")}
    diff.update({k:first_entity(k) for k in ("cloud_sha256","odom_xyyaw","signed_m","turn_rad")})
    split = diff["target"]
    check(split is not None and diff["word"] == split, "no joint target/action split")
    check(all(x is None or x > split for k,x in diff.items() if k not in ("target","word")),
          "different observed prefix or menu size before branching")
    stop = min(len(a["nav"]),len(b["nav"]))
    result = dict(manifest=manifest, install_sha256=a["install"], mesh_sha256=a["mesh"],
                  first_difference=diff, common_measurement_stop=stop,
                  fork=branch_geometry(a,b,split), runs={})
    rank = []
    for run in (a,b):
        run["repeat"] = retrace(run["track"])
        rows = decisions(run)
        by_version = {x["version"]:x for x in rows}
        branch = by_version[split]
        menu = branch["same_menu"]
        rank.append({k:menu[k] for k in ("rate_end","rate_score","approx_end","approx_score","approx_next")})
        selected = [x for x in rows if x["continuation"] == "verified"]
        result["runs"][run["policy"]] = dict(
            log_hashes=run["log_hashes"], wall_s=run["elapsed_wall_s"],
            nav_records=len(run["nav"]), statuses=dict(Counter(x["status"] for x in run["nav"])),
            whole=metrics(run,1,stop,last_motion=N), after_split=metrics(run,split,stop,last_motion=N),
            decisions=rows, planning_median_ms=median(x["planner_ms"] for x in rows),
            first_diff_rate=[x["version"] for x in rows if x["same_menu"]["first_diff_rate"]],
            first_diff_approx=[x["version"] for x in rows if x["same_menu"]["first_diff_approx"]],
            next_diff_approx=[x["version"] for x in rows if not x["selected_approx_next_equal"]],
            trials=sum(x["trials"] for x in rows), verified=sum(x["verified"] for x in rows),
            selected_verified=len(selected), observable_next=sum(x["realized"] is not None for x in selected),
            realized_next_pose=sum(bool(x["realized"] and x["realized"]["same_pose"]) for x in selected))
    result["same_branch_winners_and_scores"] = rank[0] == rank[1]
    check(rank[0] == rank[1], "counterfactual winners differ at fork")
    gap = [round(x["measured_m2"]-y["measured_m2"], 7) for x,y in zip(a["nav"],b["nav"])]
    result["pair_minus_rate"] = dict(
        leading_ticks=sum(d>0 for d in gap[split:]), trailing_ticks=sum(d<0 for d in gap[split:]),
        tied_ticks=sum(d==0 for d in gap[split:]), worst_m2=min(gap), worst_tick=gap.index(min(gap))+1,
        best_m2=max(gap), best_tick=gap.index(max(gap))+1,
        checkpoint_m2={v:gap[v-1] for v in sorted({split, stop, *range(100,stop,50)})},
        whole={k:round(result["runs"]["pair"]["whole"][k]-result["runs"]["rate"]["whole"][k],6)
               for k in ("final_m2","measured_auc_m2s","path_m","reverse_m","retraced_m","rotation_rad")})
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("sim", type=Path, help="scout_ws/evidence/sim")
    print(json.dumps(compare(cli.parse_args().sim), indent=2, allow_nan=False))
