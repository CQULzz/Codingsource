"""Audit traditional policies with the original chronological Indoor observations."""
import argparse
import json
from math import dist
from pathlib import Path
from time import perf_counter

from preflight_study import _branch, _cache, RESELECT
from audit_capture import paired, read_nav
from compare_closed_loop import check, near, sha
from sim_snapshots import observations
from scout_exploration.path_value import TICK, digest, evidence_digest
from scout_exploration.policy import TRADITIONAL
from scout_exploration.traditional import boundary, regions, CARDINAL, ADJACENT
from scout_navigation.engine import Engine
from scout_navigation.explore import frontier
from scout_navigation.terrain import world


def inspect_boundary(m):
    """Independent scalar check of tile halos, labels and 8-connected adjacency."""
    expected = {(x,y) for x,y in m.direct
                if any((x+i,y+j) not in m.seen and (x+i,y+j) not in m.veto for i,j in CARDINAL)}
    components = list(regions(m))
    labels = {p:k for k,part in enumerate(components) for p in part}
    check(expected == boundary(m) == set(labels) and len(expected) == sum(map(len,components)),
          "boundary or component partition mismatch")
    for (x,y),k in labels.items():
        check(all(labels.get((x+i,y+j),k) == k for i,j in ADJACENT), "split component")
    return components


def verify_fresh(arm,components):
    m,policy = arm.mission,arm.policy
    before = evidence_digest(m)
    x = json.loads(json.dumps(arm.plan(),allow_nan=False))
    check(evidence_digest(m) == before and x["measured_cells"] == len(m.measured_seen),
          "decision changed measured evidence")
    check(x.get("continuation_trials",0) == 0 and not x.get("successor"), "successor used")
    z = dict(policy=policy,status=x["status"],measured_cells=x["measured_cells"],
             planner_ms=x["planner_ms"],end=None,evidence_sha256=before)
    if not x["ok"]:
        check(not x["word"] and not arm.path, "motion on rejection")
        return dict(z,causes=x.get("decision_causes",[]))
    c = x["exploration_choice"]
    check(c["policy"] == policy and x["decision_version"] == m.version and c["next_goal"] is None
          and c["ns"] == c["total_ns"] <= 150*TICK and c["ns"] % TICK == 0, "invalid first leg")
    a = c["traditional_audit"]
    menu = a["menu"]
    check(a["evidence_sha256"] == before and a["menu_sha256"] == digest(menu)
          and a["scope"] == "with_ingress", "control input mismatch")
    ranked = []
    front = {tuple(t["xy"]):t for t in (a["frontiers"] or {}).get("nominated",[])}
    for xy,t in front.items():
        cell,hit = tuple(t["edge"]),tuple(t["ray_hit"])
        check(xy in m.direct and cell in components[t["region"]] and cell in m.direct
              and len(components[t["region"]]) == t["edge_count"]
              and dist(cell,hit) == 1 and hit not in m.seen and hit not in m.veto
              and hit in frontier(m,xy), "invalid projection or ray witness")
    root_gain = frontier(m,m.root[:2]) if menu["bootstrap"] else set()
    for i,(end,word,margin,ticks,gain) in enumerate(menu["first"]):
        p = m.layer.replay(m.root,word,audit=True)
        xy = tuple(end[:2])
        check(p["ok"] and list(p["end"]) == end and any(u in word for u in "FR"),"invalid offered motion")
        count = len(frontier(m,xy)-root_gain)
        check(a["endpoint_gains"][i] == count and count > 0,"incorrect endpoint count")
        if ticks > 150 or not gain:
            continue
        if menu["bootstrap"]:
            key = (-gain*1.e9/(ticks*TICK),)
        elif policy == "frontier_nearest_ticks":
            key = (not a["unvisited"][i],front[xy]["small"])
        elif policy == "gain_ticks":
            key = (-count,)
        else:
            key = ()
        ranked.append(((*key,ticks,-margin,end),i))
    order = [i for _,i in sorted(ranked)]
    check(order == a["ordered_indices"] and order[0] == c["index"],"ranking mismatch")
    u,w,_,n,_ = menu["first"][order[0]]
    check(u == c["end"] and c["ns"] == n*TICK and x["word"] == x["ingress"]+w
          and near(world(u),x["target"]) and near(x["target"],arm.path[-1]), "dispatch mismatch")
    return dict(z,criterion=a["criterion"],end=u,first_word=x["word"],bootstrap=menu["bootstrap"],
                control_ticks=n,endpoint_gain=c["endpoint_gain"],path_gain=c["path_gain"],
                frontier=c.get("frontier"),audit=a)


def compare_prefix(e):
    before = _cache(e.graph)
    m = e.mission
    evidence = evidence_digest(m)
    components = inspect_boundary(m)
    answers = {p:verify_fresh(_branch(e,p),components) for p in TRADITIONAL}
    rate = _branch(e,"rate_path_ticks")
    x = json.loads(json.dumps(rate.plan(),allow_nan=False))
    c = x.get("exploration_choice")
    if c:
        for key in ("nearest_ticks","gain_ticks"):
            a = answers[key]["audit"]
            check(a["menu"] == c["route_audit"]["menu"] and a["same_menu_path_rate"]["end"] == c["end"],
                  "same-menu controls got a different first-leg menu")
    check(_cache(e.graph) == before and evidence_digest(m) == evidence, "audit changed live history")
    return dict(version=m.version,stamp_ns=m.ns,root=m.root,measured_cells=len(m.measured_seen),
                boundary_cells=sum(map(len,components)),regions=len(components),sites=len(e.graph.sites),
                rate_path_ticks=(c["end"] if c else None),arms=answers)


def run(folder):
    started = perf_counter()
    check(__debug__,"CDR validation requires assertions")
    compact = (folder/"verified.json").exists()
    if compact:
        verified = json.loads((folder/"verified.json").read_text())
        check(not verified["first_differences"] and verified["complete_source_acks"]
              and verified["sweep_ok"] and verified["verified_pairs"] == 87, "unverified capture")
        data,archive_hash = paired(folder),verified["archive_sha256"]
        schedule = RESELECT
    else:
        check(json.loads((folder/"sweep.json").read_text())["ok"],"unverified simulator trace")
        path, = (folder/"observations").glob("*.db3")
        data,archive_hash = observations(path),sha(path)
        schedule = RESELECT[:3]
    engine = Engine(mode="exploration",sim_prior=True)
    archived = iter(read_nav(folder))
    results = []
    with (folder/"trajectory.jsonl").open() as f:
        for i,(packet,pose,gear) in enumerate(data,1):
            step,ref = json.loads(next(f)),next(archived)
            check(step["stamp_ns"] == ref["stamp_ns"] == packet["ns"] == i*TICK
                  and dist(step["odom_xyyaw"],pose)<1.e-7, "unmatched observation")
            if step["state"] == "reached":
                check(step["source_version"] == i-1 and engine.decision and near(pose,engine.target)
                      and engine.feedback("reached"), "missing earlier receipt")
            engine.ingest(packet,pose,gear)
            check((i in schedule) == (i == 1 or step["state"] == "reached"),"unexpected selection")
            if i in schedule:
                result = compare_prefix(engine)
                result["recorded_pair"] = ref["exploration_choice"]["end"]
                results.append(result)
            actual = json.loads(json.dumps(engine.plan(),allow_nan=False))
            for k in ("grid_root","status","decision_version","word","target","measured_cells","scored","veto"):
                check(actual[k] == ref[k], f"historical pair diverged at v{i} {k}")
            # The earlier Tunnel recorder predates the extra ranking diagnostics.
            for k in ("end","gain","ns","next_goal","predicted_union","continuation"):
                check(actual["exploration_choice"][k] == ref["exploration_choice"][k],
                      f"historical selection mismatch at v{i} {k}")
            if compact:
                check(actual["exploration_choice"] == ref["exploration_choice"]
                      and actual["last_feedback"] == ref["last_feedback"],"historical receipt mismatch")
            if i == schedule[-1]:
                break
    check(i == schedule[-1] and [r["version"] for r in results] == list(schedule), "incomplete test")
    return dict(scope="Offline shadow decisions only, original pair trajectory",
                archive_sha256=archive_hash,matched_original_frames=i,
                policies=TRADITIONAL,decisions=results,elapsed_wall_s=perf_counter()-started)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder",type=Path)
    print(json.dumps(run(cli.parse_args().folder),indent=2,allow_nan=False))
