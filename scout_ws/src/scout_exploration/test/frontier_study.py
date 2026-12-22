"""Independent Indoor nearest-frontier vs verified-lookahead system comparison.

Only 'run' starts the existing ROS launch. This protocol cannot consume the
three-policy study's archive, installation metadata or results.
"""
import argparse
import json
from pathlib import Path

from compare_closed_loop import archive, check, expand, sha, TICK, N
from compare_study import digest, read_arm, selection
from path_ticks_study import PROTOCOL, freeze, verify, run_once
from study_motion import summarize


POLICIES = ("frontier_nearest_ticks","pair_path_ticks")
FRONTIER = dict(PROTOCOL,order=list(POLICIES),comparisons=["pair-frontier"],
                study="nearest_observable_frontier",minimum_edge_cells=19,
                distinct_candidates=True,successor_proposals_by_policy=[0,6])


def validate_frontier(x):
    c = x["exploration_choice"]
    a = c["traditional_audit"]
    menu = a["menu"]
    check(c["policy"] == POLICIES[0] and x["status"] == "verified" and x["ok"]
          and x["continuation_trials"] == 0 and not c["next_goal"] and not x["successor"]
          and a["scope"] == "with_ingress" and a["menu_sha256"] == digest(menu)
          and menu["root"] == x["grid_root"] and menu["bootstrap"] == x["bootstrap"]
          and menu["budget_ns"] == 150*TICK and not menu["proposed"] and len(menu["ports"]) <= 8,
          "incorrect frontier dispatch")
    front = a["frontiers"]
    check(front["min_edge_cells"] == FRONTIER["minimum_edge_cells"],"wrong component threshold")
    by_xy = {tuple(item["xy"]):item for item in front["nominated"]}
    ranked = []
    for i,(end,word,margin,ticks,gain) in enumerate(menu["first"]):
        _,n,u = expand(menu["root"],word)
        check(u == end and n+a["ingress_ticks"] == ticks and any(k in word for k in "FR"),
              "unmatched first-leg time or geometry")
        if ticks > 150 or gain == 0:
            continue
        if menu["bootstrap"]:
            key = (-gain*1.e9/(ticks*TICK),)
        else:
            z = by_xy[tuple(end[:2])]
            check(z["visible_unknown"] > 0 and z["small"] == (z["edge_count"]<19)
                  and sum(abs(i-j) for i,j in zip(z["edge"],z["ray_hit"])) == 1, "unmatched edge")
            key = (not a["unvisited"][i],z["small"])
        ranked.append(((*key,ticks,-margin,end),i))
    order = [i for _,i in sorted(ranked)]
    check(order and order == a["ordered_indices"] and order[0] == c["index"],"wrong winner")
    end,word,_,ticks,_ = menu["first"][order[0]]
    check(end == c["end"] and x["word"] == x["ingress"]+word and c["ns"] == ticks*TICK
          and c["total_ns"] == c["ns"] and (x["bootstrap"] or c["frontier"] == by_xy[tuple(end[:2])]),
          "different action issued")
    return dict(version=x["version"],end=end,word=x["word"],bootstrap=x["bootstrap"],
                evidence_sha256=a["evidence_sha256"],menu_sha256=a["menu_sha256"],
                frontier=c.get("frontier"),planner_ms=x["planner_ms"])


def audit(study,trial):
    meta = json.loads((study/"study.json").read_text())
    check(meta["protocol"] == FRONTIER and sha(study/"src.tar.gz") == meta["archive_sha256"]
          and archive(study) == meta["sources_manifest_sha256"],"wrong experiment")
    runs,results,unavailable = {},{},{}
    for policy in POLICIES:
        try:
            r = read_arm(trial,policy,sha(study/"study.json"))
            check(r["build"]["sources_manifest_sha256"] == meta["sources_manifest_sha256"],
                  "source mismatch")
            report = summarize(r,N-1)
            fresh = [x for x in r["nav"] if x.get("decision_version") == x["version"]]
            decisions = [x for x in fresh if x.get("decision_status") == "selected"]
            judge = validate_frontier if policy == POLICIES[0] else lambda x: selection(x,policy)
            results[policy] = dict(report,selections=[judge(x) for x in decisions],
                                   missing_observer=r["observer_missing"],sweep_ok=r["sweep_ok"],
                                   elapsed_wall_s=r["elapsed_wall_s"],input_sha256=r["hashes"],
                                   missed_decisions=[x["version"] for x in fresh if not x.get("exploration_choice")])
            runs[policy] = r
        except (ValueError,KeyError,OSError,TypeError,IndexError) as exc:
            unavailable[policy] = str(exc)
    result = dict(complete=False,unavailable=unavailable,runs=results,study_sha256=sha(study/"study.json"))
    if unavailable:
        return result
    left,right = (runs[p] for p in POLICIES)
    check(left["mesh"] == right["mesh"] and left["build"]["install_sha256"] ==
          right["build"]["install_sha256"],"different mesh or installation")
    def first(stream,keys):
        return next((v for v,(x,y) in enumerate(zip(left[stream],right[stream]),1)
                     if any(x.get(k) != y.get(k) for k in keys)),None)
    fork = first("nav",("word","target"))
    observation = first("track",("cloud_sha256","odom_xyyaw","state","signed_m","turn_rad"))
    history = first("nav",("grid_root","measured_pose","scored","measured_cells","veto","sites",
                           "decision_status","decision_version","last_feedback"))
    stop = fork or N-1
    a,b = (results[p] for p in POLICIES)
    def inputs(s):
        return {q["version"]:q["evidence_sha256"] for q in s["selections"] if q["version"]<=stop}
    paired = bool(inputs(a) and inputs(a)==inputs(b) and (not fork or fork in inputs(a))
                  and all(v is None or v>stop for v in (observation,history))
                  and all(v>stop for r in (a,b) for v in r["missed_decisions"]))
    delta = {k:round(b["whole"][k]-a["whole"][k],6) for k in
             ("measured_auc_m2s","final_m2","reverse_m","retraced_m","rotation_rad","path_m")}
    return dict(result,complete=True,all_sweeps_passed=a["sweep_ok"] and b["sweep_ok"],
                first_dispatch_fork=fork,first_observation_difference=observation,
                first_history_difference=history,matched_input_through_fork=paired,
                pair_minus_frontier=delta,scope="Different nominations, no isolated verification effect")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="mode",required=True)
    for mode in ("freeze","verify","check-install","run","compare"):
        p = sub.add_parser(mode)
        p.add_argument("study",type=Path)
        if mode in ("run","compare"):
            p.add_argument("trial",type=Path)
        if mode=="run":
            p.add_argument("policy",choices=POLICIES)
    args = cli.parse_args()
    folder = args.study.resolve()
    if args.mode == "run":
        raise SystemExit(run_once(folder,args.trial.resolve(),args.policy,protocol=FRONTIER))
    if args.mode == "compare":
        result = audit(folder,args.trial.resolve())
        print(json.dumps(result,indent=2,allow_nan=False))
        raise SystemExit(0 if result["complete"] and result["all_sweeps_passed"] else 1)
    print(json.dumps(freeze(folder,protocol=FRONTIER) if args.mode=="freeze"
                     else verify(folder,args.mode=="check-install",protocol=FRONTIER),indent=2))
