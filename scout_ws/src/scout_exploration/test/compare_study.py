"""Audit three indoor trials from controller receipts. No simulator or ROS imports."""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
from math import hypot, isclose, remainder, tau
from pathlib import Path
from statistics import median

from compare_closed_loop import CELL_AREA, N, TICK, archive, check, expand, near, sha
from path_ticks_study import LAUNCH, NAMES, PROTOCOL
from study_motion import summarize


def digest(data):
    return sha256(json.dumps(data,sort_keys=True,allow_nan=False,separators=(",",":")).encode()).hexdigest()


def validate_order(policy, menu, ordered, ingress_ticks):
    """Independently price every logged word and recover the declared tie breaks."""
    rows = menu["first"]
    requests = menu["proposed"]
    check(len(menu["ports"]) <= 8 and len(rows) <= len(menu["ports"]) and
          len(requests) == min(6,menu["proposal_count"]) and menu["budget_ns"] == 150*TICK,
          "changed candidate or time limits")
    check(not menu["bootstrap"] or not requests, "lookahead claimed at bootstrap")
    for i,v in requests:
        u = rows[i][0]
        check(v in menu["ports"] and hypot(u[0]-v[0],u[1]-v[1])*.04 > .32,
              "duplicate or non-shortlisted second station")
    first = []
    for i,(end,word,margin,ticks,count) in enumerate(rows):
        _,n,u = expand(menu["root"],word)
        check(u == end and n+ingress_ticks == ticks and any(c in word for c in "FR"),
              "unmatched first motion")
        if ticks <= 150 and count > 0:
            first.append([i,None,ticks,count,None])
    def key(row):
        i,v,ticks,count,word = row
        end,_,margin,cost,gain = rows[i]
        check(0 < ticks <= 150 and count > 0, "ineligible ranked option")
        if v:
            check(policy != NAMES[0] and [i,v] in requests and count >= gain,
                  "not an offered continuation")
            _,n,w = expand(end,word)
            check(w[:3] == v[:3] and cost+n == ticks, "bad successor price or pose")
        return (-count*1.e9/(TICK*ticks),cost,-margin,end,bool(v),requests.index([i,v]) if v else i)
    check(ordered and sorted(ordered,key=key) == ordered, "invalid order")
    singles = [r for r in ordered if not r[1]]
    check(singles == sorted(first,key=key), "single arm missing options or order changed")
    check(len({(i,tuple(v or [])) for i,v,*_ in ordered}) == len(ordered), "duplicate route")
    return singles


def selection(x,policy):
    c = x["exploration_choice"]
    a = c["route_audit"]
    menu = a["menu"]
    check(c["policy"] == policy and x["decision_status"] == "selected" and x["ok"]
          and x["status"] == "verified" and a["scope"] == "with_ingress"
          and a["proposal_scope"] == "common_fixed" and menu["root"] == x["grid_root"]
          and menu["bootstrap"] == x["bootstrap"] and digest(menu) == a["menu_sha256"]
          and x["exploration_candidates"] == len(menu["first"]), "wrong dispatch conditions")
    singles = validate_order(policy,menu,a["ordered"],a["ingress_ticks"])
    i,v,ticks,count,w = a["ordered"][0]
    end,word,_,n,gain = menu["first"][i]
    check(c["end"] == end and c["next_goal"] == v and c["gain"] == gain and c["index"] == i
          and c["total_ns"] == ticks*TICK and c["ns"] == n*TICK and c["predicted_union"] == count
          and x["word"] == x["ingress"]+word and c["score"] == count*1.e9/(ticks*TICK)
          and all(c[k] == value for k,value in a["ranking"][policy].items()), "winner != issued first leg")
    single = a["ranking"][NAMES[0]]
    check((single is None and not singles) or
          (single and singles and singles[0][:4] == [single["index"],None,single["control_ticks"],
                                                     single["predicted_union"]]), "incorrect single winner")
    proposed = len(menu["proposed"])
    check(x["continuation_trials"] == (proposed if policy == NAMES[2] else 0)
          and a["attempted_pairs"] == (0 if policy == NAMES[0] else proposed)
          and 0 <= a["verified_in_budget"] <= x["verified_continuations"] <= x["continuation_trials"],
          "search exposure mismatch")
    kind = ("verified" if policy == NAMES[2] else "approximate_word") if v else "none"
    check(c["continuation"] == kind and c.get("next_word") == (w if kind=="verified" else None),
          "incorrect continuation type")
    return dict(version=x["version"],end=end,first_word=x["word"],next_goal=v,continuation=kind,
                evidence_sha256=a["evidence_sha256"],menu_sha256=a["menu_sha256"],
                single_order_sha256=digest(singles),candidates=len(menu["first"]),proposals=proposed,
                trials=x["continuation_trials"],verified=x["verified_continuations"],
                verified_in_budget=a["verified_in_budget"],failures=a["failures"],
                diff_rate=(end != single["end"]) if single else None,
                ranking=a["ranking"],ordered=a["ordered"],planner_ms=x["planner_ms"])


def read_arm(trial,policy,study_hash):
    folder = trial/policy
    def load(name):
        return json.loads((folder/name).read_text())
    result,cmd,build,sweep = map(load,("result.json","cmd.json","build.json","sweep.json"))
    check(cmd[:-1] == LAUNCH+["policy:="+policy] and cmd[-1].startswith("record:=")
          and build["policy"] == policy and build["study_sha256"] == study_hash
          and build["frame_budget"] == N and build["sim_tick_ns"] == TICK, "changed recipe")
    trace = folder/"feedback/trajectory.jsonl"
    with trace.open() as f:
        track = list(map(json.loads,f))
    check(result["reason"] == "entity_budget" and len(track) == N and result["rc"] == 0
          and result["entity_frames_at_stop"] == N, "incomplete run")
    check(sweep["trajectory_sha256"] == sha(trace) and sweep["poses"] == N,
          "sweep has different inputs")
    nav, observed = [], {}
    with (folder/"audit.jsonl").open() as f:
        for row in map(json.loads,f):
            check(row["topic"] != "goal_pose","goal injected")
            if row["topic"] == "navigation_status":
                r = row["result"]
                check(r["version"] not in observed, "duplicate observer status")
                observed[r["version"]] = r
    check(near(track[0]["odom_xyyaw"],(0.,0.,0.)) and track[0].get("source_status") is None,
          "noncanonical start")
    for i,(q,p) in enumerate(zip(track,track[1:]),1):
        x = p["source_status"]
        check(x and x["version"] == i == p["source_version"] and
              x["stamp_ns"] == x["map_ns"] == x["plan_ns"] == q["stamp_ns"] ==
              p["nav_ack_ns"] == TICK*i and p["stamp_ns"] == (i+1)*TICK, "missing source status")
        check(x["search_profile"] == "baseline" and near(x["measured_pose"],q["odom_xyyaw"])
              and near(q["odom_xyyaw"],(q["x"],q["y"],q["yaw"]))
              and near(p["odom_xyyaw"],(p["x"],p["y"],p["yaw"])), "pose or profile mismatch")
        moving = bool(p["signed_m"] or p["turn_rad"])
        check(not moving or (x["ok"] and p["source_plan_ns"] == i*TICK), "unapproved movement")
        check(abs(p["signed_m"]) <= .0600001 and abs(p["turn_rad"]) <= .1200001
              and not (p["signed_m"] and p["turn_rad"])
              and isclose(hypot(p["x"]-q["x"],p["y"]-q["y"]),abs(p["signed_m"]),abs_tol=1.e-7)
              and abs(remainder(p["yaw"]-q["yaw"]-p["turn_rad"],tau)) < 1.e-7,
              "motion differs from controller")
        check(isclose(x["measured_cells"]*CELL_AREA,x["measured_m2"],abs_tol=1.e-7)
              and (not nav or x["measured_cells"] >= nav[-1]["measured_cells"]), "coverage mismatch")
        check(i not in observed or x == observed[i], "observer disagrees with controller")
        nav.append(x)
    missing = [i for i in range(1,N) if i not in observed]
    return dict(policy=policy,track=track,nav=nav,build=build,mesh=sweep["mesh_sha256"],
                sweep_ok=sweep["ok"],observer_missing=missing,elapsed_wall_s=result["elapsed_wall_s"],
                hashes={n:sha(folder/n) for n in ("feedback/trajectory.jsonl","cmd.json","build.json",
                                                  "sweep.json","audit.jsonl","result.json")})


def assess(run):
    policy = run["policy"]
    summary = summarize(run,len(run["nav"]))
    fresh = [x for x in run["nav"] if x.get("decision_version") == x["version"]]
    choices = [selection(x,policy) for x in fresh if x.get("decision_status") == "selected"]
    summary.update({k:run[k] for k in ("sweep_ok","observer_missing","elapsed_wall_s","hashes")})
    summary.update(selections=choices,decision_ms_median=median(x["planner_ms"] for x in fresh) if fresh else None,
                   decision_ms_max=max((x["planner_ms"] for x in fresh),default=None),
                   missed_decisions=[x["version"] for x in fresh if not x.get("exploration_choice")],
                   continuation_trials=sum(x.get("continuation_trials",0) for x in fresh),
                   verified=sum(x.get("verified_continuations",0) for x in fresh),
                   query_failures=dict(Counter(f["status"] for x in choices for f in x["failures"]
                                                if f["start"] != run["nav"][x["version"]-1]["grid_root"])))
    return summary


def compare_pair(a,b,x,y):
    def difference(stream,field):
        return next((i for i,(p,q) in enumerate(zip(a[stream],b[stream]),1)
                     if p.get(field) != q.get(field)),None)
    diff = {key:difference("track",key) for key in ("cloud_sha256","odom_xyyaw","signed_m","turn_rad","state")}
    inputs = ("grid_root","measured_pose","scored","measured_cells","observed_cells","sites","veto",
              "last_feedback","decision_version","decision_status","exploration_candidates")
    diff.update({k:difference("nav",k) for k in inputs+("target","word")})
    paired = []
    left,right = ({r["version"]:r for r in s["selections"]} for s in (x,y))
    fork = min((v for v in (diff["target"],diff["word"]) if v),default=None)
    for v in sorted(set(left)|set(right)):
        if fork and v > fork:
            break
        p,q = left.get(v),right.get(v)
        same = bool(p and q and all(p[k] == q[k] for k in
                                   ("menu_sha256","evidence_sha256","single_order_sha256"))
                    and p["ranking"][NAMES[0]] == q["ranking"][NAMES[0]])
        paired.append(dict(version=v,matched=same,
                           same_dispatch=(p["end"],p["first_word"]) == (q["end"],q["first_word"])
                           if p and q else None))
    stop = fork or N-1
    known = all(v is None or v>stop for k,v in diff.items() if k not in ("word","target"))
    failed = [v for s in (x,y) for v in s["missed_decisions"] if v <= stop]
    comparable = bool(known and paired and all(p["matched"] for p in paired) and not failed
                      and (not fork or (paired[-1]["version"] == fork and not paired[-1]["same_dispatch"])))
    deltas = {k:round(x["whole"][k]-y["whole"][k],6) for k in
              ("final_m2","measured_auc_m2s","reverse_m","retraced_m","path_m","rotation_rad")}
    return dict(first_difference=diff, first_dispatch_fork=fork, shared_prefix_choices=paired,
                verified_common_input_through_fork=comparable,
                result=("unmatched_prefix" if not comparable else
                        "matched_fork" if fork else "no_dispatch_change"),delta=deltas)


def compare(study,trial):
    meta = json.loads((study/"study.json").read_text())
    check(meta["protocol"] == PROTOCOL and archive(study) == meta["sources_manifest_sha256"]
          and sha(study/"src.tar.gz") == meta["archive_sha256"], "source snapshot mismatch")
    runs,results,errors = {},{},{}
    for p in NAMES:
        try:
            run = read_arm(trial,p,sha(study/"study.json"))
            check(run["build"]["sources_manifest_sha256"] == meta["sources_manifest_sha256"],
                  "unmatched source manifest")
            results[p] = assess(run)
            runs[p] = run
        except (OSError,KeyError,ValueError,IndexError,TypeError) as exc:
            errors[p] = str(exc)
    out = dict(study_sha256=sha(study/"study.json"),measured_stop=N-1,entity_stop=N,
               runs=results,unavailable=errors,complete=False,comparisons={})
    if errors:
        return out
    check(len({r["build"]["install_sha256"] for r in runs.values()}) == 1
          and len({r["mesh"] for r in runs.values()}) == 1,"mixed installation or world")
    out["complete"] = True
    out["all_sweeps_passed"] = all(r["sweep_ok"] for r in runs.values())
    for a,b in combinations(reversed(NAMES),2):
        out["comparisons"][a+" minus "+b] = compare_pair(runs[a],runs[b],results[a],results[b])
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    parser.add_argument("trial",type=Path)
    args = parser.parse_args()
    result = compare(args.study,args.trial)
    print(json.dumps(result,indent=2,allow_nan=False))
    raise SystemExit(0 if result["complete"] and result["all_sweeps_passed"] else 1)
