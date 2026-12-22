"""Read-only Indoor frontier audit. No ROS, simulator, model or launch calls.

From scout_ws, run with --preflight before acquisition. When both arms have
closed, run without flags to follow evidence/sim/frontier01/location.json.
A raw trial folder and --arm may be supplied to inspect one completed arm.
"""
from argparse import ArgumentParser
from collections import Counter
import json
from math import cos, dist, isfinite, sin
from pathlib import Path

from compare_closed_loop import N, TICK, archive, check, near, retrace, sha
from compare_study import read_arm, selection
from frontier_study import FRONTIER, POLICIES, validate_frontier
from receipt_audit import A, MESH, controls, decision, exit_tick
from study_motion import summarize

ROOT = Path(__file__).resolve().parents[3]
STUDY = ROOT/"evidence/exploration/frontier_study"
PRE = ROOT/"evidence/sim/frontier_77"
STUDY_SHA = "6dac995c9d8af844dd4c3b80131effdd482cfd69e341c3ba56e222323ee937ec"
INSTALL_SHA = "77f6b1160a9cec8d8f21f7dfbcb50edf5a763f1e57e298865dd8320a61b3bf0e"
FIELDS = ("measured_cells","observed_cells","direct","scored","veto","untraversed_cells","prior_cells")
SUPPORT = ("support","measured","prior","unsupported","hard","expired_prior")


def load(path):
    return json.loads(path.read_bytes())


def identity():
    recipe = load(STUDY/"study.json")
    build = load(STUDY/"checked.json")
    registration = load(PRE/"preflight.json")
    check(sha(STUDY/"study.json")==build["study_sha256"]==STUDY_SHA and
          build["install_sha256"]==INSTALL_SHA and build==registration["identity"] and
          registration["protocol"]==recipe["protocol"]==FRONTIER and
          recipe["sources_manifest_sha256"]==archive(STUDY)==build["sources_manifest_sha256"] and
          recipe["archive_sha256"]==sha(STUDY/"src.tar.gz") and
          build["frame_budget"]==N==390 and build["sim_tick_ns"]==TICK==100_000_000,
          "unmatched frontier study")
    manifest = {name:d for d,name in (line.split(None,1) for line in
                                      (STUDY/"sources.sha256").read_text().splitlines())}
    for name in ("compare_closed_loop","compare_study","frontier_study","path_ticks_study","study_motion"):
        path = f"src/scout_exploration/test/{name}.py"
        check(sha(ROOT/path)==manifest[path],"changed frozen reader: "+name)
    return build


def preflight(build):
    """Only price the four historical sample words. No execution or frontier result."""
    samples = load(PRE/"samples.json")
    check(samples["identity"]==build and [e["frame"] for e in samples["events"]]==[1,10],"wrong samples")
    priced = []
    for event in samples["events"]:
        check(set(event["arms"])==set(POLICIES),"incomplete sample")
        for policy,r in event["arms"].items():
            x,y,angle,gear = r["pose"]
            root = [round(25*x),round(25*y),A.index(angle),gear]
            check(near((root[0]/25,root[1]/25,angle),r["pose"]),"sample requires a continuous ingress")
            end,steps = controls(root,r["word"])
            check(end==r["end"] and len(steps)==r["nominal_ticks"] and steps[-1]==(0.,0.),
                  "sample price or endpoint mismatch")
            priced.append(dict(sample_frame=event["frame"],policy=policy,word=r["word"],ticks=len(steps),end=end))
    return dict(mode="preflight_only",study=build,samples_sha256=sha(PRE/"samples.json"),
                historical_word_checks=priced,scope="No trial, receipt, arrival or outcome inferred.")


def approve(x,policy):
    """Verify the fresh menu once. Retained menus never count as new decisions."""
    c = x["exploration_choice"]
    if policy==POLICIES[0]:
        info = validate_frontier(x)
        a = c["traditional_audit"]
    else:
        info = selection(x,policy)
        a = c["route_audit"]
    m = a["menu"]
    root,enter = m["root"],m["ingress"]
    check(enter and near(enter[0],x["measured_pose"]) and
          near(enter[-1],(root[0]/25,root[1]/25,A[root[2]])) and
          len(enter)==len(x["ingress"])+1 and len(controls(root,"",enter)[1])-1==a["ingress_ticks"]
          and 0<=c["index"]<len(m["first"])==x["exploration_candidates"],"unbound ingress or menu")
    end,word,_,ticks,_ = m["first"][c["index"]]
    actual,steps = controls(root,word,enter)
    check(actual==end==c["end"] and len(steps)==ticks<=150 and ticks*TICK==c["ns"] and
          x["word"]==x["ingress"]+word and near(x["target"],(end[0]/25,end[1]/25,A[end[2]]))
          and x["decision_status"]=="selected" and x["decision_id"] is not None and not x["revalidated"],
          "first-leg price or pose mismatch")
    check(len(bytes.fromhex(info["evidence_sha256"]))==32,"malformed evidence digest")
    if policy==POLICIES[1]:
        _,other = decision(x,policy)
        check(steps==other,"different pair control expansion")
    return dict(source=x["version"],decision_id=x["decision_id"],target=x["target"],word=x["word"],
                ingress=x["ingress"],ingress_ticks=a["ingress_ticks"],
                end=end,forecast_ticks=ticks,evidence=info["evidence_sha256"],menu=info["menu_sha256"],
                next_goal=c["next_goal"],bootstrap=x["bootstrap"],checked=0,arrival=None),steps


def support(x,prefix):
    if x.get(prefix+"support_cells") is None:
        return None
    counts = [x[prefix+k+"_cells"] for k in SUPPORT]
    n,d,p,u,h,e = counts
    check(all(type(k) is int and k>=0 for k in counts) and n==d+p+u and h<=u and e<=p and
          abs(x[prefix+"prior_only_m2"]-p/625)<1e-7,"inconsistent support counts")
    return counts


def validate_map(x):
    check(all(type(x[k]) is int and x[k]>=0 for k in FIELDS) and
          x["untraversed_cells"]<=x["direct"]<=x["measured_cells"]<=x["observed_cells"] and
          x["scored"]<=x["measured_cells"] and
          all(abs(x[k+"_m2"]-x[k+"_cells"]/625)<1e-7 for k in ("observed","measured","untraversed")),
          "invalid map counts")
    swept = support(x,"swept_")
    check(swept is not None and not (swept[3] or swept[4]) and
          x["scored_gates"]+x["prior_gates"]==x["directional_gates"] and
          min(x["scored_gates"],x["prior_gates"])>=0 and
          ((x["directional_gates"]==0 and x["gate_margin"] is None) or
           (x["directional_gates"]>0 and 0<=x["gate_margin"]<=1)), "unbound route support")
    return swept


def interval(run,rows,lo,hi):
    """Half-open source [lo,hi). Map v389 is the last signed map, even for entity 390."""
    window = rows[lo-1:hi-1]
    check(window and len(window)==hi-lo,"empty or nonconsecutive interval")
    cells = [x["measured_cells"] for x in run["nav"][lo-1:min(hi,N-1)]]
    total = sum(a+b for a,b in zip(cells,cells[1:]))
    return dict(sources=[lo,hi-1],entities=[lo+1,hi],maps=[lo,min(hi,N-1)],
                map_intervals=len(cells)-1,twice_cell_sum=total,measured_auc_m2s=total/12500,
                gained_cells=cells[-1]-cells[0],final_m2=cells[-1]/625,
                path_m=sum(abs(r["ds"]) for r in window),
                reverse_m=sum(max(-r["ds"],0.) for r in window),
                retraced_m=sum(r["retraced_m"] for r in window),
                rotation_rad=sum(abs(r["da"]) for r in window),
                net_turn_rad=sum(r["da"] for r in window),
                pivot_ticks=sum(bool(r["da"]) for r in window),
                reverse_ticks=sum(r["ds"]<0 for r in window),
                rejected=sum(not r["ok"] for r in window))


def arm(trial,policy,build):
    run = read_arm(trial,policy,STUDY_SHA)
    check(run["build"]==dict(build,policy=policy) and run["mesh"]==MESH and run["sweep_ok"],
          "wrong installation, scene or sweep")
    folder = trial/policy
    check(Path(load(folder/"cmd.json")[-1][8:]).parts[-2:]==(policy,"audit.jsonl"),"wrong observer target")
    track,nav = run["track"],run["nav"]
    check(len(track)==N and len(nav)==N-1 and not (track[0]["signed_m"] or track[0]["turn_rad"]),
          "wrong horizon or first pose")
    reference = summarize(run,N-1)
    trace = retrace(track)
    fresh,ledger,feedback = {},[],{}
    active = expected = choice = None
    previous_word = ""
    warnings = []
    for v,(q,p,x) in enumerate(zip(track,track[1:],nav),1):
        ds,da = p["signed_m"],p["turn_rad"]
        px,py,h = q["odom_xyyaw"]
        check(all(isfinite(n) for n in (ds,da,px,py,h)) and
              near([px+ds*cos(h),py+ds*sin(h),h+da],p["odom_xyyaw"]) and
              p["source_status"]==x and x["map_ns"]==v*TICK and p["points"]>0
              and len(bytes.fromhex(p["cloud_sha256"]))==32,f"displacement or timing v{v}")
        swept = validate_map(x)
        incoming = support(x,"executed_")
        if incoming is None or not incoming[0] or any(incoming[3:]):
            warnings.append(dict(map_version=v,source=v-1 if v>1 else None,counts=incoming))
        if v>1:
            ledger[-1]["arrival_map_sweep"] = incoming
        fb = x.get("last_feedback")
        if fb:
            key = fb["decision_id"]
            check(key in fresh and feedback.setdefault(key,fb)==fb and fb["version"]<=v
                  and fb["goal_xy"]==fresh[key]["end"][:2],"unmatched terminal feedback")
        if x["ok"]:
            check(p["source_plan_ns"]==v*TICK and x["path_poses"]==len(x["word"])+1 and swept[0]>0,
                  f"unbound approved route v{v}")
            if x.get("decision_version")==v:
                active,expected = approve(x,policy)
                check(active["decision_id"] not in fresh,"reused decision id")
                fresh[active["decision_id"]] = active
                choice = x["exploration_choice"]
            else:
                check(active and x["revalidated"] and x["status"]=="revalidated"
                      and x["exploration_choice"]==choice and x["target"]==active["target"]
                      and x["word"] in (previous_word,previous_word[1:]),f"changed carried route v{v}")
            check(active and x["decision_id"]==active["decision_id"] and x["decision_version"]==active["source"]
                  and active["checked"]==v-active["source"],f"wrong decision owner v{v}")
            j = active["checked"]
            check(j<len(expected) and dist(expected[j],(ds,da))<1e-7,f"controller differs v{v}")
            if not active["ingress"] and x["word"]:
                head = x["word"][0]
                check((head=="F" and ds>0) or (head=="R" and ds<0) or
                      (head=="+" and da>0) or (head=="-" and da<0), f"wrong first action v{v}")
            active["checked"] += 1
            check((p["state"]=="reached")==(j+1==len(expected)),f"wrong arrival tick v{v}")
            if p["state"]=="reached":
                check(near(p["odom_xyyaw"],active["target"]) and not (ds or da), "off-target arrival")
                active["arrival"] = v+1
                active = None
        else:
            check(not (ds or da or x["word"] or x["path_poses"]) and p["state"]=="stopped",
                  f"unapproved movement v{v}")
            active = None
        previous_word = x["word"]
        ledger.append(dict(source=v,entity=v+1,ok=x["ok"],status=x["status"],decision_id=x.get("decision_id"),
                           remaining_word=x["word"],causes=x.get("decision_causes") if not x["ok"] else None,
                           decision_version=x.get("decision_version"),state=p["state"],ds=ds,da=da,
                           retraced_m=trace[v],map_counts=[x[k] for k in FIELDS],map_stamp_ns=x["map_ns"],
                           map_gain_to_next=(nav[v]["measured_cells"]-x["measured_cells"] if v<len(nav) else None),
                           swept=swept,arrival_map_sweep=None,gate_counts=[x[k+"_gates"] for k in
                           ("directional","scored","prior")],gate_margin=x["gate_margin"]))
    whole = interval(run,ledger,1,N)
    check(all(abs(value-reference["whole"][k])<1e-6 for k,value in whole.items() if k in
              ("measured_auc_m2s","final_m2","path_m","reverse_m","retraced_m","rotation_rad")),
          "independent totals disagree")
    for d in reference["decisions"]:
        rec = fresh[d["decision_id"]]
        check(d["arrival_tick"]==rec["arrival"] and d["observed_ticks"]==rec["checked"],
              "receipt accounting mismatch")
        rec.update(outcome=d["outcome"],realized=d["realized"],feedback=feedback.get(d["decision_id"]),
                   interval=interval(run,ledger,rec["source"],rec["source"]+rec["checked"]))
    check(len(fresh)==reference["selected"],"missing decision")
    report = dict(whole=whole,decisions=list(fresh.values()),source_intervals=len(ledger),
                  missed_decisions=[x["version"] for x in nav if x.get("decision_version")==x["version"]
                                    and not x.get("exploration_choice")],
                  controller_ticks=sum(r["checked"] for r in fresh.values()),observer_missing=run["observer_missing"],
                  receipt_states=dict(Counter(r["state"] for r in ledger)),executed_map_warnings=warnings,
                  exit_prior_entity=[exit_tick(track,a,b) for a,b in ((0,0),(.465,.35),(.485,.37))],
                  input_hashes=run["hashes"],mesh=run["mesh"],sweep_ok=run["sweep_ok"],ledger=ledger)
    return run,report


def paired(a,b):
    (left,l),(right,r) = a,b
    def first(stream,keys):
        return next((i for i,(p,q) in enumerate(zip(left[stream],right[stream]),1)
                     if any(p.get(k)!=q.get(k) for k in keys)),None)
    fork = first("nav",("word","target"))
    stop = fork or N-1
    def stamps(report,field):
        return {d["source"]:d[field] for d in report["decisions"] if d["source"]<=stop}
    evidence = stamps(l,"evidence")
    obs = first("track",("cloud_sha256","odom_xyyaw","signed_m","turn_rad","state"))
    history = first("nav",(*FIELDS,"grid_root","measured_pose","last_feedback","decision_version","decision_status"))
    paired_input = bool(evidence and evidence==stamps(r,"evidence") and (not fork or fork in evidence)
                        and (not obs or obs>stop) and (not history or history>stop)
                        and all(v>stop for report in (l,r) for v in report["missed_decisions"]))
    bounds = sorted({1,N,*(d["source"] for report in (l,r) for d in report["decisions"])})
    sections = []
    for lo,hi in zip(bounds,bounds[1:]):
        x,y = interval(left,l["ledger"],lo,hi),interval(right,r["ledger"],lo,hi)
        sections.append(dict(frontier=x,pair=y,pair_minus_frontier={k:round(y[k]-x[k],9) for k in
                             ("measured_auc_m2s","gained_cells","reverse_m","retraced_m","rotation_rad","path_m")}))
    for k,report in (("frontier",l),("pair",r)):
        check(sum(section[k]["twice_cell_sum"] for section in sections)==report["whole"]["twice_cell_sum"]
              and sum(section[k]["map_intervals"] for section in sections)==388,"interval integration mismatch")
    entity = first("track",("signed_m","turn_rad"))
    return dict(first_dispatch_fork=fork,first_observation_difference=obs,first_history_difference=history,
                first_control_entity=entity,first_control_source=entity-1 if entity else None,
                first_coverage_difference=first("nav",("measured_cells",)),checked_through=stop,
                same_selection_evidence_through_fork=paired_input,
                same_menus_through_fork=stamps(l,"menu")==stamps(r,"menu"),
                pair_minus_frontier={k:round(r["whole"][k]-l["whole"][k],9) for k in
                    ("measured_auc_m2s","final_m2","reverse_m","retraced_m","rotation_rad","path_m")},
                aligned_intervals=sections)


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("--trial",type=Path,help="Raw frontier study folder containing both policy directories")
    cli.add_argument("--arm",choices=POLICIES,help="Only validate one complete arm")
    cli.add_argument("--preflight",action="store_true",help="Only validate study identity and historical sample words")
    args = cli.parse_args()
    build = identity()
    if args.preflight:
        print(json.dumps(preflight(build),indent=2,allow_nan=False))
        return
    trial = args.trial
    if trial is None:
        link = ROOT/"evidence/sim/frontier01/location.json"
        trial = Path(load(link)["trial"] if link.is_file() else load(PRE/"preflight.json")["planned_trial"])
    requested = (args.arm,) if args.arm else POLICIES
    missing = {k:[f for f in ("build.json","result.json","sweep.json","cmd.json","audit.jsonl",
                        "feedback/trajectory.jsonl") if not (trial/k/f).is_file()] for k in requested}
    missing = {k:v for k,v in missing.items() if v}
    if missing:
        print(json.dumps(dict(complete=False,trial=str(trial),missing=missing),indent=2))
        raise SystemExit(2)
    audits = {p:arm(trial,p,build) for p in requested}
    report = dict(trial=str(trial),study=build,requested_complete=True,both_complete=len(audits)==2,
                  map_columns=FIELDS,support_columns=SUPPORT,gate_columns=["total","scored","prior"],
                  runs={p:a[1] for p,a in audits.items()},
                limits="Map and support counts come from accepted status records. Raw HT is unavailable. Arrival sweep uses map v+1. Entity 390 has no acknowledged map. Reversal and collinear retracing can overlap. Distinct nominations confound a successor-only comparison.")
    if len(audits)==2:
        report["comparison"] = paired(*audits.values())
    print(json.dumps(report,allow_nan=False,separators=(",",":")))


if __name__=="__main__":
    main()
