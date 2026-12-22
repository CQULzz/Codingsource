"""Independent Tunnel study audit. Read-only, no ROS imports or trial launcher."""
from argparse import ArgumentParser
from datetime import datetime
from hashlib import sha256
from itertools import combinations
import json
from math import cos, dist, sin
from pathlib import Path
import re
from zipfile import BadZipFile

from compare_closed_loop import check, near, sha, TICK
from frontier_study import validate_frontier
from receipt_audit import controls, decision, digest, paired_proposals
from tunnel_metrics import metrics
from tunnel_observations import audit_observations, unique
from tunnel_study import MESH, OBSERVATIONS, ORDER, PRIMARY, SYSTEM, command, identity


def read(p):
    return json.loads(p.read_bytes(),object_pairs_hook=unique)


def lines(path):
    with path.open("rb") as f:
        for b in f:
            check(b.endswith(b"\n"),"truncated final line in "+path.name)
            yield json.loads(b,object_pairs_hook=unique)


def prefix(path,issues):
    rows=[]
    try:
        for row in lines(path):
            rows.append(row)
    except (ValueError,OSError) as exc:
        issues.append(path.name+" after "+str(len(rows))+" rows: "+str(exc))
    return rows


def observer(path,nav):
    """A second subscriber can miss publications, but cannot replace any receipt."""
    seen=set()
    for r in lines(path):
        check(r["topic"] not in ("goal_pose","/goal_pose"),"external goal")
        if r["topic"]!="navigation_status":
            continue
        x=r["result"]
        v=x["version"]
        check(v not in seen and 1<=v<=len(nav) and x==nav[v-1],"duplicate or conflicting observer")
        seen.add(v)
    return dict(matched=len(seen),missing_versions=sorted(set(range(1,len(nav)+1))-seen))


def terminal(feedback,track,count):
    """Only the locked controller can bind the otherwise unacknowledged last map."""
    p=feedback/"terminal.json"
    row=read(p)
    raw=row["source_status_raw"]
    x=row["source_status"]
    check(len(track)==row["frames"]==row["published_steps"]==row["source_version"]==count and
          row["intervals"]==count-1 and row["locked"] is True and row["motion_issued"] is False and
          row["nav_ack_ns"]==row["stamp_ns"]==row["source_plan_ns"]==track[-1]["stamp_ns"]==
          x["stamp_ns"]==x["plan_ns"]==x["map_ns"]==count*TICK and x["version"]==count
          and near(row["entity_xyyaw"],track[-1]["odom_xyyaw"]) and
          near(row["odom_xyyaw"],x["measured_pose"]) and near(row["entity_xyyaw"],row["odom_xyyaw"])
          and row["path_poses"]==x["path_poses"] and bool(x["path_poses"])==x["ok"]
          and row["source_status_sha256"]==sha256(raw.encode()).hexdigest() and
          x==json.loads(raw,object_pairs_hook=unique) and
          row["trajectory_sha256"]==sha(feedback/"trajectory.jsonl") and
          row["published_feedback_sha256"]==sha(feedback/"published_feedback.jsonl") and
          re.fullmatch(r"/scout_sim/run_[0-9a-f]{16}",row["session"]),"bad terminal receipt")
    return row


def sealed(feedback,last):
    a=read(feedback/"seal.json")
    b=read(feedback/"closed.json")
    check(a["complete"] is True and a["session"]==b["session"]==last["session"] and
          a["terminal_sha256"]==sha(feedback/"terminal.json") and
          a["trajectory_sha256"]==last["trajectory_sha256"] and
          b["seal_sha256"]==sha(feedback/"seal.json") and b["locked"] is True and
          b["stamp_ns"]==last["stamp_ns"] and b["published_steps"]==last["frames"],
          "controller closure or archive acknowledgment mismatch")
    return dict(terminal_sha256=a["terminal_sha256"],seal_sha256=b["seal_sha256"],
                closed_sha256=sha(feedback/"closed.json"),trajectory_sha256=a["trajectory_sha256"])


def ledger(path,policy,nav,frames,feedback):
    """Check the actual consumer sequence and bind each candidate list to its receipt."""
    events=[]
    last="0"*64
    pending=None
    consumed=0
    accepted=0
    start=None
    state=None
    withdrawals=[]
    for k,r in enumerate(lines(path),1):
        if start is None:
            start=r["wall_ns"]
        check(type(r["wall_ns"]) is int and r["wall_ns"]>0,"journal clock")
        current=r.pop("sha256")
        check(k==r["seq"] and last==r["prev"] and digest(r)==current,"consumption chain")
        last=current
        if r["kind"]=="execution":
            check(pending is None and type(r["accepted"]) is bool and not r["exception"] and
                  consumed<len(feedback) and json.loads(r["raw"])==feedback[consumed],"wrong feedback sequence")
            msg=feedback[consumed]
            before=r["before"]
            valid=msg["path_stamp_ns"]==before["issued_ns"] and (
                msg.get("source_version",msg.get("version")) in (None,before["issued_version"]))
            check((state is None or before==state) and valid==r["accepted"] and
                  (r["after"]["last_exec"]==msg["state"] if valid else r["after"]==before),
                  "wrong execution feedback acceptance")
            state=r["after"]
            accepted+=valid
            consumed+=1
        elif r["kind"]=="join":
            check(pending is None and r["ns"]==(len(events)+1)*TICK,"wrong observation order")
            check(state is None or r["before"]==state,"history discontinuity before join")
            pending=r
            index=frames[str(r["ns"])]
            check(r["hashes"]=={n:index["/scout/"+n]["sha256"] for n in ("ht","odom")},"consumed different CDR")
        else:
            v=len(events)+1
            check(pending and v<=len(nav) and r["kind"]=="issued" and r["version"]==v and
                  r["ns"]==pending["ns"]==r["after"]["issued_ns"] and
                  r["after"]["mission_version"]==r["after"]["issued_version"]==v,"missing or stale publication")
            x=nav[v-1]
            s=r["study"]
            stable={key:value for key,value in x.items() if key not in ("planner_ms","map_ms")}
            check(s["policy"]==policy and s["version"]==v and s["stamp_ns"]==v*TICK and
                  s["decision_id"]==x.get("decision_id") and s["status"]==x["status"] and
                  s["ok"]==x["ok"] and s["fresh"]==r["fresh"]==(x.get("decision_version")==v)
                  and r["stable_sha256"]==digest(stable) and
                  r["choice_sha256"]==digest(x.get("exploration_choice")),"planner/controller disagreement")
            for h,t in (("history_before",pending["before"]),("history_after",r["after"])):
                for key in ("cooldown","retry","last_feedback"):
                    check(s[h][key]==t[key],"cooldown or terminal history disagreement")
            check(len(s["withdrawn"])==x["changes"].get("withdrawn",0),"missing withdrawn edge")
            for edge in s["withdrawn"]:
                proof=edge["check"]
                check(edge["old_version"]==v-1 and not proof["ok"] and proof["reason"]!="ok" and
                      (edge["word"]+"S")[proof["index"]]==proof["cmd"],"unbound withdrawal")
                withdrawals.append(dict(version=v,continued=x["revalidated"],**edge))
            if s["fresh"] or not x["ok"]:
                c=x.get("exploration_choice")
                if c:
                    a=c["traditional_audit" if policy==SYSTEM else "route_audit"]
                    check(s["evidence_sha256"]==a["evidence_sha256"] and s["menu_sha256"]==a["menu_sha256"]
                          and s["raw_trials"]==x["continuation_trials"],"wrong decision journal")
                else:
                    check(not x["ok"] and digest(s["denied_menu"])==s["menu_sha256"],"unrecorded refusal")
            state=r["after"]
            events.append(s)
            pending=None
    check(len(events)==len(nav) and pending is None and consumed==len(feedback),"incomplete consumption history")
    return events,dict(final_chain_sha256=last,feedback=consumed,versions=len(events),withdrawals=withdrawals,
                       events=k if start else 0,first_wall_ns=start,last_wall_ns=r["wall_ns"] if start else None,
                       accepted_feedback=accepted,stale_feedback=consumed-accepted)


def selection(x,policy):
    if policy!=SYSTEM:
        return decision(x,policy)
    a=validate_frontier(x)
    c=x["exploration_choice"]
    m=c["traditional_audit"]["menu"]
    end,word,_,ticks,_=m["first"][c["index"]]
    u,steps=controls(m["root"],word,m["ingress"])
    check(u==end and len(steps)==ticks,"different frontier controls")
    return dict(a,first_ticks=ticks,first_word=x["word"],decision_id=x["decision_id"],
                evidence=a["evidence_sha256"],menu=a["menu_sha256"]),steps


def verify_steps(track,nav,policy):
    """Authored first-leg controls are checked only while still active, never after withdrawal."""
    check(track and near(track[0]["odom_xyyaw"],[0.,0.,0.]) and not track[0].get("source_status") and
          not (track[0]["signed_m"] or track[0]["turn_rad"]),"wrong start")
    active=None
    expected=[]
    decisions=[]
    denied=[]
    warnings=[]
    for v,x in enumerate(nav,1):
        p=track[v-1]
        check(v==x["version"] and p["stamp_ns"]==x["stamp_ns"]==x["map_ns"]==x["plan_ns"]==v*TICK and
              near(p["odom_xyyaw"],x["measured_pose"]) and near(p["odom_xyyaw"],[p["x"],p["y"],p["yaw"]])
              and x["search_profile"]=="baseline" and x.get("update_profile","full")=="full" and
              x["status"]!="input_rejected" and re.fullmatch("[0-9a-f]{64}",p["cloud_sha256"]),"bad source")
        if x.get("executed_support_cells") is None or any(
                x["executed_"+k+"_cells"] for k in ("unsupported","hard","expired_prior")):
            warnings.append(v)
        if not x["ok"]:
            check(not (x["word"] or x["path_poses"]),"residual motion after denial")
        elif x["swept_unsupported_cells"] or x["swept_hard_cells"]:
            raise ValueError("uncertified dispatch")
        if v==len(track):
            # A last-frame selection can be inspected but has no entity interval.
            if x["ok"] and x.get("decision_version")==v:
                selection(x,policy)
            continue
        q=track[v]
        ds,da=q["signed_m"],q["turn_rad"]
        check(q["source_status"]==x and q["source_version"]==v and
              q["nav_ack_ns"]==q["source_plan_ns"]==v*TICK and q["stamp_ns"]==(v+1)*TICK and
              abs(ds)<=.0600001 and abs(da)<=.1200001 and not (ds and da) and
              near(q["odom_xyyaw"],[p["x"]+ds*cos(p["yaw"]),p["y"]+ds*sin(p["yaw"]),p["yaw"]+da]),
              "controller mismatch at v"+str(v))
        if not x["ok"]:
            check(not ds and not da and q["state"]=="stopped","motion on refusal")
            denied.append(dict(version=v,status=x["status"],causes=x.get("decision_causes",[])))
            active=None
            continue
        if x.get("decision_version")==v:
            active,expected=selection(x,policy)
            decisions.append(active)
        check(active and x["decision_id"]==active["decision_id"] and x["decision_version"]==active["version"],
              "unowned motion")
        j=v-active["version"]
        check(j<len(expected) and dist(expected[j],(ds,da))<1.e-7 and
              (q["state"]=="reached")==(j+1==len(expected)),"control or stop mismatch at "+str(v))
        if q["state"]=="reached":
            check(near(q["odom_xyyaw"],x["target"]),"arrival not acknowledged at target")
            active=None
    return dict(decisions=decisions,denials=denied,executed_warnings=warnings,
                issued_intervals=min(len(nav),len(track)-1),unexecuted_final_proposal=bool(
                    len(nav)==len(track) and nav[-1].get("decision_version")==len(track)))


def compare(left,right,*,system=False):
    """Compare only histories actually equal up through the first differing dispatch."""
    def divergence(a,b,fields):
        return next((i for i,(x,y) in enumerate(zip(a,b),1) if any(x.get(k)!=y.get(k) for k in fields)),None)
    a,b=left["track"],right["track"]
    x,y=left["nav"],right["nav"]
    limit=min(len(a)-1,len(b)-1,len(x),len(y))
    fork=divergence(x[:limit],y[:limit],("ok","word","target"))
    through=fork or limit
    observation=divergence(a,b,("cloud_sha256","odom_xyyaw"))
    moved=divergence(a,b,("signed_m","turn_rad"))
    mapping=divergence(x,y,("measured_cells","veto","scored","grid_root","direct","sites","prior_cells"))
    fields=["history_before","previous_decision_id","previous_remaining","evidence_sha256"]
    if not system:
        fields+=["menu_sha256","first_failures","cooling_sites"]
    choice=divergence(left["events"],right["events"],fields)
    cdr=next((i for i,(p,q) in enumerate(zip(left["cdr"],right["cdr"]),1) if p!=q),None)
    d1={r["version"]:r for r in left["report"]["decisions"] if r["version"]<=through}
    d2={r["version"]:r for r in right["report"]["decisions"] if r["version"]<=through}
    singles=(None if system else all(d1[i]["single_order"]==d2[i]["single_order"] for i in d1.keys()&d2.keys()))
    complete_inputs=all(len(run["cdr"])>=through and len(run["events"])>=through for run in (left,right))
    common=bool(through and complete_inputs and (system or singles) and all(z is None or z>through for z in
                (observation,moved,mapping,choice,cdr)) and (system or
                {i for i in d1 if i<through}=={i for i in d2 if i<through}))
    return dict(through=through,input_evidence_present=complete_inputs,common_input=common,common_selection_versions=sorted(d1.keys()&d2.keys()) if common else None,
                same_menu_required=not system,first_dispatch_fork=fork,first_changed_control_entity=moved,
                first_changed_control_source=moved-1 if moved else None,first_pose=divergence(a,b,("odom_xyyaw",)),
                first_cloud=divergence(a,b,("cloud_sha256",)),first_cdr=cdr,first_mapped_input=mapping,
                first_selection_evidence_change=choice,same_single_order_to_fork=singles)


def review(folder,policy,build):
    """Keep a usable prefix even if downstream evidence or final closure is absent."""
    feedback=folder/"feedback"
    problems=[]
    track=prefix(feedback/"trajectory.jsonl",problems)
    nav=[]
    for q in track[1:]:
        if not q.get("source_status"):
            break
        nav.append(q["source_status"])
    report=dict(policy=policy,primary_eligible=False,problems=problems)
    def checked(name,fn):
        try:
            return fn()
        except (ValueError,TypeError,KeyError,OSError,IndexError,AssertionError,ImportError,RuntimeError,BadZipFile) as exc:
            problems.append(name+": "+str(exc))
    last=checked("terminal",lambda:terminal(feedback,track,OBSERVATIONS))
    if last:
        if len(nav)==OBSERVATIONS-1:
            nav.append(last["source_status"])
        else:
            problems.append("unmatched control prefix")
        report["closure"]=checked("closure",lambda:sealed(feedback,last))
    report["observer"]=checked("observer",lambda:observer(folder/"audit.jsonl",nav))
    instrument=checked("HT",lambda:audit_observations(folder/"rejection_cdr.json",folder/"rejection_cdr.zip",track))
    cell_counts=instrument["cell_counts"] if instrument else None
    report["observations"]=instrument
    numeric=metrics(track,nav,cell_counts=cell_counts)
    report["metrics"]=numeric
    if not numeric["complete"] or not instrument or not instrument["complete"]:
        problems.append("incomplete independent measurement series")
    step=checked("motion",lambda:verify_steps(track,nav,policy))
    if step:
        report.update(step)
        if step["executed_warnings"]:
            problems.append("executed support warning")
    def audit_wire():
        from tunnel_wire import audit_wire
        data=audit_wire(folder,track,nav)
        check(data["complete"] and data["scene"]=="tunnel" and last and
              data["last_nav_text_sha256"]==last["source_status_sha256"] and
              data["published_feedback_sha256"]==last["published_feedback_sha256"],"incomplete or mismatched CDR wire")
        return data
    report["wire"]=checked("wire",audit_wire)
    frames=checked("index",lambda:read(folder/"rejection_cdr.json")["frames"])
    events=[]
    cdr=[]
    if frames:
        checks=checked("journal",lambda:ledger(folder/"planning_order.jsonl",policy,nav,frames,
                         list(lines(feedback/"published_feedback.jsonl"))))
        if checks:
            events,report["consumer"]=checks
        for v in range(1,len(nav)+1):
            pair=frames.get(str(v*TICK),{})
            if not all(k in pair for k in ("/scout/ht","/scout/odom")):
                break
            cdr.append([pair[k]["sha256"] for k in ("/scout/ht","/scout/odom")])
    def bindings():
        cmd=read(folder/"cmd.json")
        check(read(folder/"build.json")==dict(build,policy=policy) and cmd[:-1]==command(policy,folder)[:-1]
              and cmd[-1].startswith("record:=/") and Path(cmd[-1][8:]).parts[-2:]==(policy,"audit.jsonl"),
              "different study setup")
        seal=read(feedback/"seal.json")
        c=report["consumer"]
        wire=report["wire"]
        required={"wire.zip":wire["archive_sha256"],"wire.json":wire["index_sha256"],
                  "rejection_cdr.zip":instrument["archive_sha256"],"rejection_cdr.json":instrument["index_sha256"]}
        check(seal["files"]==required==read(folder/"capture.json")["files"] and
              seal["chain"]=={k:c[k] for k in ("events","final_chain_sha256","versions","feedback")} and
              seal["controller"]["safety_ok"] is True and seal["controller"]["scene"]=="tunnel" and
              seal["journal_sha256"]==sha(folder/"planning_order.jsonl") and
              seal["feedback_sha256"]==wire["published_feedback_sha256"],"unbound raw archives or journal")
        sweep=read(folder/"sweep.json")
        end=read(folder/"result.json")
        closed=read(folder/"released.json")
        check(sweep["ok"] and sweep["poses"]==OBSERVATIONS and sweep["mesh_sha256"]==MESH and
              sweep["trajectory_sha256"]==sha(feedback/"trajectory.jsonl") and end["rc"]==0 and
              end["reason"]=="terminal_receipt_sealed" and end["terminal_verified"] is True and end["error"] is None
              and end["entity_frames_at_stop"]==OBSERVATIONS and end["safety_ok"] is True and
              closed["domain"]==77 and closed["GPU_use_released"] and closed["owned_simulations_running"]==0,"unsafe or incomplete run")
        released=datetime.fromisoformat(closed["checked_at"])
        check(released.tzinfo and c["first_wall_ns"]<=c["last_wall_ns"]<=released.timestamp()*1e9,
              "journal and release times disagree")
        return dict(released_at=closed["checked_at"],mesh=sweep["mesh_sha256"],elapsed_wall_s=end["elapsed_wall_s"],reason=end["reason"],
                    release_sha256=sha(folder/"released.json"))
    report["run"]=checked("run",bindings)
    report["primary_eligible"]=not problems
    if problems:
        numeric["integral_m2_s"]=None
    return dict(report=report,track=track,nav=nav,events=events,cdr=cdr)


def audit(study,trial):
    bound=identity(study)
    build=read(study/"checked.json")
    check(all(build[k]==v for k,v in bound.items()) and build.get("install_sha256") and
          build.get("plugin_sha256")==sha(study/"build_frozen/install/scout_sim/lib/libscout_aede.so"),
          "unverified common installation")
    available={}
    missing={}
    for p in ORDER:
        try:
            available[p]=review(trial/p,p,build)
        except (ValueError,TypeError,KeyError,OSError,IndexError) as exc:
            missing[p]=str(exc)
    eligible={p for p,r in available.items() if r["report"]["primary_eligible"]}
    def ordered(a,b):
        return (datetime.fromisoformat(available[a]["report"]["run"]["released_at"]).timestamp()*1e9 <
                available[b]["report"]["consumer"]["first_wall_ns"])
    in_order=all(ordered(a,b) for a,b in zip(PRIMARY,PRIMARY[1:]) if a in eligible and b in eligible)
    primary=all(p in eligible for p in PRIMARY) and in_order
    comparisons={}
    for left,right in combinations(reversed(PRIMARY),2):
        if left not in eligible or right not in eligible:
            continue
        comparisons[left+" minus "+right]=compare(available[left],available[right])
    result=dict(study_sha256=bound["study_sha256"],primary_complete=primary,missing=missing,
                primary_order_confirmed=in_order if all(p in eligible for p in PRIMARY) else None,
                arms={p:r["report"] for p,r in available.items()},prefix_comparisons=comparisons,
                primary_deltas_m2_s=None,verification_benefit_observed=None,system_comparison=None)
    if all(p in available for p in PRIMARY):
        length=min(available[p]["report"]["metrics"]["prefix_frames"] for p in PRIMARY)
        result["descriptive_prefix"]=dict(frames=length,independent_ht=all(
            available[p]["report"]["metrics"]["independent_counts"] for p in PRIMARY),area_integrals={
            p:metrics(available[p]["track"][:length],available[p]["nav"][:length])["prefix_integral_m2_s"]
            for p in PRIMARY})
    def difference(a,b):
        return (available[a]["report"]["metrics"]["twice_cell_sum"]-
                available[b]["report"]["metrics"]["twice_cell_sum"])/12500
    if primary:
        pair=PRIMARY[2]
        vs={p:difference(pair,p) for p in PRIMARY[:2]}
        result["primary_deltas_m2_s"]=vs
        result["verification_benefit_observed"]=all(vs[p]>0 and
            comparisons[pair+" minus "+p]["common_input"] and comparisons[pair+" minus "+p]["first_dispatch_fork"]
            and comparisons[pair+" minus "+p]["first_changed_control_source"] for p in PRIMARY[:2])
        result["paired_proposals"]=paired_proposals(
            (None,available[pair]["nav"]),(None,available[PRIMARY[1]]["nav"]),
            comparisons[pair+" minus "+PRIMARY[1]])
    if SYSTEM in eligible and PRIMARY[2] in eligible and ordered(PRIMARY[2],SYSTEM):
        result["system_comparison"]=dict(scope="separate nominations, no isolated successor effect",
            pair_minus_frontier_m2_s=difference(PRIMARY[2],SYSTEM),
            history=compare(available[PRIMARY[2]],available[SYSTEM],system=True))
    return result


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    parser.add_argument("trial",type=Path)
    args=parser.parse_args()
    print(json.dumps(audit(args.study,args.trial),indent=2,allow_nan=False))
