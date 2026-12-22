"""Read-only Indoor comparison. Distinguish upstream TARE goals from Scout first legs."""
from argparse import ArgumentParser
from collections import Counter
from datetime import datetime
import json
from pathlib import Path

from tunnel_compare import (check, ledger, lines, observer, read, sealed, sha, terminal, verify_steps)
from tunnel_metrics import metrics
from tunnel_observations import audit_observations
from tunnel_wire import audit_wire
from tunnel_study import identity, PRIMARY, LAUNCH, TICK
from receipt_audit import MESH

N=391
SCOUT=PRIMARY[-1]
ORDER=("tare",SCOUT)
SETTINGS=["scene:=indoor" if x=="scene:=tunnel" else x for x in LAUNCH]
PROTOCOL=dict(order=list(ORDER),scene="indoor",observations=N,intervals=N-1,tick_ns=TICK,
              scout_launch=SETTINGS,mesh_sha256=MESH,first_task_second=0,terminal_observation_only=True,
              original_group_scans=5,first_target_version=5,primary="direct_measured_world_xy_trapezoid_m2_s",
              no_restart=True,include_waiting=True,include_refusals=True,one_run_per_system=True)


def elapsed(v):
    return None if v is None else (v-1)/10


def describe(track,nav,policy):
    """Use only dispatched intervals. Reaching a tracking prefix is not reaching an upstream goal."""
    issued=nav[:len(track)-1]
    paired=list(zip(issued,track[1:]))
    def first(fn):
        return next((i for i,(x,q) in enumerate(paired,1) if fn(x,q)),None)
    approval=first(lambda x,q:x["ok"])
    drive=first(lambda x,q:q["signed_m"]!=0.)
    motion=first(lambda x,q:q["signed_m"]!=0. or q["turn_rad"]!=0.)
    arrived=[i+1 for i,(x,q) in enumerate(paired,1) if q["state"]=="reached" and x["ok"]]
    start=[dict(version=i,status=x["status"],source=(x.get("tare") or {}).get("source_frame"),
                native_state=(x.get("tare") or {}).get("state"),permission=x["ok"],path_poses=x["path_poses"],
                entity=i+1,ds=q["signed_m"],da=q["turn_rad"],state=q["state"])
           for i,(x,q) in enumerate(paired[:5],1)]
    out=dict(first_five=start,first_permission=approval,first_motion=motion,first_translation=drive,
             wait_to_permission_s=elapsed(approval),wait_to_motion_s=elapsed(motion),wait_to_translation_s=elapsed(drive),
             no_permission_intervals=sum(not x["ok"] for x in issued),
             zero_motion_intervals=sum(not(q["signed_m"] or q["turn_rad"]) for _,q in paired),
             arrived_entities=arrived,tracking_stop_counts=dict(Counter(q["state"] for _,q in paired)),
             navigation_statuses=dict(Counter(x["status"] for x in issued)))
    if policy=="tare":
        check(all(x["tare"]["state"]=="await_first" and x["tare"]["goal"] is None and not x["ok"]
                  and not q["signed_m"] and not q["turn_rad"] for x,q in paired[:4]),"lost startup wait")
        starts={x["version"]:x for x in issued if x["tare"]["state"]=="new"}
        rows=[]
        for v,x in starts.items():
            check(v%5==0 and x["tare"]["source_frame"]==v,"wrong goal generation")
            seq=[(k,y,q) for k,(y,q) in enumerate(paired[v-1:v+4],v) if y["tare"]["source_frame"]==v]
            check(seq and all(y["tare"]["goal"]==x["tare"]["goal"] for k,y,q in seq),"stale assignment")
            ack=[k+1 for k,y,q in seq if q["state"]=="reached" and y["ok"]]
            final=[k+1 for k,y,q in seq if y.get("at_final_goal") and y["ok"] and q["state"]=="reached"]
            rows.append(dict(version=v,goal=x["tare"]["goal"],issued=[k for k,_,_ in seq],
                licensed=sum(y["ok"] for _,y,_ in seq),prefix_or_goal_arrivals=ack,
                final_goal_arrivals=final,refused=[k for k,y,q in seq if not y["ok"]],
                terminal_confirmation_only=bool(nav[-1].get("at_final_goal") and
                    nav[-1]["tare"]["source_frame"]==v and not final)))
        reset=[x["version"] for x in nav if x["tare"]["reset"]]
        out.update(original_groups=len(nav)//5,ungrouped_scans=len(nav)%5,
                   group_status=dict(Counter(x["tare"]["state"] for x in nav if x["version"]%5==0)),
                   native_state_intervals=dict(Counter(x["tare"]["state"] for x in issued)),
                   no_target_intervals=sum(x["tare"]["goal"] is None for x in issued),
                   refused_target_intervals=sum(not x["ok"] and x["tare"]["goal"] is not None for x in issued),
                   reset_versions=reset,group_outcomes=rows,
                   bridge_wait_ms=[x["tare"]["waiting_ms"] for x in nav],
                   terminal_state=nav[-1]["tare"]["state"],
                   any_tracking_arrival_groups=sum(bool(r["prefix_or_goal_arrivals"]) for r in rows),
                   exact_goal_arrival_groups=sum(bool(r["final_goal_arrivals"]) for r in rows),
                   assigned_groups=len(rows),exact_goal_rate=(sum(bool(r["final_goal_arrivals"]) for r in rows)/len(rows)
                                                            if rows else None))
    return out


def arm(folder,policy,manifest):
    common=manifest["checked"]
    adapter=manifest["tare"]
    expected=dict(common,policy=policy,frame_budget=N,parent_frame_budget=common["frame_budget"],adapter_manifest=adapter)
    check(read(folder/"build.json")==expected and adapter["observations"]==N and
          adapter["scene"]=="indoor" and adapter["mesh_sha256"]==MESH,"different parent build or scene")
    fb=folder/"feedback"
    track=list(lines(fb/"trajectory.jsonl"))
    last=terminal(fb,track,N)
    closure=sealed(fb,last)
    nav=[q["source_status"] for q in track[1:]]+[last["source_status"]]
    witness=observer(folder/"audit.jsonl",nav)
    wire=audit_wire(folder,track,nav)
    ht=audit_observations(folder/"rejection_cdr.json",folder/"rejection_cdr.zip",track,intervals=N-1)
    numeric=metrics(track,nav,cell_counts=ht["cell_counts"],intervals=N-1)
    check(wire["complete"] and ht["complete"] and numeric["complete"] and wire["scene"]=="indoor"
          and wire["last_nav_text_sha256"]==last["source_status_sha256"] and
          wire["published_feedback_sha256"]==last["published_feedback_sha256"],"incomplete instrument")
    details=describe(track,nav,policy)
    seal=read(fb/"seal.json")
    release=read(folder/"released.json")
    end=read(folder/"result.json")
    sweep=read(folder/"sweep.json")
    hashes={"wire.zip":wire["archive_sha256"],"wire.json":wire["index_sha256"],
            "rejection_cdr.zip":ht["archive_sha256"],"rejection_cdr.json":ht["index_sha256"]}
    check(seal["files"]==hashes==read(folder/"capture.json")["files"] and
          seal["feedback_sha256"]==wire["published_feedback_sha256"] and
          seal["controller"]["scene"]=="indoor" and seal["controller"]["safety_ok"] is True and
          sweep["ok"] and sweep["trajectory_sha256"]==last["trajectory_sha256"] and
          sweep["poses"]==N and sweep["mesh_sha256"]==MESH and release["domain"]==77 and
          release["GPU_use_released"] and release["owned_simulations_running"]==0 and end["rc"]==0 and
          end["terminal_verified"] is True and end["reason"]=="terminal_receipt_sealed" and
          end["entity_frames_at_stop"]==N and end["safety_ok"] is True and end["error"] is None,
          "unsafe sweep, inconsistent instruments or incomplete closure")
    outgoing=list(lines(fb/"published_feedback.jsonl"))
    index=read(folder/"rejection_cdr.json")["frames"]
    cmd=read(folder/"cmd.json")
    output=cmd[-2 if policy=="tare" else -1]
    check(output.startswith("record:=/") and Path(output[8:]).parts[-2:]==(folder.name,"audit.jsonl"),"wrong capture")
    if policy==SCOUT:
        check(cmd[:-1]==SETTINGS+["policy:="+SCOUT],"wrong Scout configuration")
        steps=verify_steps(track,nav,SCOUT)
        check(not steps["executed_warnings"] and steps["issued_intervals"]==N-1,"unverified Scout steps")
        journal=folder/"planning_order.jsonl"
        _,audit=ledger(journal,policy,nav,index,outgoing)
        check(seal["chain"]=={k:audit[k] for k in ("events","final_chain_sha256","versions","feedback")},
              "wrong ordered Scout journal")
        n=len(numeric["dispatches"])
        hits=numeric["outcomes"].get("reached",0)
        details.update(consumption=audit,checks=steps,arrival_count=hits,assigned_legs=n,
                       first_leg_rate=hits/n if n else None)
        start=audit["first_wall_ns"]
    else:
        # The generic refusal clock counts every missing permit. Report explicit goal rejections separately.
        numeric["refusal_clock_includes_unassigned_wait"]=True
        check(cmd[:2]==["ros2","launch"] and Path(cmd[2]).name=="sim_tare.launch.py" and
              cmd[3:5]==["scene:=indoor","label:="+folder.name] and cmd[-1]=="rviz:=false",
              "wrong upstream launch")
        local=folder/"bridge/experiments/tare"
        for name,h in adapter["adapters"].items():
            check(sha(local/name)==h,"changed upstream bridge "+name)
        out=folder/"bridge/evidence/tare"/folder.name
        journal=out/"receipts.jsonl"
        native=read(folder/"native_check.json")
        check(native["stage"]=="closed" and native["observations"]==N and native["native_groups"]==78 and
              native["resets"]==len(details["reset_versions"]) and native["refused_steps"]==details["no_permission_intervals"]
              and native["zero_steps"]==details["zero_motion_intervals"] and
              native["exit"]==release["native_exit"]==read(out/"exit.json") and native["exit"]["all_reaped"]
              and release["native_domain"]==81 and seal["chain"]["stage"]=="before_seal","native check mismatch")
        by_name={Path(path).name:h for path,h in seal["chain"]["sha256"].items() if Path(path).name!="terminal.json"}
        for p in (journal,out/"decisions.jsonl",out/"native.jsonl",out/"request.json",out/"inputs.json",
                  out/"parameters.json",fb/"trajectory.jsonl",fb/"published_feedback.jsonl"):
            check(sha(p)==by_name[p.name],"changed native chain "+p.name)
        for p in (out/"terminal.json",fb/"terminal.json"):
            check(sha(p) in seal["chain"]["sha256"].values(),"unbound terminal "+str(p))
        plans=list(lines(out/"decisions.jsonl"))
        check(len(plans)==N and all(r["navigation"]==x and r["cloud_sha256"]==q["cloud_sha256"] and
              all(r["cdr_sha256"][k]==index[str(i*TICK)][k]["sha256"] for k in ("/scout/ht","/scout/odom"))
              for i,(r,x,q) in enumerate(zip(plans,nav,track),1)),"different actual TARE input")
        start=next(lines(journal))["received_ns"]
        details.update(native_exit=native["exit"],original_receipts_sha256=sha(out/"native.jsonl"))
    check(seal["journal_sha256"]==sha(journal),"changed consumption journal")
    return dict(policy=policy,controller=details,closure=closure,first_wall_ns=start,
                released_at=release["checked_at"],elapsed_wall_s=end["elapsed_wall_s"],metrics=numeric,
                observer=witness,wire=wire,observations=ht,root=str(folder),
                initial_cdr={k:x["sha256"] for k,x in index[str(TICK)].items()},
                initial_pose=track[0]["odom_xyyaw"],initial_cloud=track[0]["cloud_sha256"])


def audit(study,tare,scout):
    recipe=read(study/"tare_indoor.json")
    build=read(study/"checked.json")
    check(recipe["checked"]==build and recipe["protocol"]==PROTOCOL and
          all(build[k]==v for k,v in identity(study).items()),"changed 391-frame reference")
    check(build["plugin_sha256"]==sha(study/"build_frozen/install/scout_sim/lib/libscout_aede.so"),
          "changed common simulator")
    result=dict(protocol=PROTOCOL,complete=False,reports={},problems={},scout_minus_tare_m2_s=None)
    for policy,folder in zip(ORDER,(tare,scout)):
        try:
            result["reports"][policy]=arm(folder,policy,recipe)
        except (OSError,ValueError,KeyError,TypeError,AssertionError,IndexError) as exc:
            result["problems"][policy]=str(exc)
    if not result["problems"]:
        a,b=(result["reports"][name] for name in ORDER)
        same=all(a[key]==b[key] for key in ("initial_cdr","initial_pose","initial_cloud"))
        ordered=datetime.fromisoformat(a["released_at"]).timestamp()*1e9 < b["first_wall_ns"]
        result.update(same_initial_measurement=same,registered_order=ordered,complete=ordered,
                      identical_protocol_except_system_and_waiting=same and ordered)
        if ordered:
            result["scout_minus_tare_m2_s"]=(b["metrics"]["twice_cell_sum"]-a["metrics"]["twice_cell_sum"])/12500
            result["scout_minus_tare_last_m2"]=round(b["metrics"]["last_m2"]-a["metrics"]["last_m2"],7)
    return result


if __name__=="__main__":
    cli=ArgumentParser(description=__doc__)
    for key in ("study","tare","scout"):
        cli.add_argument(key,type=Path)
    print(json.dumps(audit(**vars(cli.parse_args())),allow_nan=False,indent=2))
