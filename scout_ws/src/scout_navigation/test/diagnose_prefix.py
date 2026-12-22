"""Read-only check of a simulation navigation failure. No nodes or commands.

An audit-only report describes decisions actually made. Optional CDR checks
rebuild at most the available history; missing latches are never fabricated.
"""
import argparse
from collections import Counter
import json
from math import atan2, dist, hypot
from pathlib import Path
from zipfile import ZipFile

from rclpy.serialization import deserialize_message
from audit_gazebo import inputs, GridMap, Odometry, decode_grid, xytheta
from scout_navigation import lattice as T
from scout_navigation.engine import Engine, quantize
from scout_navigation.messages import stamp_ns
from scout_navigation.motion import angle, geometry
from scout_navigation.terrain import world


def events(folder):
    path=folder/"audit.jsonl"
    if not path.is_file():
        return []
    return [x["result"] for x in map(json.loads,path.read_text().splitlines()) if x["topic"]=="navigation_status"]


def zipped(path):
    with ZipFile(path) as z:
        names=set(z.namelist())
        for ns in sorted({int(x.split("/")[0]) for x in names if x.endswith("/ht.cdr")}):
            if f"{ns}/odom.cdr" not in names:
                continue
            pair = {cls:deserialize_message(z.read(f"{ns}/{name}.cdr"),cls)
                    for name,cls in (("odom",Odometry),("ht",GridMap))}
            assert all(stamp_ns(msg.header)==ns for msg in pair.values())
            yield pair


def menu(e, target):
    m,g=e.mission,e.graph
    s=m.root
    d=dist(s[:2],target[:2])
    out={}
    for source,sites in (("measured_hub",g.sites),("prior_boundary",g.bootstrap_sites())):
        counts=Counter()
        choices=[]
        for xy,heads,_ in sites.values():
            length=dist(xy,s[:2])
            progress=d-dist(xy,target[:2])
            if not (.24<=length*T.S<=1.6):
                counts["outside_distance"]+=1
                continue
            if progress*T.S<.20:
                counts["too_little_progress"]+=1
                continue
            counts["eligible_centres"]+=1
            bearing=atan2(target[1]-xy[1],target[0]-xy[0])
            for h in heads:
                turn=abs(angle(T.TH[h]-T.TH[s[2]]))
                onward=min(abs(angle(T.TH[h]-bearing)),abs(angle(T.TH[h]-bearing+3.141592653589793)))
                utility=progress/length-.28*turn-.14*onward+.12*progress*T.S
                choices.append((-utility,(*xy,h)))
        choices.sort()
        out[source]=dict(centres=len(sites),filters=counts,eligible_ports=len(choices),
                         top6_centres=len({u[:2] for _,u in choices[:6]}),
                         top6=[dict(port=q,xyyaw=world(q),rank=-score) for score,q in choices[:6]])
    return out


def inspect(e, source, reported):
    m=e.mission
    start=m.root
    t=quantize(e.goal)
    layer=m.layer
    route=e.plan()
    # Surface evidence at the exact goal must not be inferred from the route alone.
    stop=geometry((0.,0.),(*e.goal,0),(0.,0.))[0]
    center=source["xy"][:2]
    limits=[abs(center[i]-e.goal[i]) for i in (0,1)]
    body_lim=max(max(abs(i*T.S-center[0]),abs(j*T.S-center[1])) for i,j in stop)
    return dict(map_stamp_ns=m.ns,available_history_pages=m.version,measured=e.measured,
        centre_window=center.tolist() if hasattr(center,"tolist") else list(center),
        goal_center_in_window=max(limits)<=120.5*T.S,goal_body_in_window=body_lim<=120.5*T.S,
        exact_goal_support=dict(all=len(stop),unknown=len(stop-layer.support-m.veto),
            unsupported=len(stop-layer.support),
            direct=len(stop&m.direct),hard=len(stop&m.hard),veto=len(stop&m.veto)),
        root=start,root_distance_to_original_prior_m=hypot(start[0],start[1])*T.S,
        grid_terminal_gate=layer.why(t,"S"),measured_ingress_rejection=e.why,
        reconstructed_status=route["status"],reconstructed_why=route["why"],
        reconstructed_prefix=route["intermediate_target"],prefix_source=route["prefix_source"],
        reconstructed_attempts=route["prefix_trials"],
        original_status=reported.get("status") if reported else None,
        original_goal=reported.get("requested_goal") if reported else None,
        graph=dict(sites=len(e.graph.sites),throats=len(e.graph.throats)),
        candidates=menu(e,t))


def diagnose(folder, first_goal=None, cdr=None):
    records=events(folder)
    issues=[r for r in records if not r["ok"]]
    first=issues[0] if issues else {}
    if first_goal is not None:
        target=first_goal
    elif records:
        target=records[0]["requested_goal"]
        assert all(r.get("requested_goal")==target for r in records)
    else:
        raise ValueError("Need audit.jsonl or --first-goal x,y,yaw")
    metrics=("version","stamp_ns","status","ok","measured_pose","intermediate_target","prefix_source",
             "planned_end","at_final_goal","terminal_reason","prefix_trials","why","remaining_goal_m",
             "sites","passage_sites","prior_gates","gate_margin","stats","changes")
    decisions=[{k:r.get(k) for k in metrics} for r in records
               if r.get("status")!="revalidated" and (r["ok"] or r is first)]
    report=dict(goal=target,recorded_pages=len(records),recorded_status=Counter(r["status"] for r in records),
                first_rejection=first,recorded_decisions=decisions)
    if first_goal is not None:
        report={"scope":"first archived simulation scan, alternative target; no execution or future observation",
                "goal":target}
    hist={}
    if cdr is None:
        cdr=folder/"rejection_cdr.zip"
    if (folder/"observations").is_dir():
        stream=inputs(folder/"observations")
    elif cdr.is_file():
        stream=zipped(cdr)
    else:
        report["raw"]="no saved CDR input; only recorded ROS decisions are available"
        return report
    profile=(records[0].get("search_profile","baseline") if records else "baseline")
    prefix=(records[0].get("prefix_profile","progress") if records else "progress")
    e=Engine(",".join(map(str,target)),sim_prior=True,search_profile=profile,prefix_profile=prefix)
    ns_to_row={r["stamp_ns"]:r for r in records}
    focus=first.get("stamp_ns")
    times=[]
    for pair in stream:
        od=pair[Odometry]
        packet=decode_grid(pair[GridMap])
        stamp=int(packet["ns"])
        assert stamp==stamp_ns(od.header)
        if first_goal is None and focus is not None and stamp>focus:
            break
        v=od.twist.twist.linear.x
        e.ingest(packet,xytheta(od.pose.pose),gear=(1 if v>0 else -1) if abs(v)>.025 else None)
        times.append(stamp)
        if first_goal is not None or stamp==focus or (not focus and len(times)==1):
            hist=inspect(e,packet,ns_to_row.get(stamp))
            break
        e.plan()
    complete=bool(times and times[0]==100000000 and all(b-a==100000000 for a,b in zip(times,times[1:])))
    report.update(available_input_pages=len(times),first_input_stamp_ns=times[0] if times else None,
        continuous_from_start=complete, raw_diagnostic=hist,
        interpretation=("Replay uses supplied observations, no motion or controller feedback."
                        if complete else "Partial CDR only. Earlier map, latches, caches and route are unavailable. "
                        "Reconstruction is a local diagnostic, not evidence of an executable replacement."))
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--first-goal",help="first snapshot only, x,y,yaw")
    p.add_argument("--cdr",type=Path,help="optional zipped stamp/{odom,ht}.cdr")
    args=p.parse_args()
    goal=[float(v) for v in args.first_goal.split(",")] if args.first_goal else None
    print(json.dumps(diagnose(args.folder,goal,args.cdr),allow_nan=False,indent=2))
