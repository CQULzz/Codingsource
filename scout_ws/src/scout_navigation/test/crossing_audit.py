"""Exhaust all directed lattice translations across an evaluator's aperture plane.

The evaluator uses scene geometry solely for offline queries. Neither the
mission nor any online planner receives the bounds. Stops always use the same
full footprint, and at every step we check the actual heading in both gears.
"""
import argparse
from collections import Counter
from copy import copy
from hashlib import sha256
import json
from math import ceil, floor, dist
from pathlib import Path

from diagnose_prefix import zipped,events,GridMap,Odometry,decode_grid,xytheta
from scout_navigation import lattice as T
from scout_navigation.engine import quantize, ingress
from scout_navigation.motion import template
from scout_navigation.roadmap import Roadmap
from scout_navigation.terrain import Mission,Layer
from search_audit import full_astar
from terminal_audit import terminal


def crossing(left,right,cut):
    """Include oblique length-two actions whose endpoints may straddle a cut."""
    for h in range(16):
        for c in "FR":
            dx,dy,_=T.step((0,0,h),c)
            if dy<=0:
                continue
            for y in range(ceil(cut)-dy,ceil(cut)):
                prop=(cut-y)/dy
                for x in range(ceil(left-prop*dx),floor(right-prop*dx)+1):
                    yield (x,y,h),c


def profile(layer,commands,details=False):
    causes=Counter()
    passed=[]
    for start,cmd in commands:
        reason,key,_=layer.check(start,cmd)
        end=T.step(start,cmd)
        if reason=="ok":
            reason,key,_=layer.check(end,"S")
        causes[reason]+=1
        if reason=="ok":
            passed.append((start,cmd,end))
    row=dict(causes=causes,count=sum(causes.values()),admitted=len(passed))
    if details:
        row["actions"]=passed
    return row


def terminal_headings(m,t):
    out=[]
    for h in range(16):
        q=(*t[:2],h)
        stop=m.layer.why(q,"S")
        check=terminal(m.layer,m.root[:3],q,cap=100) if stop[0]=="ok" else None
        out.append(dict(heading=h,stop=stop,check=check))
    return out


def audit(folder,limit,cap):
    rows=events(folder)
    raw=folder/"rejection_cdr.zip"
    record=json.loads((folder/"rejection_cdr.json").read_text())
    h=sha256()
    with raw.open("rb") as f:
        for chunk in iter(lambda:f.read(1048576),b""):
            h.update(chunk)
    assert h.hexdigest()==record["sha256"]
    geometry=json.loads((folder/"passage.json").read_text())
    x0,x1=(x/T.S for x in geometry["entry_x_m"])
    entry,exit_y=(geometry[k]/T.S for k in ("entry_y_m","exit_y_m"))
    planes={"entry":entry,"exit":exit_y}
    actions={k:list(crossing(x0,x1,y)) for k,y in planes.items()}
    latest={}
    first={}
    def emit(**obj):
        print(json.dumps(obj,allow_nan=False),flush=True)
    emit(kind="protocol",run=folder.name,archive=h.hexdigest(),limit=limit,
         geometry_used_for_evaluation_only=[x0,x1,entry,exit_y],
         description="every lattice F/R with positive y and centre crossing at x within aperture; check atom and stop")
    for i,pair in enumerate(zipped(raw),1):
        row=rows[i-1]
        p=decode_grid(pair[GridMap])
        pose=xytheta(pair[Odometry].pose.pose)
        assert i==row["version"] and int(p["ns"])==row["stamp_ns"]==i*100000000
        assert dist(pose[:2],row["measured_pose"][:2])<1.e-7
        root=(*quantize(pose),row["measured_pose"][3])
        if i==1:
            m=Mission("crossing",root,sim_prior=True,start_xy=(0.,0.))
        m.ingest_ht(p,task=m.task,parent=m.version,root=root)
        assert len(m.direct)==row["direct"] and len(m.scores)==row["scored"] and len(m.veto)==row["veto"]
        in_view=round(p["xy"][1]/T.S)+120>=entry
        if in_view or first or i==limit:
            if in_view:
                first.setdefault("entry_y_in_crop",i)
            summaries={}
            for name,seq in actions.items():
                current=profile(m.layer,seq,True)
                if current["admitted"]:
                    first.setdefault(name+"_admitted",i)
                if current["admitted"]+current["causes"].get("no_score",0)+sum(
                      current["causes"].get(k,0) for k in ("direction","latched_low")):
                    first.setdefault(name+"_has_sweep_support",i)
                if latest.get(name)!=current:
                    summaries[name]=current
                    latest[name]=current
            if summaries:
                emit(kind="change",version=i,pose=pose,planes=summaries)
        if i==limit:
            break
    assert i==limit
    measured=(*pose,root[3])
    bridge,why=ingress(m.layer,measured)
    assert bridge and not why
    m.root=bridge["root"]
    assert list(m.root)==row["grid_root"]
    goal=quantize(row["requested_goal"])
    result={}
    for name in ("strict","without_historical_low_scores"):
        view=copy(m)
        if name!="strict":
            view.low={}
        view.layer=Layer(view)
        by_plane={label:profile(view.layer,seq,True) for label,seq in actions.items()}
        cut_counts=[]
        for y in range(ceil(entry),ceil(exit_y)+1):
            seq=list(crossing(x0,x1,y-.5))
            rec=profile(view.layer,seq)
            cut_counts.append(dict(row=y,**rec))
        isolated=terminal_headings(view,goal)
        result[name]=dict(crossings=by_plane,centre_cuts=cut_counts,terminal=isolated)
    graph=Roadmap(m)
    plan=graph.plan(goal)
    emit(kind="proof",version=i,first=first,root=m.root,target=goal,tests=result,
         named_throats=sorted(graph.throats),roadmap_status=plan["status"],roadmap_stats=plan["stats"])
    if cap:
        answer,stats=full_astar(Layer(m),m.root,(*goal,None),cap)
        emit(kind="full_astar",version=i,answer=answer,stats=stats)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--version",required=True,type=int)
    p.add_argument("--cap",type=int,default=200000)
    a=p.parse_args()
    audit(a.folder,a.version,a.cap)
