"""Compare verified arrival headings at the SAME selected observation point.

No rollout after a replacement. Each observation is a separate one-step question
on the recorded stream. Never use future sensing or trajectory to rank headings.
"""
import argparse
import json
from math import atan2, ceil, dist, pi
from pathlib import Path

from diagnose_prefix import zipped, events, GridMap, Odometry, decode_grid, xytheta
from scout_navigation import lattice as T
from scout_navigation.engine import Engine, quantize
from scout_navigation.motion import angle
from scout_navigation.roadmap import Roadmap
from scout_navigation.terrain import Mission, world


def ticks(u,w):
    n=0
    for c in w:
        d,a=T.signed(u[2],c)
        n+=max(0,ceil(max((abs(d)-1.e-5)/.06,(abs(a)-1.e-6)/.12)))
        u=T.next_state(u,c)
    return n


def orientations(m, row):
    g=Roadmap(m)
    start=m.root
    target=tuple(row["requested_goal"])
    final=quantize(target)
    x,y,h=quantize(row["intermediate_target"])
    heads=g.sites[x,y][1]
    assert h in heads
    course=atan2(y-start[1],x-start[0])
    ahead=atan2(target[1]-y*T.S,target[0]-x*T.S)
    def closest(yaw):
        return min(heads,key=lambda t:(abs(angle(T.TH[t]-yaw)),t))
    choices=[]
    for j in dict.fromkeys([h,closest(course),closest(course+pi),closest(ahead),closest(ahead+pi)]):
        port=x,y,j
        plan=g.plan(port,max_hybrid=1,hybrid_cap=120)
        if not plan["ok"]:
            choices.append(dict(port=port,status=plan["status"]))
            continue
        end=plan["end"]
        word=plan["word"]
        retreat=m.layer.replay(end,T.invert(word),audit=True)
        further=[c for c in "FR" if m.layer.ok(end,c)
                 and dist(T.step(end[:3],c)[:2],final[:2]) < dist(end[:2],final[:2])]
        if not further or not retreat["ok"] or retreat["end"][:3]!=start[:3]:
            choices.append(dict(port=port,status="no_return_or_successor"))
            continue
        proof=m.layer.replay(start,word,audit=True)
        assert proof["ok"] and proof["end"]==end
        choices.append(dict(port=port,status="verified",end=end,word=word,
                ticks=ticks(start,word),ns=proof["ns"],margin=proof["margin"],
                return_word=T.invert(word),further=further))
    current=choices[0]
    assert current["word"]==row["word"] and current["status"]=="verified"
    best=min((q for q in choices if q["status"]=="verified"),
             key=lambda q:(q["ticks"],-q["margin"],q["ns"],q["port"]))
    return dict(version=m.version,stamp_ns=m.ns,start=start,xy=(x,y),
                original=current,best=best,saved_ticks=current["ticks"]-best["ticks"],choices=choices)


def run(folder,limit):
    records=events(folder)
    out=[]
    for i,pair in enumerate(zipped(folder/"rejection_cdr.zip"),1):
        if i>limit: break
        row=records[i-1]
        source=decode_grid(pair[GridMap])
        assert row["version"]==i and row["stamp_ns"]==int(source["ns"])
        pose=xytheta(pair[Odometry].pose.pose)
        assert dist(pose[:2],row["measured_pose"][:2])<1.e-8
        root=(*quantize(pose),row["measured_pose"][3])
        if i==1:
            m=Mission("orientation",root,sim_prior=True,start_xy=(0.,0.))
        m.ingest_ht(source,task=m.task,parent=m.version,root=root)
        if (row["status"]=="verified_prefix" and row["prefix_source"]=="measured_hub"
            and not row["ingress"]):
            assert tuple(row["grid_root"])==root
            out.append(orientations(m,row))
    return dict(scope="separate fixed observations; estimates for next motion only, not a rollout",cases=out)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--limit",type=int,default=469)
    a=p.parse_args()
    print(json.dumps(run(a.folder,a.limit),allow_nan=False,indent=2))
