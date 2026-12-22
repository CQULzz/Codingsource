"""Reachable, reversible missing-score observation sites, independent per map.

Each heading and gear label retains the non-dominated (cost, minimum margin)
pairs. A larger search is an offline bound within the same radius and cost.
Do not use any future packet, scene geometry, or an earlier alternative path.
"""
from argparse import ArgumentParser
from collections import Counter
from heapq import heappop,heappush
import json
from math import dist
from pathlib import Path
from zipfile import ZipFile
from hashlib import sha256

from rclpy.serialization import deserialize_message
from diagnose_prefix import GridMap,Odometry,decode_grid,xytheta,events
from probe_boundary import rebuild
from scout_navigation import lattice as T
from scout_navigation.engine import quantize,ingress,check_motion
from scout_navigation.motion import advance,angle,measured_sweep
from scout_navigation.probe import probe
from scout_navigation.storage import record_footprint,update_undriven,SIZE
from scout_navigation.explore import frontier
from scout_navigation.terrain import world


def first_expansion(m,target,ends):
    """Instrument the frozen greedy queue without filtering out prior body coverage."""
    start=m.root
    q=[(dist(start[:2],target[:2]),0,start,"")]
    costs={start:0}
    expanded=0
    hits=[]
    while q and ends:
        d,cost,u,w=heappop(q)
        if costs[u]!=cost:
            continue
        expanded+=1
        if u in ends and w and w[-1] in "FR":
            ret=m.layer.replay(u,T.invert(w),audit=True)
            if ret["ok"] and ret["end"][:3]==start[:3]:
                hits.append(dict(end=u,pop=expanded,word=w,ns=cost))
                ends.remove(u)
        for c in T.CMDS:
            v=T.next_state(u,c)
            nc=cost+T.ns(u[2],c)
            if (nc>=costs.get(v,10**30) or nc>3000000000 or
                dist(v[:2],start[:2])*T.S>1.6 or not m.layer.ok(u,c)):
                continue
            costs[v]=nc
            heappush(q,(dist(v[:2],target[:2]),nc,v,w+c))
    return hits


def alternatives(m,measured,target,cap=160):
    layer=m.layer
    bridge,why=ingress(layer,measured)
    if not bridge:
        return dict(why=why)
    m.root=bridge["root"]
    start=m.root
    initial=dist(start[:2],target[:2])
    selected=probe(m,target,cap=cap)
    base_margin=bridge["margin"]
    retreat=(*world(start),start[3])
    for d,a in reversed(bridge["actions"]):
        action=(-d,-a)
        reason,key,gap=check_motion(layer,retreat,action)
        if reason!="ok":
            return dict(inverse_ingress=reason,key=key)
        base_margin=min(base_margin,gap)
        retreat=advance(retreat,action)
    assert dist(retreat[:2],measured[:2])<1.e-7 and abs(angle(retreat[2]-measured[2]))<1.e-7
    initial_front=frontier(m,start[:2])
    queue=[(0,-base_margin,start,"")]
    labels={start:[(0,base_margin)]}
    candidates=[]
    stats=Counter()
    by_center={}
    while queue:
        cost,ng,u,w=heappop(queue)
        gap=-ng
        if (cost,gap) not in labels[u]:
            continue
        stats["expanded"]+=1
        d=dist(u[:2],target[:2])
        if w and w[-1] in "FR" and (initial-d)*T.S>=.20:
            x,y=u[:2]
            c=w[-1]
            v=T.next_state(u,c)
            reason,key,_=layer.check(u,c)
            if (reason=="no_score" and dist(v[:2],target[:2])<d and (x,y) in m.direct and layer.ok(u)):
                direct=layer.replay(start,w,audit=True)
                back=layer.replay(u,T.invert(w),audit=True)
                assert direct["ok"] and direct["end"]==u and back["ok"] and back["end"][:3]==start[:3]
                assert abs(min(base_margin,direct["margin"],back["margin"])-gap)<1.e-9
                if (x,y) not in by_center:
                    by_center[x,y]=len(frontier(m,(x,y))-initial_front)
                candidates.append(dict(end=u,word=w,missing_reader=key,margin=gap,ns=cost,
                    direct_margin=direct["margin"],return_margin=back["margin"],
                    gain=by_center[x,y],progress_m=(initial-d)*T.S,
                    displacement_m=dist(start[:2],u[:2])*T.S,
                    measured_progress_m=dist(measured[:2],world(target)[:2])-dist(world(u)[:2],world(target)[:2]),
                    measured_cost=cost*1.e-9+sum(abs(d)+abs(a)*2/3.141592653589793 for d,a in bridge["actions"]),
                    undriven=bool(m.tiles[x//SIZE,y//SIZE]["undriven"][y%SIZE,x%SIZE])))
        for c in T.CMDS:
            v=T.next_state(u,c)
            nc=cost+T.ns(u[2],c)
            if nc>3000000000 or dist(v[:2],start[:2])*T.S>1.6:
                continue
            if any(a<=nc and b>=gap for a,b in labels.get(v,())):
                continue
            link=layer.check(u,c)
            if link[0]!="ok":
                continue
            back=layer.check(v,T.invert(c))
            if back[0]!="ok":
                continue
            new=min(gap,link[2],back[2])
            if any(a<=nc and b>=new for a,b in labels.get(v,())):
                continue
            labels[v]=[(a,b) for a,b in labels.get(v,()) if a<nc or b>new]+[(nc,new)]
            heappush(queue,(nc,-new,v,w+c))
    stats["states"]=len(labels)
    def dominates(a,b):
        pairs=[(a[k],b[k]) for k in ("progress_m","gain","margin")]+[(b["ns"],a["ns"])]
        return all(x>=y for x,y in pairs) and any(x>y for x,y in pairs)
    def front(seq):
        return [r for r in seq if not any(dominates(other,r) for other in seq)]
    eligible=[r for r in candidates if r["undriven"]]
    return dict(version=m.version,measured=measured,root=start,ingress=bridge["word"],ingress_margin=base_margin,
                stats=stats,original_probe=selected,all_boundary_candidates=candidates,
                first_greedy_visit=first_expansion(m,target,{r["end"] for r in candidates}),
                nondominated_all=front(candidates),nondominated_undriven=front(eligible))


def trial(folder,begin,stop):
    m,packet,row,digest=rebuild(folder,begin)
    records=events(folder)
    # Reconstruct the measured footprint independently of the unexecuted proposal.
    visited={}
    prev=None
    for r in records[:begin]:
        pose=tuple(r["measured_pose"][:3])
        record_footprint(visited,measured_sweep(prev,pose))
        prev=pose
    assert update_undriven(m.tiles,visited)==row["untraversed_cells"]
    manifest=json.loads((folder/"rejection_cdr.json").read_text())
    print(json.dumps(dict(kind="protocol",archive=digest,begin=begin,stop=stop,
                          scope="separate observation snapshots; legal reverse atom required at every action")),flush=True)
    with ZipFile(folder/"rejection_cdr.zip") as z:
        for i in range(begin,stop+1):
            r=records[i-1]
            if i>begin:
                pair={}
                for label,cls in (("odom",Odometry),("ht",GridMap)):
                    ref=manifest["frames"][str(i*100000000)]["/scout/"+label]
                    buf=z.read(ref["name"])
                    assert sha256(buf).hexdigest()==ref["sha256"]
                    pair[label]=deserialize_message(buf,cls)
                pose=xytheta(pair["odom"].pose.pose)
                packet=decode_grid(pair["ht"])
                assert int(packet["ns"])==i*100000000==r["stamp_ns"]
                root=(*quantize(pose),r["measured_pose"][3])
                m.ingest_ht(packet,task=m.task,parent=m.version,root=root)
                record_footprint(visited,measured_sweep(prev,pose))
                prev=pose
                assert update_undriven(m.tiles,visited)==r["untraversed_cells"]
            print(json.dumps(alternatives(m,tuple(r["measured_pose"]),quantize(r["requested_goal"])),
                             allow_nan=False),flush=True)


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--begin",required=True,type=int)
    parser.add_argument("--stop",required=True,type=int)
    a=parser.parse_args()
    trial(a.folder,a.begin,a.stop)
