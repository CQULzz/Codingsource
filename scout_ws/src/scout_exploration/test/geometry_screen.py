"""Price the actual geometric shortlist without loading a map or a later observation."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from itertools import product
import json
from math import dist, pi, hypot, remainder, tau
from pathlib import Path

from receipt_audit import POLICIES, check, complete_lines, controls, decision
from tick_bound import ANGLE, V, MOVE, PIVOT, lower_ticks


def spin(i,j,price):
    """The cheaper of the two simple heading walks, with lexicographic ties."""
    positive=(j-i)%16
    negative=(i-j)%16
    return min((sum(price[(i+d)%16] for d in range(positive)), "+"*positive),
               (sum(price[(i-d-1)%16] for d in range(negative)), "-"*negative))


def primitive_words(u,v,nominal=False):
    """One or two straight runs in either gear plus pivots, as in connect.cluster.

    A more expensive spin that has the same XY path is dominated geometrically.
    This reduction is not valid for a terrain test, so no word is dispatched.
    """
    from scout_navigation.connect import legs
    if nominal:
        rotation=tuple(round(2.e9/pi*abs(remainder(ANGLE[(i+1)%16]-a,tau))) for i,a in enumerate(ANGLE))
        translation=tuple(round(hypot(x,y)*.04*1.e9) for x,y in V)
    else:
        rotation,translation=PIVOT,MOVE
    for shape in legs(u,v):
        for gears in product((1,-1),repeat=len(shape)):
            h=u[2]
            cost,word=0,""
            for (axis,n),sign in zip(shape,gears):
                k=(axis+(8 if sign<0 else 0))%16
                r,w=spin(h,k,rotation)
                word+=w+("F" if sign>0 else "R")*n
                cost+=r+n*translation[k]
                h=k
            r,w=spin(h,v[2],rotation)
            yield cost+r,word+w


def alternatives(m):
    """The same per-frame first legs and ports. Count direct budget certificates."""
    for i,(u,w,margin,n,gain) in enumerate(m["first"]):
        for v in m["ports"]:
            if dist(u[:2],v[:2])<=8:
                continue
            yield i,tuple(u),tuple(v),n,n+lower_ticks(u,v)


def inspect(x):
    from scout_navigation.connect import cluster,quote
    c=x["exploration_choice"]
    a=c["route_audit"]
    m=a["menu"]
    check(not m["bootstrap"] and x["version"]==x["decision_version"],"nonregular decision")
    pairs=[]
    slots=Counter()
    prefix=[]
    for i,u,v,n,lb in alternatives(m):
        offered=[i,list(v)] in m["proposed"]
        slots["considered"]+=1
        if lb>150:
            slots["proved_over"]+=1
        if lb<=150 or offered:
            moving,fast=min(primitive_words(u,v))
            ticks=n+moving+1
            check(lb<=ticks and controls(u,fast)[0][:3]==list(v[:3])
                  and ticks==n+len(controls(u,fast)[1]),"invalid timing bound")
            if ticks<=150:
                slots["in_time_geometric"]+=1
                slots["in_time_unoffered"]+=int(not offered)
        if offered:
            base=min((quote(u,z),z) for z in cluster(u,v))
            check(min(primitive_words(u,v,True))==base,"geometric comparator differed")
            nominal=n+len(controls(u,base[1])[1])
            ranked=next((r for r in a["ordered"] if r[:2]==[i,list(v)]),None)
            check(m["first"][i][-1]>0 and (ranked is not None)==(nominal<=150)
                  and (not ranked or (ranked[4]==base[1] and ranked[2]==nominal)),
                  "failed to reconstruct geometric arm")
            pairs.append(dict(i=i,start=u,goal=v,first_ticks=n,bound=lb,nominal_choice_ticks=nominal,
                              fastest_geometry_ticks=ticks,nominal_word=base[1],fastest_word=fast,
                              over_by_bound=lb>150,restored_geometrically=ticks<=150<nominal))
        for j,(end,word,_,direct_t,gain) in enumerate(m["first"]):
            if end[:3]!=list(v[:3]) or not word.startswith(m["first"][i][1]):
                continue
            suffix=word[len(m["first"][i][1]):]
            check(n+len(controls(u,suffix)[1])==direct_t+1,"split acknowledgement")
            prefix.append(dict(i=i,direct=j,goal=v,union=gain,direct_ticks=direct_t,
                               split_ticks=direct_t+1,offered=offered,suffix=suffix))
    return dict(version=x["version"],menu=a["menu_sha256"],pool=dict(slots),
                offered=pairs,identical_path_split=prefix)


def run(trial):
    trace=trial/POLICIES[1]/"feedback/trajectory.jsonl"
    snapshots=[]
    for r in complete_lines(trace):
        x=r["source_status"]
        if x and x["version"]==x.get("decision_version") and x.get("ok"):
            decision(x,POLICIES[1])
            if not x["bootstrap"]:
                snapshots.append(inspect(x))
    offers=[z for s in snapshots for z in s["offered"]]
    return dict(scope="Only static lattice geometry. No terrain, no additional claims of feasibility or execution.",
                trajectory_sha256=sha256(trace.read_bytes()).hexdigest(),snapshots=snapshots,
                offered=len(offers),over_by_bound=sum(z["over_by_bound"] for z in offers),
                over_nominal_choice=sum(z["nominal_choice_ticks"]>150 for z in offers),
                restored_geometrically=sum(z["restored_geometrically"] for z in offers))


if __name__=="__main__":
    cmd=ArgumentParser(description=__doc__)
    cmd.add_argument("trial",type=Path)
    print(json.dumps(run(cmd.parse_args().trial),allow_nan=False,indent=2))
