"""Additional observation proposals from previously swept vehicle footprint.

Only the aligned, planar simulation calibration is used here. Individual beams
on the spinning head start within the physical ring around the scanner axis.
The measured base trajectory does not become a planned coverage trajectory.
"""
from collections import Counter
from math import cos, dist, sin, ceil

from . import lattice as T
from .connect import quote, turns
from .explore import frontier
from .motion import angle
from .storage import SIZE
from .terrain import world

AXIS_X=.1725
BEAM_RADIUS=.03498


def axis(p):
    return p[0]+AXIS_X*cos(p[2]),p[1]+AXIS_X*sin(p[2])


def address(p):
    return tuple(round(a/T.S) for a in axis(p))


def history(trajectory):
    """Swept disk of ray origins using measured substeps and shortest yaw arcs."""
    previous=None
    for p in trajectory:
        if previous is None:
            yield axis(p)
        else:
            yaw=angle(p[2]-previous[2])
            n=max(1,ceil((dist(previous[:2],p[:2])+abs(yaw)*AXIS_X)/(.5*T.S)))
            for j in range(1,n+1):
                t=j/n
                yield axis((previous[0]+t*(p[0]-previous[0]),previous[1]+t*(p[1]-previous[1]),
                            previous[2]+t*yaw))
        previous=p


def shifts(start,port,cost_cap=3000000000):
    """Short, single-offset connections between parallel lines.

    Split the longitudinal distance before and after a lateral shift. A short
    retreat may be required before the pivot. Every nonzero word gets a
    forward and reverse motion check; its cost is never the clearance proxy.
    """
    x,y,h=port
    dx,dy=x-start[0],y-start[1]
    a,b=T.V[h]
    head=min(turns(start[2],h),key=lambda w:quote(start,w))
    w0=quote(start,head)
    for delta in (-1,1):
        j=(h+delta)%16
        p,q=T.V[j]
        det=a*q-b*p
        n,r=divmod(dx*q-dy*p,det)
        m,t=divmod(a*dy-b*dx,det)
        if r or t or not m:
            continue
        pivot="+" if delta>0 else "-"
        side=pivot+("F" if m>0 else "R")*abs(m)+T.invert(pivot)
        fixed=w0+quote((0,0,h),side)
        limit=(cost_cap-fixed)//T.ns(h,"F")
        if limit<abs(n):
            continue
        def run(count):
            return ("F" if count>0 else "R")*abs(count)
        for k in sorted(range(-limit,limit+1),key=lambda k:(abs(k)+abs(n-k),abs(k),k)):
            if n==k or abs(k)+abs(n-k)>limit:
                continue
            yield fixed+(abs(k)+abs(n-k))*T.ns(h,"F"),head+run(k)+side+run(n-k)


def eligible(m,target,trajectory,attempted):
    """Predict only new first unknown cells, in 360 degrees at the scanner axis."""
    layer=m.layer
    start=m.root
    here=frontier(m,address(trajectory[-1]))
    history_points=list(history(trajectory))
    recent={address(p) for p in trajectory}
    # Do not reward a turn at an already visited base centre.
    old_base={tuple(round(z/T.S) for z in p[:2]) for p in trajectory}
    ports=[]
    stats=Counter()
    for (i,j),tile in m.tiles.items():
        ys,xs=(tile["direct"] & ~tile["undriven"]).nonzero()
        for x,y in zip((xs+i*SIZE).tolist(),(ys+j*SIZE).tolist()):
            xy=(x,y)
            distance=dist(xy,start[:2])*T.S
            progress=(dist(start[:2],target[:2])-dist(xy,target[:2]))*T.S
            if not (.20<=distance<=1.60 and progress>=.20) or xy in old_base or xy in attempted:
                continue
            for h,(a,b) in enumerate(T.V):
                # Stop at the last valid translation before missing evidence.
                f=(target[0]-x)*a+(target[1]-y)*b
                c="F" if f>0 else "R"
                u=x,y,h
                v=T.step(u,c)
                if dist(v[:2],target[:2])>=dist(xy,target[:2]):
                    continue
                k=T.BIN[h]
                ix,iy=T.OFF[k]
                if (x+ix,y+iy) not in m.scores or (v[0]+ix,v[1]+iy) in m.scores:
                    continue
                stats["raw_boundaries"]+=1
                if not layer.ok(u) or layer.check(u,c)[0]!="no_score":
                    continue
                prev=T.step(u,T.invert(c))
                if not layer.ok(prev,c) or not layer.ok(u,T.invert(c)):
                    continue
                opt=axis(world(u))
                cell=address(world(u))
                if cell in recent:
                    continue
                nearest=min(dist(opt,old) for old in history_points)
                if nearest<=2*BEAM_RADIUS+T.S/2**.5+T.S/4:
                    continue
                new=frontier(m,cell)-here
                if not new:
                    continue
                stats["novel_observation"]+=1
                ports.append(((-progress,-len(new),distance,u),u,c,nearest,sorted(new)))
    return sorted(ports),stats


def propose(m,target,trajectory,attempted,limit=160):
    ports,stats=eligible(m,target,trajectory,attempted)
    start=m.root
    for rank,u,c,nearest,new in ports:
        for price,word in sorted(shifts(start,u)):
            if word[-1]!=c:
                continue
            if stats["cluster_trials"]>=limit:
                break
            stats["cluster_trials"]+=1
            v=start
            for code in word:
                stats["cluster_checks"]+=1
                if not m.layer.ok(v,code):
                    break
                v=T.next_state(v,code)
                if dist(v[:2],start[:2])*T.S>1.6:
                    break
            else:
                assert v[:3]==u
                inverse=T.invert(word)
                back=m.layer.replay(v,inverse,audit=True)
                stats["return_checks"]+=len(inverse)+1 if back["ok"] else back["index"]+1
                if not back["ok"] or back["end"][:3]!=start[:3]:
                    continue
                found=m.layer.replay(start,word,audit=True)
                stats["forward_audit_checks"]+=len(word)+1
                assert found["ok"] and found["ns"]==price and found["end"]==v
                chosen=dict(found,version=m.version,start=start,word=word,waypoints=[start,v],segments=[],
                     stats=dict(astar_pops=0,hybrid_calls=0,connected=0,searches=0,cluster=dict(stats)),
                     probe_proof=dict(version=m.version,root=start,end=v,
                        missing_reader=m.layer.check(u,c)[1],progress_m=-rank[0],return_word=inverse,
                        return_end=back["end"],approach_margin=found["margin"],return_margin=back["margin"],
                        prior_checks=found["prior_checks"]+back["prior_checks"],axis_xy=axis(world(u)),
                        axis_nearest_history_m=nearest,predicted_first_unknown=new,body_previously_swept=True))
                return chosen,stats
    return None,stats
