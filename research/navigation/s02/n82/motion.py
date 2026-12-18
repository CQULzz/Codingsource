"""Scout motion geometry. Coordinates in m and radians; (x,y,h,g) chart is local to the paid root."""
import math as m
from functools import lru_cache
from ..n39 import terrain as T
from .source82 import scalar,integer
from ..n71.connect import turns
from ..n70.board import next_state
S=T.S;TICK=100_000_000
need=T.need
def angle(a):return m.remainder(a,m.tau)
def yawbin(a):return m.floor(angle(a)*4/m.pi+.5)%8
def pose(p,goal=False):
    return (type(p) in (list,tuple) and len(p)==4 and all(scalar(x) for x in p[:2])
            and (goal and p[2] is None or scalar(p[2])) and
            (goal and p[3] is None or integer(p[3]) and p[3] in (-1,0,1)))
def hits(p,g):
    return (m.dist(p[:2],g[:2])<=1e-9 and (g[2] is None or abs(angle(p[2]-g[2]))<=1e-10)
            and (g[3] is None or p[3]==g[3]))
def advance(p,cmd):
    x,y,a,g=p;d,w=cmd
    return x+d*m.cos(a),y+d*m.sin(a),angle(a+w),1 if d>0 else -1 if d<0 else g
def time_ns(cmd):
    d,w=cmd
    need(all(scalar(v) for v in cmd) and bool(d)!=bool(w) and abs(w)<=m.tau,'pure nonzero motion')
    ns=round((abs(d)+abs(w)*2/m.pi)*1e9)
    need(ns>0,'sub-nanosecond action')
    return ns
def name(cmd):
    d,w=cmd
    return 'F' if d>0 else 'R' if d<0 else '+' if w>0 else '-'
def rotations(a,b):
    if b is None:return ((),)
    d=angle(b-a)
    if not d or abs(d)<1e-14:return ((),)
    # Never authorize the long way solely because the short way passed.
    return (((0.,d),),((0.,d-m.copysign(m.tau,d)),))
def direct(start,goal):
    """Pure turn / translation / turn, both gears and both orientations of pivots."""
    x,y,a,g=start;i,j,b,want=goal
    if (x,y)==(i,j):
        if want is None or g==want:
            yield from rotations(a,b)
        return
    course=m.atan2(j-y,i-x);dist=m.hypot(j-y,i-x)
    for g in (1,-1):
        if want is not None and want!=g:continue
        h=angle(course+(m.pi if g<0 else 0))
        for head in rotations(a,h):
            for tail in rotations(h,b):
                yield head+((g*dist,0.),)+tail

def tile(x,y,origin):
    return m.floor((x-origin[0])/S+.5),m.floor((y-origin[1])/S+.5)
def phase(x,y,i,j,origin):
    return x-(origin[0]+i*S),y-(origin[1]+j*S)
def chart_atoms(u,word):
    for c in word:
        yield T.signed(u[2],c)
        u=next_state(u,c)

def _bins(a,w):
    l,r=sorted((angle(a),angle(a)+w))
    # Include intermediate bins even for long rotations. Exact boundaries belong to the upper bin.
    return {k%8 for k in range(m.floor(l*4/m.pi+.5),m.floor(r*4/m.pi+.5)+1)}|{yawbin(a),yawbin(a+w)}
def geometry(origin,p,cmd):
    """Literal continuous trace. The body is a closed conservative superset at every instant."""
    x,y,h,_=p;d,a=cmd
    body=set();keys=set()
    def add(i,j,px,py,t,bx,by):
        body.update((i+u,j+v) for u,v in T._rect(px,py,t,bx,by))
    def read(i,j,k,z):
        f,g=T.OFF[k];keys.add((i+f,j+g,k,z))
    def stop(x,y,h):
        i,j=tile(x,y,origin);u,v=phase(x,y,i,j,origin)
        add(i,j,u,v,h,T.A,T.B)
    stop(x,y,h)
    i,j=tile(x,y,origin);px,py=phase(x,y,i,j,origin)
    if a:
        n=max(12,m.ceil(abs(a)/(m.atan2(1,2)/12)-1e-12))
        step=a/n;pad=2*m.hypot(T.A,T.B)*m.sin(abs(step)/4)+1e-12
        for t in range(n):add(i,j,px,py,h+(t+.5)*step,T.A+pad,T.B+pad)
        for u,v in T.supercover(px,py,0.,0.):
            for k in _bins(h,a):read(i+u,j+v,k,65)
    if d:
        dx,dy=d*m.cos(h),d*m.sin(h);n=max(1,m.ceil(abs(d)/(.08)))
        for l in range(n):
            sx=x+dx*l/n;sy=y+dy*l/n
            i,j=tile(sx,sy,origin);u,v=phase(sx,sy,i,j,origin)
            add(i,j,u+dx/(2*n),v+dy/(2*n),h,T.A+abs(d)/(2*n),T.B)
            for f,g in T.supercover(u,v,dx/n,dy/n):read(i+f,j+g,yawbin(h),50)
    q=advance(p,cmd)
    if a or d:stop(*q[:3])
    return body,keys

def evaluate(page,now,body,keys):
    missing=None
    for q in body:
        why=page.supply(q)
        if why=='wall':return (why,q),None,()
        if why!='pass' and missing is None:missing=(why,q)
    if missing:return missing,None,()
    margin=1.;wanted=[];reason=None
    for key in sorted(keys):
        why,z=page.read(key,now)
        if why in ('low','front_wall'):return (why,key,z),None,()
        if why!='pass':
            if reason is None:reason=(why,key)
            if why in ('unscored','unrequested','missing_score','unpublished','unresolved'):wanted.append(key)
        else:margin=min(margin,z-key[3]/100)
    return reason,(margin if reason is None else None),tuple(wanted)
def play(page,now,start,actions,*,detail=False):
    """Root replay from physical floats, with no lattice or previous success authorization."""
    s=start;dt=0;trace=[];foot=set();read=set();margin=1.
    if not actions:
        body,keys=geometry(page.origin,s,(0.,0.))
        bad,_,req=evaluate(page,now,body,keys)
        if bad:return dict(ok=False,reason=bad[0],at=s,index=0,detail=bad,requested=req)
        foot.update(body)
    for ii,cmd in enumerate(actions):
        dur=time_ns(cmd)
        need(abs(cmd[0])<=16.,'segment longer than local window')
        body,keys=geometry(page.origin,s,cmd)
        bad,gap,req=evaluate(page,now,body,keys)
        if bad:return dict(ok=False,reason=bad[0],at=s,index=ii,detail=bad,requested=req)
        u=advance(s,cmd);margin=min(margin,gap)
        if detail:
            trace.append(dict(cmd=name(cmd),ds_m=cmd[0],dyaw_rad=cmd[1],start=s,end=u,
                        dt_ns=dur,start_ns=dt,end_ns=dt+dur,margin=gap,keys=sorted(keys)))
            foot.update(body);read.update(keys)
        s=u;dt+=dur
    return dict(ok=True,end=s,cost_ns=dt,margin=margin,primitives=trace,keys=sorted(read),body=sorted(foot))

