"""Scout motion geometry. Coordinates in m and radians; (x,y,h,g) chart is local to the paid root."""
import math as m
from functools import lru_cache
from ..n39 import terrain as T
from .source82 import scalar,integer
from ..n71.connect import turns
from ..n70.board import next_state
S=T.S;TICK=100_000_000
need=T.need
READER_REVISION='N100/1.world-closed'

# This is a spatial allowance in metres, never a parameter tolerance.
_SPACE_DEN = 1 << 26

def _domain100(x,y,h,d,w):
    need(S == .04 and all(scalar(v) for v in (x,y,h,d,w))
         and max(abs(x),abs(y)) <= 4096 and abs(h) <= 32
         and abs(d) <= 16 and abs(w) <= m.tau and not (d and w),
         'N100: unsupported numeric domain')

def _product100(a,b,q):
    p=tuple(i*j for i in a for j in b)
    return min(p)//q, -((-max(p))//q)

@lru_cache(maxsize=256)
def _trig100(h):
    """Check actual library values against outward intervals, no libm ULP premise."""
    # Direct Taylor intervals at h/64 with exact integer outward rounding.
    q=1<<96
    u,v=h.as_integer_ratio()
    term=(q,q)
    sums=[[q,q],[0,0]]  # cosine, sine
    for j in range(1,21):
        term=_product100(term,(u,u),64*v*j)
        row=sums[j&1]
        a,b=term if j%4<2 else (-term[1],-term[0])
        row[0]+=a
        row[1]+=b
    denom=(1<<21)*m.factorial(21)
    rem=(q+denom-1)//denom
    c,s=((lo-rem,hi+rem) for lo,hi in sums)
    for _ in range(6):
        aa=_product100(c,c,q)
        bb=_product100(s,s,q)
        ab=_product100(c,s,q)
        c,s=(aa[0]-bb[1],aa[1]-bb[0]),(2*ab[0],2*ab[1])
    pair=m.cos(h),m.sin(h)
    for f,span in zip(pair,(c,s)):
        a,b=f.as_integer_ratio()
        need(all((abs(a*q-b*z)<<43) <= b*q for z in span),
             'N100: trigonometric enclosure not certified')
    return pair

def _cover100(x,y,dx,dy,count):
    """SAT on exact subsegments of one world chord. Axial overlaps via ranges."""
    # All denominators are powers of two. Work in exact units of 1/(q*count)
    # cells on the rational 1/25 m grid. No tile, residual or rounded endpoint.
    ratios=tuple(t.as_integer_ratio() for t in (x,y,dx,dy))
    q=max(_SPACE_DEN,*(b for a,b in ratios))
    x0,y0,vx,vy=(25*a*(q//b) for a,b in ratios)
    scale=q*count
    half=scale//2+25*(scale//_SPACE_DEN)
    rhs=half*(abs(vx)+abs(vy))
    cells=set()
    for part in range(count):
        ax=x0*count+vx*part
        ay=y0*count+vy*part
        bx,by=ax+vx,ay+vy
        i0=-((half-min(ax,bx))//scale)
        j0=-((half-min(ay,by))//scale)
        i1=(max(ax,bx)+half)//scale
        j1=(max(ay,by)+half)//scale
        for i in range(i0,i1+1):
            for j in range(j0,j1+1):
                if abs((i*scale-ax)*vy-(j*scale-ay)*vx) <= rhs:
                    cells.add((i,j))
    return cells

def world_cells100(x,y,h,d):
    """Absolute closed centre cells before the N99 union. Zero d is a pivot."""
    _domain100(x,y,h,d,0.)
    if not d:
        return _cover100(x,y,0.,0.,1)
    c,s=_trig100(h)
    return _cover100(x,y,d*c,d*s,max(1,m.ceil(abs(d)/.08)))

def translation_cells99(px_m,py_m,dx_m,dy_m):
    """One N82 subdivision. Return centre offsets, not front offsets.

    N39 divides the two start residuals by S internally. It interprets
    displacement in cells. Keep the legacy floating-point result too:
    this same piece must never lose an earlier requested reader.
    """
    vx,vy=dx_m/S,dy_m/S
    cells=set(T.supercover(px_m,py_m,vx,vy))
    cells.update(T.supercover(px_m,py_m,dx_m,dy_m))
    return cells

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
    need(type(origin) in (tuple,list) and len(origin)==2
         and all(scalar(z) and z==0 for z in origin),'N100: noncanonical origin')
    _domain100(x,y,h,d,a)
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
        bins=_bins(h,a)
        for u,v in T.supercover(px,py,0.,0.):
            for k in bins:read(i+u,j+v,k,65)
        for ci,cj in world_cells100(x,y,h,0.):
            for k in bins:read(ci,cj,k,65)
    if d:
        cs,sn=_trig100(h)
        dx,dy=d*cs,d*sn;n=max(1,m.ceil(abs(d)/(.08)))
        for ci,cj in _cover100(x,y,dx,dy,n):read(ci,cj,yawbin(h),50)
        for l in range(n):
            sx=x+dx*l/n;sy=y+dy*l/n
            i,j=tile(sx,sy,origin);u,v=phase(sx,sy,i,j,origin)
            add(i,j,u+dx/(2*n),v+dy/(2*n),h,T.A+abs(d)/(2*n),T.B)
            for f,g in translation_cells99(u,v,dx/n,dy/n):read(i+f,j+g,yawbin(h),50)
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

