"""Scout motion geometry. Coordinates in m and radians; (x,y,h,g) chart is local to the paid root."""
import math as m
from functools import lru_cache
import numpy as np
from . import lattice as T
from .lattice import next_state

S=T.S;TICK=100_000_000
need=T.need
def angle(a):return m.remainder(a,m.tau)
def yawbin(a):return m.floor(angle(a)*4/m.pi+.5)%8
def advance(p,cmd):
    x,y,a,g=p;d,w=cmd
    return x+d*m.cos(a),y+d*m.sin(a),angle(a+w),1 if d>0 else -1 if d<0 else g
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


# Same closed cells, arithmetic order and tolerance as lattice._rect.
_AXIS = np.arange(-20, 21, dtype=np.float64) * S


@lru_cache(maxsize=128)
def _rectangles(px, py, heading, a, b, step=0., count=1):
    """Relative cell coordinates only. Accumulate pivots before making tuples."""
    x, y = _AXIS[None, :] - px, _AXIS[:, None] - py
    ax, ay = np.abs(x), np.abs(y)
    q = .5*S
    covered = np.zeros((len(_AXIS), len(_AXIS)), dtype=bool)
    for k in range(count):
        t = heading + (k+.5)*step if step else heading
        u, v = m.cos(t), m.sin(t)
        r = q*(abs(u)+abs(v)) + 1.e-12
        rx = a*abs(u)+b*abs(v)+q+1.e-12
        ry = a*abs(v)+b*abs(u)+q+1.e-12
        covered |= ((ax <= rx) & (ay <= ry) &
                    (np.abs(x*u+y*v) <= a+r) & (np.abs(y*u-x*v) <= b+r))
    j, i = np.nonzero(covered)
    i, j = i-20, j-20
    i.flags.writeable = j.flags.writeable = False
    return i, j


def geometry(origin,p,cmd):
    """Literal continuous trace. The body is a closed conservative superset at every instant."""
    x,y,h,_=p;d,a=cmd
    body=set();keys=set()
    def add(i,j,px,py,t,bx,by,step=0.,count=1):
        u,v=_rectangles(px,py,t,bx,by,step,count)
        body.update(zip((u+i).tolist(), (v+j).tolist()))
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
        add(i,j,px,py,h,T.A+pad,T.B+pad,step,n)
        for u,v in T.supercover(px,py,0.,0.):
            for k in _bins(h,a):read(i+u,j+v,k,65)
    if d:
        dx,dy=d*m.cos(h),d*m.sin(h);n=max(1,m.ceil(abs(d)/(.08)))
        for l in range(n):
            sx=x+dx*l/n;sy=y+dy*l/n
            i,j=tile(sx,sy,origin);u,v=phase(sx,sy,i,j,origin)
            add(i,j,u+dx/(2*n),v+dy/(2*n),h,T.A+abs(d)/(2*n),T.B)
            for f,g in T.supercover(u,v,dx/(n*S),dy/(n*S)):read(i+f,j+g,yawbin(h),50)
    q=advance(p,cmd)
    if a or d:stop(*q[:3])
    return body,keys


def centre(key):
    x,y,k,_=key
    a,b=T.OFF[k]
    return x-a,y-b

@lru_cache(maxsize=80)
def template(h,c):
    """N84.Layer at fixed zero residual. No T72 object needed to compute geometry."""
    p=(0.,0.,T.TH[h],0)
    action=T.signed(h,c) if c!='S' else (0.,0.)
    body,keys=geometry((0.,0.),p,action)
    a,b=T.template((0.,0.),h,c,'front')
    body.update(a);keys.update(b)
    all_cells=body|{key[:2] for key in keys}|{centre(key) for key in keys}
    return tuple(sorted(body)),tuple(sorted(keys)),tuple(sorted(all_cells))



def measured_sweep(a, b):
    """Closed-cell envelope between two measured poses, never a candidate route.

    Exact pure translations / rotations use the planner's motion geometry.
    For combined motion, interpolate centre and shortest yaw with a conservative
    per-interval expansion for translation and rotation. This is an estimate
    between odometry samples, not a ground-truth motion reconstruction.
    """
    if a is None:
        return geometry((0., 0.), (*b, 0), (0., 0.))[0]
    dx, dy, da = b[0]-a[0], b[1]-a[1], angle(b[2]-a[2])
    length = m.hypot(dx, dy)
    if length < 1e-9:
        return geometry((0., 0.), (*a, 0), (0., da))[0]
    ds = dx*m.cos(a[2]) + dy*m.sin(a[2])
    if abs(da) < 1e-9 and abs(length-abs(ds)) < 1e-10:
        return geometry((0., 0.), (*a, 0), (ds, 0.))[0]
    n = max(1, m.ceil(length/.04), m.ceil(abs(da)/.04))
    pad = .5*length/n + 2*m.hypot(T.A, T.B)*m.sin(abs(da)/(4*n)) + 1.e-10
    cells = set()
    for j in range(n):
        ratio = (j+.5)/n
        x, y, h = a[0]+dx*ratio, a[1]+dy*ratio, a[2]+da*ratio
        i, k = tile(x, y, (0., 0.))
        u, v = _rectangles(x-i*S, y-k*S, h, T.A+pad, T.B+pad)
        cells.update(zip((u+i).tolist(), (v+k).tolist()))
    return cells
