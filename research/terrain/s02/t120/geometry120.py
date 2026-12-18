"""Auditable *geometry only*. No map, point packet, grants, simulated hits or HT.
IEEE single-operation reference (finite, RN, default division; not a CUDA execution).
"""
from math import sqrt
from struct import pack,unpack
from ..t119.contract119 import need,float32 as F

S=F(.04)
W=293
STEP=F(S/F(sqrt(2.)))

def vec(x):
    need(len(x)==3,'three axes')
    return tuple(F(v) for v in x)

def sub(x,y):
    return tuple(F(a-b) for a,b in zip(x,y,strict=True))

def norm2(x):
    a,b,c=x
    return F(F(F(a*a)+F(b*b))+F(c*c))

def index(x):
    return min(W-1,max(0,int(F(F(x/S)+146.5))))

def bits(x):
    return unpack('<I',pack('<f',x))[0]

def geometric(p,o,center):
    """Single theoretical segment. Return the domain sampled by emit_rays, not its effects."""
    hit=sub(vec(p),vec(center));origin=sub(vec(o),vec(center))
    v=sub(hit,origin);d2=norm2(v);d=F(sqrt(d2))
    radial=F(sqrt(norm2((hit[0],hit[1],0.))))
    ramp=F(F(max(F(radial-1.),0.)*F(.3))+F(.2))
    noise=F(F(F(.05)*v[2])*v[2])
    eligible=d2>=F(F(.3)*F(.3)) and v[2]<=ramp and v[2]<=1.
    xy=tuple(map(index,hit[:2]))
    inside=eligible and all(0<q<292 for q in xy)
    # No map or score here. Every surviving sample can be an upper-bound
    # event on an unobserved cell. Clearing a valid cell has additional gates.
    events=[]
    if eligible:
        direction=tuple(F(k/d) for k in v)
        prev=None
        for j in range(71):
            s=F((j+1)*STEP)
            if s>=min(d,2.):break
            r=tuple(F(a+F(b*s)) for a,b in zip(origin,direction,strict=True))
            ij=tuple(map(index,r[:2]))
            if prev==ij:continue
            prev=ij
            if all(0<q<292 for q in ij) and norm2(sub(hit,r))>=F(.1):
                events.append((j,ij,r))
    return xy,eligible,inside,d,noise,tuple(events)

def outcome(flag):
    """Per-hit reduction only. No validity, age, visibility or score is implied."""
    need(type(flag) is int and flag in (0,1,11,15,19,23,35,39),'unexpected native flags')
    if not flag:return 'range_or_height'
    if flag==1:return 'guard_or_outside'
    return {8:'accepted',16:'outlier',32:'edge'}[flag&56]
