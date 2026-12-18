"""Independent local audit of addresses only, for registered binary32 values.
Not an alternate mapper, ray sensor, scorer or publisher.
"""
from math import floor, isfinite, sqrt
from fractions import Fraction
from ..t119 import contract119 as C
from ..t120.geometry120 import F, bits, vec, sub, norm2, STEP

def axis(x):
    C.need(type(x) is float and isfinite(x) and abs(x)<=65536 and F(x)==x,
           'not a retained world coordinate')
    return floor(25.*x+.5)

def certain(x, radius):
    """A conditional physical guarantee. No input error bound means no such claim."""
    q=axis(x)
    if radius is None:return None
    C.need(type(radius) in (float,int,Fraction) and radius>=0,'uncertainty')
    d=25*Fraction(x)-q
    r=25*Fraction(radius)
    return q if -Fraction(1,2)<=d-r and d+r<Fraction(1,2) else None

def at(world,anchor):
    C.xy(anchor);C.xy(world)
    slot=tuple(w-a+146 for w,a in zip(world,anchor,strict=True))
    if not all(0<=i<=292 for i in slot):return None
    return slot

def carry(slot,delta):
    C.xy(delta)
    if slot is None:return None
    C.need(all(0<=i<=292 for i in C.xy(slot)),'storage')
    return at((slot[0]-146,slot[1]-146),delta)

def back(slot,anchor):
    C.xy(anchor)
    C.need(slot is not None and all(1<=i<=291 for i in C.xy(slot)),'guard/absent')
    return tuple(i-146+a for i,a in zip(slot,anchor,strict=True))

def tensor(slot):
    back(slot,(0,0))
    return tuple(291-i for i in slot)

def readers(q):
    return tuple((*C.xy(q),k,g) for k in range(8) for g in (50,65))

def windows(q,low):
    """Potential 51-square crop readers of one changed tensor address, not inverse raw support."""
    x,y=C.xy(q);a,b=C.xy(low)
    return (range(max(a,x-25),min(a+240,x+25)+1),
            range(max(b,y-25),min(b+240,y+25)+1))

def sample(p,o,j):
    """One RN32 world address, independent of pose/chart. No claim that a write occurred."""
    C.need(type(j) is int and 0<=j<71,'ray slot')
    for w in (*p,*o):axis(w)
    v=sub(vec(p),vec(o));d=F(sqrt(norm2(v)))
    C.need(d>0,'zero line')
    s=F((j+1)*STEP)
    xy=tuple(F(o[i]+F(F(v[i]/d)*s)) for i in range(2))
    return xy,tuple(axis(k) for k in xy)

def candidate(p,o,anchor):
    """Reference for eligible far-from-tie T120 gate cases, no fusion state."""
    C.xy(anchor)
    chart=vec((anchor[0]*.04,anchor[1]*.04,0.))
    x=sub(p,chart);t=sub(o,chart);v=sub(x,t)
    d=F(sqrt(norm2(v)))
    r=F(sqrt(norm2((*x[:2],0.))))
    ramp=F(F(max(F(r-1.),0.)*F(.3))+F(.2))
    if norm2(v)<F(F(.3)*F(.3)) or v[2]>ramp or v[2]>1.:return ()
    result=[];last=None
    for j in range(71):
        s=F((j+1)*STEP)
        if s>=min(2.,d):break
        xy,q=sample(p,o,j)
        ij=at(q,anchor)
        if ij==last:continue
        last=ij
        if ij is None or not all(1<=k<=291 for k in ij):continue
        local=tuple(F(a+F(F(b/d)*s)) for a,b in zip(t,v,strict=True))
        if norm2(sub(x,local))<F(.1):continue
        result.append((j,back(ij,anchor),tuple(map(bits,xy))))
    return tuple(result)
