"""C73. Exact whole-cell eligibility, never a sensor map or a motion authority.
World grid origin is the center of cell (0,0). shape is (rows_y, columns_x).
The caller must bind the initial vehicle center once per task and apply actual vetoes.
"""
from fractions import Fraction
from functools import lru_cache
from math import isfinite, lcm, isqrt
RADIUS_M = 3

def _valid(b):
    if not b:
        raise ValueError('invalid world grid')

def _point(v):
    _valid(type(v) in (list,tuple) and len(v)==2 and
           all(type(k) in (int,float) and isfinite(k) for k in v))
    return tuple(v)

def _pair(a):
    _valid(type(a) in (list,tuple) and len(a)==2 and all(type(k) is int for k in a))
    return tuple(a)

@lru_cache(64)
def _scale(center,cell,origin):
    # Parse the registered decimal coordinates once. Integer squared distances
    # have no outward tolerance, including equality at a tangential corner.
    x0,y0,gx,gy,d = map(lambda z:Fraction(str(z)), (*center,*origin,cell))
    u,v,r = gx-x0,gy-y0,d/2
    unit = lcm(u.denominator,v.denominator,r.denominator)
    return int(unit*u),int(unit*v),int(unit*d),int(unit*r),int(unit*RADIUS_M)

def _grid(center,cell,origin):
    _valid(type(cell) in (int,float) and isfinite(cell) and 0<cell<=1.)
    return _scale(_point(center),cell,_point(origin))

def inside(center,xy,*,cell=0.04,origin=(0.,0.)):
    """Entire closed cell in the fixed disk. Never use a moving window center."""
    i,j = _pair(xy)
    u,v,d,h,r = _grid(center,cell,origin)
    return (abs(u+i*d)+h)**2 + (abs(v+j*d)+h)**2 <= r*r

def zone(center,low,shape,*,cell=0.04,origin=(0.,0.)):
    """Immutable world keys in the current crop. No promotion to direct/evaluated."""
    x,y = _pair(low)
    rows,cols = _pair(shape)
    _valid(rows>0 and cols>0)
    u,v,d,h,r = _grid(center,cell,origin)
    result = set()
    for j in range(max(y,-((r-h+v)//d)),min(y+rows,(r-h-v)//d+1)):
        x2 = r*r - (abs(v+j*d)+h)**2
        if x2<h*h:
            continue
        rx = isqrt(x2)-h
        lo,hi = max(x,-((rx+u)//d)),min(x+cols-1,(rx-u)//d)
        result.update((i,j) for i in range(lo,hi+1))
    return frozenset(result)
