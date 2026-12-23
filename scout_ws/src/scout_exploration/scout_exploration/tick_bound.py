"""Terrain-independent lower bound for a second station in the sealed trial.

Inputs are lattice XY, 16-way body heading and optional gear. The caller
prices the already checked first leg (with ingress and acknowledgement)
separately. No map, speculative motion, receipt or later frame is read.
"""
from functools import lru_cache
from math import atan2, ceil, hypot, remainder, tau


V = ((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
     (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
ANGLE = tuple(atan2(y,x) for x,y in V)
MOVE = tuple(ceil(.04*hypot(x,y)/.06-1.e-9) for x,y in V)
PIVOT = tuple(ceil(abs(remainder(ANGLE[(i+1)%16]-a,tau))/.12-1.e-9)
              for i,a in enumerate(ANGLE))


def _spin(h,k):
    up=sum(PIVOT[(h+j)%16] for j in range((k-h)%16))
    return min(up,sum(PIVOT)-up)


TURN=tuple(tuple(_spin(h,k) for k in range(16)) for h in range(16))


def cross(a,b):
    return a[0]*b[1]-a[1]*b[0]


@lru_cache(maxsize=256)
def _axis_costs(h,k):
    # Headings i and i+8 permit the same translations, with opposite gear.
    # The turn costs must still be evaluated at the actual body headings.
    axes=[]
    for i,a in enumerate(V[:8]):
        one=min(TURN[h][p]+TURN[p][k] for p in (i,i+8))
        axes.append((a,MOVE[i],None,0,0,one))
        for j in range(i+1,8):
            b=V[j]
            both=min(TURN[p][q]+min(TURN[h][p]+TURN[q][k],TURN[h][q]+TURN[p][k])
                     for p in (i,i+8) for q in (j,j+8))
            axes.append((a,MOVE[i],b,MOVE[j],abs(cross(a,b)),both))
    return axes


def lower_ticks(start, goal):
    """Admissible lattice-leg ticks including exactly one arrival ACK.

    For any feasible word retain the set of headings it visits. Relax the
    integer F/R counts to nonnegative reals, with two displacement equalities.
    A minimum-cost basic solution has at most two nonzero counts. Visiting
    those headings cannot cost more than all the turns of the original word.
    Enumerate the two orders and opposite body headings, ignoring terrain and
    gear constraints. Round up once on the total fractional translation cost.
    """
    x,y,h=start[:3]
    u,v,k=goal[:3]
    d=(u-x,v-y)
    if not any(d):
        return TURN[h][k]+1
    best=None
    for a,ca,b,cb,det,rotation in _axis_costs(h,k):
        if b is None:
            if cross(d,a):
                continue
            # A single lattice vector moves max(|dx|,|dy|) cells in exactly
            # that many ticks, including the split tail of a (2,1) atom.
            translation=max(abs(d[0]),abs(d[1]))
        else:
            cost=abs(cross(d,b))*ca+abs(cross(a,d))*cb
            translation=(cost+det-1)//det
        ticks=rotation+translation+1
        if best is None or ticks<best:
            best=ticks
    return best
