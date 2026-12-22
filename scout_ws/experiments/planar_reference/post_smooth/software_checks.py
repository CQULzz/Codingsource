"""Numerical software properties only. These scalar arrays are not observations or HT scores."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):
    os.environ[key] = '1'
import math
from fractions import Fraction
import json
import numpy as np
from planar import WIDTH, closed_clearance
from sight import as_atom, simplify, stencil, unit_cost, scaled


def intersections(dx,dy):
    # Fractional slab clipping on closed cells, independent of the step stencils.
    out = {}
    for i in range(min(0,dx)-1,max(0,dx)+2):
        for j in range(min(0,dy)-1,max(0,dy)+2):
            lo, hi = Fraction(0), Fraction(1)
            for q,c in [(dx,i),(dy,j)]:
                if q:
                    left,right = sorted([Fraction(2*c-1,2*q),Fraction(2*c+1,2*q)])
                    lo,hi = max(lo,left), min(hi,right)
                elif c:
                    lo = Fraction(2)
            if lo<=hi:
                out[i,j] = float(hi-lo)
    return out


def main():
    assert WIDTH == .37
    eps = np.array([np.nextafter(WIDTH,0.), WIDTH, np.nextafter(WIDTH,1.)])
    assert (eps <= WIDTH).tolist() == [True,True,False]
    close = []
    for i,j in [(7,7),(6,8)]:
        a=np.ones((39,39),bool)
        a[19+j,19+i]=False
        d=closed_clearance(a)[19,19]
        assert abs(d-.04*math.hypot(i-.5,j-.5)) < 1.e-15
        close.append(float(d))
    assert close[0] < .37 < close[1]
    assert closed_clearance(np.ones((1,1),bool))[0,0] == .02
    directions, tests = 0,0
    for i in range(-2,3):
        for j in range(-2,3):
            if math.gcd(abs(i),abs(j)) != 1:
                continue
            directions += 1
            expected = intersections(i,j)
            assert expected == {(x,y):t for x,y,t in stencil(i,j)}
            assert sum(expected.values()) == 1.
            assert as_atom((0,0),(i*7,j*7)) == (i,j,7)
            cost = np.ones((7,7),float)
            req = dict(grid_reads=0)
            price = unit_cost(cost,(-3,-3),(0,0),i,j,req)
            assert price == .04*math.hypot(i,j)
            scaled(price)
            for x,y in expected:
                cost[y+3,x+3] = np.inf
                assert unit_cost(cost,(-3,-3),(0,0),i,j,req) is None
                cost[y+3,x+3] = 1.
                tests += 1
    assert directions == 16 and as_atom((0,0),(3,1)) is None
    assert simplify(np.ones((3,3)),(0,0),((1,1),),True)[0] == ((1,1),)
    print(json.dumps(dict(unit_cost_directions=directions, closed_contact_exclusions=tests,
                          clearance_tests_m=close, threshold=.37,
                          threshold_comparator_below_equal_above=[True,True,False],
                          exact_equal_in_real_lattice=False, outer_edge_m=.02),indent=2))


if __name__ == '__main__':
    main()
