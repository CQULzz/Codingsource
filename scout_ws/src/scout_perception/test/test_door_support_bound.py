"""Pure geometry properties. No sensor packet or predicted score is constructed."""
import numpy as np
from door_support_bound import optimistic_far


def test_empty_columns():
    empty = np.empty((0,3))
    row = optimistic_far(empty, empty, (0,0), 0.)
    assert row['min_far'] == 2601 and not row['possible_center'] and row['excluded']


def test_height_and_boundary_are_conservative():
    lo = np.array([[-2., -2., 18.]])
    hi = np.array([[2., 17.11001, 19.]])
    # A very high surface is still included. One more unavailable band of
    # 51 cells crosses the cutoff. Every integer reader is a world address.
    for y,n in [(414,255), (415,306), (421,612)]:
        row = optimistic_far(lo, hi, (0,y), .01)
        assert row['min_far'] == n and row['possible_center']
        assert row['excluded'] == (n > 260)


def test_more_uncertainty_cannot_strengthen_exclusion():
    lo = np.array([[-2., -2., 0.]])
    hi = np.array([[2., 17.11001, 0.]])
    bounds = [optimistic_far(lo,hi,(0,421),eps)['min_far'] for eps in (0.,.01,.03,.1)]
    assert bounds == sorted(bounds,reverse=True)
    assert bounds[0] > bounds[-1]
