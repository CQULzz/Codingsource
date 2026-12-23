"""Check the full footprint and directional readers at lattice and continuous joins."""
from itertools import product

import pytest

from scout_navigation import lattice as T
from scout_navigation.engine import swept_cells
from scout_navigation.motion import advance
from scout_navigation.terrain import world


def assert_union(points, word):
    body, gates, whole = set(), set(), set()
    for a, b, command in zip(points, points[1:], word):
        body.update(swept_cells([a, b], command, gates))
    assert swept_cells(points, word, whole) == body
    assert whole == gates
    assert swept_cells(points, word) == body


def test_neighboring_footprints():
    for h, first, second in product(range(16), T.CMDS, T.CMDS):
        a = (127, -129, h)
        b = T.step(a, first)
        c = T.step(b, second)
        assert_union([world(a), world(b), world(c)], first + second)


def test_partial_turn_and_reverse():
    a = (12, -1, 15)
    b = T.step(a, 'R')
    c = T.step(b, '+')
    d = T.step(c, 'R')
    partial = advance((*world(b), -1), (0., .12))[:3]
    points = [world(a), world(b), partial, world(c), world(d), world(c)]
    assert_union(points, 'R++RF')
    assert_union(points[2:], '+RF')
    with pytest.raises(ValueError):
        swept_cells(points, 'R++FF')
