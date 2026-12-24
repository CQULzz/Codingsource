"""Equivalence checks for navigation data structures, not driving experiments."""
from math import atan2, ceil, hypot, pi, sin
from random import Random

import numpy as np
import pytest

from scout_navigation import lattice as T, storage
from scout_navigation.connect import _priced_cluster, cluster, quote
from scout_navigation.motion import _rectangles, geometry, template
from scout_navigation.terrain import _footprint, _first_missing, _spans


def test_all_masks_first_missing_and_seams():
    rng = np.random.default_rng(142)
    size = storage.SIZE
    tiles = {(i, j): {"direct": rng.random((size, size)) > .013}
             for i in (-2, -1, 0) for j in (-2, -1, 0) if (i, j) != (0, -1)}
    direct = storage.Cells(tiles, "direct")
    packed = storage.SupportBits(tiles, "direct")
    for h in range(16):
        for c in T.CMDS + "S":
            mask, spans = _footprint(h, c)
            points = [(x, j) for j, a, b in _spans(h, c) for x in range(a, b+1)]
            assert set(points) == set(template(h, c)[2])
            assert mask.bit_count() == len(points)
            for x, y in [(-128, -129), (-129, -128), (-1, 0), (0, 0), (127, 127),
                         (-50, -55), (1, -1), (-256, -256), (1000, -999)]:
                missing = packed.missing(np.int64(x), np.int64(y)) & mask
                expected = [(i, j) for i, j in points if (x+i, y+j) not in direct]
                assert missing.bit_count() == len(expected)
                if expected:
                    assert _first_missing(missing, spans) == expected[0]
    with pytest.raises(TypeError):
        packed.missing(.5, 0)


def test_complete_support_and_new_version():
    size = storage.SIZE
    tiles = {(i, j): {"direct": np.ones((size, size), dtype=bool)}
             for i in (-1, 0) for j in (-1, 0)}
    bits = storage.SupportBits(tiles, "direct")
    assert bits.missing(0, 0) & _footprint(0, "S")[0] == 0
    tiles[-1, 0]["direct"][1, -1] = False
    fresh = storage.SupportBits(tiles, "direct")
    mask, spans = _footprint(0, "S")
    assert _first_missing(fresh.missing(0, 0) & mask, spans) == (-1, 1)


@pytest.mark.parametrize("transpose", [False, True])
def test_short_runs_must_merge_before_width_filter(transpose):
    rng = np.random.default_rng(187)
    size = storage.SIZE
    tiles = {(i, j): {"direct": rng.random((size, size)) > .09}
             for i in range(-2, 2) for j in range(-2, 2)}
    # Each half is too short alone. The 19-cell union fits the requested band.
    for i in (-1, 0):
        tile = tiles[(0, i) if transpose else (i, 0)]["direct"]
        a = tile.T if transpose else tile
        a[0, :] = False
        a[0, slice(-9, None) if i == -1 else slice(0, 10)] = True

    def selected(width):
        runs = storage.runs(tiles, "direct", transpose, width=width)
        return sorted((y, a, b) for y, a, b in storage.intervals(runs) if 19 <= b-a+1 < 32)

    result = selected((19, 32))
    assert (0, -9, 9) in result
    assert result == selected(None)


def test_pivots_and_subcell_boundaries_against_scalar_rectangles():
    rng = Random(410)
    cases = [(x, -x, h, turn) for x in (-.02, 0., .02) for h in T.TH
             for turn in (0., .12, -.12)]
    cases.extend((rng.uniform(-.06, .06), rng.uniform(-.06, .06),
                  rng.uniform(-pi, pi), rng.uniform(-pi, pi)) for _ in range(32))
    for x, y, h, turn in cases:
        n = max(12, ceil(abs(turn)/(atan2(1, 2)/12)-1.e-12)) if turn else 1
        step = turn/n
        pad = 2*hypot(T.A, T.B)*sin(abs(step)/4)+1.e-12 if turn else 0.
        a, b = T.A+pad, T.B+pad
        want = {q for k in range(n) for q in T._rect(x, y, h+(k+.5)*step, a, b)}
        u, v = _rectangles(x, y, h, a, b, step, n)
        assert set(zip(u.tolist(), v.tolist())) == want
    p = (0., 0., 0., 1)
    old, _ = geometry((0., 0.), p, (0., .12))
    old.clear()
    assert geometry((0., 0.), p, (0., .12))[0]


def test_integer_prices_match_every_atom():
    for h in range(16):
        s = (-128, 127, h, 1)
        for target in [(-128, 127, (h+9)%16, None), (-122, 130, 5, -1),
                       (-129, 127, 3, 1), (-118, 105, 15, None)]:
            options = _priced_cluster(s, target)
            assert cluster(s, target) == {w: k for w, (_, k) in options.items()}
            for word, (ns, _) in options.items():
                assert ns == quote(s, word)
