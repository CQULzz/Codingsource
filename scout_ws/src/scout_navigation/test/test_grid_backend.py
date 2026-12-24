"""Exact grid processing across seams. No ROS nodes, files or vehicle commands."""
from collections import defaultdict
from types import SimpleNamespace

import numpy as np
import pytest

from scout_navigation import grid_backend as backend, storage
from scout_navigation.terrain import Layer, _spans
from scout_navigation.roadmap import tile

native = pytest.mark.skipif(backend.ops is None, reason='optional Scout grid extension not built')


def rank_reference(a, tx, ty):
    groups = defaultdict(list)
    active = a[16:-16, 16:-16].copy()
    clear = np.zeros(active.shape, dtype=np.int8)
    for r in range(1, 17):
        active &= a[16-r:144-r, 16:-16] & a[16+r:144+r, 16:-16]
        active &= a[16:-16, 16-r:144-r] & a[16:-16, 16+r:144+r]
        if r >= 9:
            clear[active] = r
    for row, col in zip(*np.nonzero(clear)):
        x, y = tx*128+int(col), ty*128+int(row)
        i, j = tile(x, y)
        groups[i, j].append((-int(clear[row, col]), (x-i*24)**2+(y-j*24)**2, x, y))
    return [(key, entry) for key in sorted(groups) for entry in sorted(groups[key])[:6]]


@native
@pytest.mark.parametrize('tx,ty', [(-3, -2), (-2, -1), (-1, 0), (0, 1), (1, 2), (2, 3)])
def test_rank(tx, ty):
    rng = np.random.default_rng(1563)
    for rate in (0., .94, .98, 1.):
        a = rng.random((160, 160)) < rate
        assert backend.ops.rank_tile(a, tx, ty) == rank_reference(a, tx, ty)


@native
@pytest.mark.parametrize('transpose', [True, False])
def test_flanked(transpose):
    rng = np.random.default_rng(129)
    tiles = {}
    for i in (-2, -1, 0):
        for j in (-1, 0, 1):
            measured = rng.random((128, 128)) < .94
            tiles[i, j] = dict(direct=measured, veto=(~measured & (rng.random(measured.shape) < .8)))
    # Bounded 19, 31 and 32 cell runs crossing a negative tile seam.
    for row, length in enumerate((18, 19, 31, 32)):
        for t in range(-6, length-3):
            x, y = ((row, t) if transpose else (t, row))
            d = tiles[x//128, y//128]
            d['direct'][y % 128, x % 128] = -5 <= t < length-5
            d['veto'][y % 128, x % 128] = t in (-6, length-5)
    veto = storage.Cells(tiles, 'veto')
    intervals = storage.intervals(storage.runs(tiles, 'direct', transpose))
    point = (lambda u, a: (u, a)) if transpose else (lambda u, a: (a, u))
    expected = [(u, l, r) for u, l, r in intervals if 19 <= r-l+1 < 32
                and point(u, l-1) in veto and point(u, r+1) in veto]
    actual = []
    for ij in tiles:
        direct, blocked = (storage.apron(tiles, ij, k, 32) for k in ('direct', 'veto'))
        actual.extend(backend.ops.flanked(direct, blocked, *ij, transpose, 19, 32))
    assert sorted(actual) == sorted(expected)
    assert (1, -5, 13) in actual and (2, -5, 25) in actual
    assert (0, -5, 12) not in actual and (3, -5, 26) not in actual


@native
@pytest.mark.parametrize('group', [tuple(range(16)), (0, 8), (4, 12)])
def test_stops_first_failure_and_current_veto(group):
    rng = np.random.default_rng(470)
    for x, y in [(-129, -128), (0, 0), (-1, -1), (127, 127), (-256, 255)]:
        for rate in (.0, .03, .995, 1.):
            support = rng.random((192, 192)) < rate
            veto = rng.random(support.shape) < .5
            expected = []
            for h in group:
                failure = None
                for j, a, b in _spans(h, 'S'):
                    for i in range(a, b+1):
                        at = 32+y % 128+j, 32+x % 128+i
                        if not support[at]:
                            failure = ('obstacle' if veto[at] else 'unknown', (x+i, y+j), -1.)
                            break
                    if failure:
                        break
                expected.append(failure)
            got = backend.ops.stop_checks(support, veto, x, y, backend._encode(group))
            assert got == tuple(expected)


@native
def test_checked_bounds():
    a = np.ones((192, 192), dtype=bool)
    for bad in [b'', b'\x01', b'\x02\x00', bytes([2, 1, 32, 5, 4, 1, 32, 32, 32]),
                bytes([2, 1, 65, 0, 0, 1, 32, 32, 32]), backend._encode((4, 12))+b'\0']:
        with pytest.raises(ValueError):
            backend.ops.stop_checks(a, a, 0, 0, bad)
    with pytest.raises(ValueError):
        backend.ops.stop_checks(a, a[:-1], 0, 0, backend._encode((0, 8)))
    with pytest.raises(ValueError):
        backend.ops.flanked(a, a, 0, 0, False, 19, 33)
    with pytest.raises(ValueError):
        backend.ops.rank_tile(a, 0, 0)
    with pytest.raises(ValueError):
        backend.ops.rank_tile(a[:160].copy().ravel()[:160**2], 2**40+1, 0)


@native
@pytest.mark.parametrize('layout', ['C', 'F', 'negative'])
def test_low_scores_order_and_threshold(layout):
    rng = np.random.default_rng(478)
    s = rng.random((8, 241, 241)).astype(np.float32)
    ok = rng.random((241, 241)) > .97
    if layout == 'F':
        s, ok = np.asfortranarray(s), np.asfortranarray(ok)
    if layout == 'negative':
        s, ok = s[:, ::-1, ::-1], ok[::-1, ::-1]
    cut = np.float32(.65)
    s[0, 0, :5] = [-0., 0., np.nextafter(cut, np.float32(0.)), cut,
                    np.nextafter(cut, np.float32(1.))]
    ok[0, :5] = True
    base = {(-128, 128, 0): 0., (-128, 127, 0): -0.}
    actual = base.copy()
    for x in (-128, -129):
        for k, i, j in zip(*np.nonzero((s < .65) & ok[None])):
            q = (x-int(i), 128-int(j), int(k))
            base[q] = min(float(s[k, i, j]), base.get(q, 1.))
        backend.ops.merge_low(actual, x, 128, s, ok)
        assert list(actual) == list(base)
        assert np.array(list(actual.values())).tobytes() == np.array(list(base.values())).tobytes()
    with pytest.raises(ValueError):
        backend.ops.merge_low({}, 0, 0, s.astype(np.float64), ok)
    with pytest.raises(ValueError):
        backend.ops.merge_low({}, 0, 0, s, ok[:-1])
    with pytest.raises(TypeError):
        backend.ops.merge_low({(0, 0, 0): object()}, 0, 0, s, ok)


def test_metered_layer_always_uses_python():
    m = SimpleNamespace(version=1, tiles={}, prior=set(), direct=set())
    m.layer = Layer(m)
    m.layer.charge = lambda: None
    assert backend.batch_for(m.layer) is None


@native
def test_geometry_reuse_neighbor_evidence_and_direction_changes():
    """A single witness lies on the other side of the negative x seam."""
    from scout_navigation.terrain import Mission

    root = (-128, 0, 0, 1)
    m = Mission('seam', root)
    p = dict(xy=(-128*.04, 0., .04), h=np.zeros((241, 241), np.float32),
             s=np.ones((8, 241, 241), np.float32))
    for key in ('me', 'ph', 'v', 'fresh'):
        p[key] = np.ones((241, 241), bool)
    p['ob'] = np.zeros((241, 241), bool)
    previous = {}
    witness = 121, 120

    def check(old=None, same=None):
        p['ns'] = m.version+1
        m.ingest_ht(p, task=m.task, parent=m.version, root=root)
        batch = backend.batch_for(m.layer, old)
        if same is not None:
            assert (batch.tiles[-1, 0] is old[-1, 0]) == same
        got = batch.heads(root[:2])
        reference = Layer(m)
        want = tuple(h for h in range(16) if reference.ok((*root[:2], h))
                     and any(reference.ok((*root[:2], h), c) for c in 'FR+-'))
        assert got == want and list(m.layer.cache.items()) == list(reference.cache.items())
        return batch, got

    for key in ('me', 'ph', 'v', 'fresh'):
        p[key][witness] = False
    first, got = check(previous)
    assert not got and m.layer.why(root, 'S') == ('unknown', (-129, 0))
    second, got = check(first.tiles, True)
    assert not got and second.tiles[-1, 0].denied
    with pytest.raises(ValueError, match='superseded'):
        first.heads(root[:2])
    p['ob'][witness] = True
    third, got = check(second.tiles, False)
    assert not got and m.layer.why(root, 'S') == ('obstacle', (-129, 0))
    p['ob'][witness] = False
    for key in ('me', 'ph', 'v', 'fresh'):
        p[key][witness] = True
    fourth, got = check(third.tiles, False)
    assert len(got) == 16
    p['s'].fill(.49)
    _, got = check(fourth.tiles, True)
    assert not got and m.layer.why(root, 'F')[0] == 'direction'


def test_layer_alias_does_not_retain_old_action_caches():
    from copy import copy
    import weakref

    m = SimpleNamespace(version=1, tiles={}, prior=set(), direct=set())
    layer = Layer(m)
    assert layer.map is layer
    probe = copy(layer)
    assert probe.map is probe
    other = object()
    probe.map = other
    assert probe.map is other
    probe.map = probe
    assert probe.map is probe
    old = weakref.ref(layer)
    del layer
    assert old() is None


@native
@pytest.mark.parametrize('nplanes', [2, 3])
def test_subtile_reuse_never_crosses_a_changed_bit(nplanes):
    # Every block of a negative tile has one failed stop at its outer edge.
    # A change in a neighboring tile can alter that stop's first missing cell.
    planes = np.zeros((nplanes, 192, 192), bool)

    def tile_state():
        return backend._Tile(np.packbits(planes).tobytes())

    old = tile_state()
    old.ranked = ['stale']
    old.runs = {'test': ['stale']}
    for i in range(8):
        for j in range(8):
            old.denied[((i*16-128, j*16-113), (0, 8))] = {(i, j): 'denied'}
    for k in range(nplanes):
        for row, col in ((0, 0), (16, 16), (31, 31), (32, 32), (63, 81),
                         (105, 88), (159, 159), (160, 160), (175, 175), (191, 191)):
            planes[k, row, col] = True
            current = tile_state()
            current.retain_denials(old)
            assert current.ranked is None and not current.runs
            for key, result in old.denied.items():
                x, y = key[0]
                altered = (abs(col//16-2-(x % 128)//16) <= 1 and
                           abs(row//16-2-(y % 128)//16) <= 1)
                assert (key in current.denied) == (not altered)
                if not altered:
                    assert current.denied[key] is result
            planes[k, row, col] = False
