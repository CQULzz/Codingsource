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


def full_layer(root, prior=False, dtype=np.float32):
    from scout_navigation.terrain import Mission

    m = Mission('headings', (*root, 0, 1), sim_prior=prior)
    p = dict(ns=1, xy=(root[0]*.04, root[1]*.04, .04), h=np.zeros((241, 241), np.float32),
             s=np.ones((8, 241, 241), dtype), ob=np.zeros((241, 241), bool))
    for key in ('me', 'v', 'ph'):
        p[key] = np.ones((241, 241), bool)
    m.ingest_ht(p, task=m.task, parent=0, root=m.start)
    return m


def compare_heads(m, xy, group, batch=None):
    original = Layer(m)
    original.cache.update(m.layer.cache)
    moves = 'FR+-' if group == tuple(range(16)) else 'FR'
    expected = tuple(h for h in group if original.ok((*xy, h)) and
                     any(original.ok((*xy, h), c) for c in moves))
    batch = batch or backend.batch_for(m.layer)
    assert batch.heads(xy, group) == expected
    assert list(m.layer.cache.items()) == list(original.cache.items())
    assert batch.heads(xy, group) == expected
    assert list(m.layer.cache.items()) == list(original.cache.items())
    return expected


@native
@pytest.mark.parametrize('root', [(-129, -128), (-1, -1), (0, 0), (127, 127), (256, -257)])
@pytest.mark.parametrize('prior', [False, True])
def test_motion_readers_seams_and_cache(root, prior, monkeypatch):
    m = full_layer(root, prior)
    rng = np.random.default_rng(10357)
    # Include values exactly at the FP32 neighbours of both thresholds.
    choices = np.array([0., .49999997, .5, .50000006, .65, .65000004, 1.], np.float32)
    for tile_data in m.tiles.values():
        tile_data['scores'][:] = rng.choice(choices, tile_data['scores'].shape)
        tile_data['scored'] &= rng.random((128, 128)) > .13
    for i in range(8):
        m.low[root[0]+12, root[1]+i, 0] = .31
    # Ingress and previous candidate groups can pre-populate a partial cache.
    m.layer.check((*root, 0), 'R')
    m.layer.check((*root, 8), 'S')
    batch = backend.batch_for(m.layer)
    assert batch.views is not None

    def unexpected(*args, **kwargs):
        pytest.fail('eligible motion used the Python fallback')
    monkeypatch.setattr(m.layer, '_check', unexpected)
    for dx in (-8, -1, 0, 3, 5):
        for dy in (-5, -1, 0, 2):
            xy = root[0]+dx, root[1]+dy
            for group in ((0, 8), (4, 12), tuple(range(16))):
                compare_heads(m, xy, group, batch)


@native
@pytest.mark.parametrize('offset,obstacle', [(13, False), (-13, True)])
def test_translation_support_failure_past_stop(offset, obstacle):
    xy = (-1, -128)
    m = full_layer(xy)
    x, y = xy[0]+offset, xy[1]
    t = m.tiles[x//128, y//128]
    t['direct'][y % 128, x % 128] = False
    t['veto'][y % 128, x % 128] = obstacle
    compare_heads(m, xy, (0, 8))
    h = 0 if offset > 0 else 8
    assert m.layer.check((*xy, h), 'S')[0] == 'ok'
    assert m.layer.check((*xy, h), 'F') == ('obstacle' if obstacle else 'unknown', (x, y), -1.)


@native
@pytest.mark.parametrize('missing', ['reader', 'centre', 'neither'])
def test_unscored_direction_requires_both_prior_locations(missing):
    xy = (-1, -128)
    m = full_layer(xy, prior=True)
    reader = xy[0]+12, xy[1]
    m.tiles[0, -1]['scored'][0, 11] = False
    if missing != 'neither':
        m.prior = m.prior - {reader if missing == 'reader' else xy}
    compare_heads(m, xy, tuple(range(16)))
    assert m.layer.check((*xy, 0), 'F') == (('ok', None, 0.) if missing == 'neither'
                                            else ('no_score', (*reader, 0), -1.))


@native
@pytest.mark.parametrize('kind', ['low_type', 'prior_type', 'float64', 'strided', 'risk', 'pending',
                                   'override', 'custom_scores'])
def test_nonstandard_motion_uses_python(kind, monkeypatch):
    xy = (-1, -1)
    m = full_layer(xy, dtype=np.float64 if kind == 'float64' else np.float32)
    if kind == 'low_type':
        from scout_navigation.low_refresh import Low
        m.low = Low()
    elif kind == 'prior_type':
        m.prior = set()
    elif kind == 'strided':
        tile_data = m.tiles[-1, -1]
        tile_data['scores'] = np.asfortranarray(tile_data['scores'])
    elif kind == 'risk':
        m.risk_keys.add((11, -1, 0, 50))
    elif kind == 'pending':
        m.pending.add((11, -1))
        m.tiles[0, -1]['scored'][127, 11] = False
    elif kind == 'override':
        m.scores.get = m.scores.get
    elif kind == 'custom_scores':
        m.scores = {}

    def unexpected(*args, **kwargs):
        pytest.fail('native motion would bypass the special reader')
    monkeypatch.setattr(backend.ops, 'usable_heads', unexpected)
    compare_heads(m, xy, tuple(range(16)))
    if kind in ('risk', 'pending'):
        assert m.layer.check((*xy, 0), 'F')[0] == ('direction_veto' if kind == 'risk'
                                                    else 'unpaid_score')


@native
def test_motion_bad_arguments_rejected():
    a = np.ones((192, 192), bool)
    option = backend._motions((0, 8))[0]
    code = option[1][0][1]
    mask = np.ones((128, 128), bool)
    scores = np.ones((128, 128, 8), np.float32)

    def run(body, pair=(mask, scores)):
        return backend.ops.usable_heads(a, a, -1, -1, (pair,)*9, {}, frozenset(), {},
                                        (None,), ((0, (('F', body),)),))
    assert run(code) == (0,)
    for bad in (None, b'', bytes([0]), code[:-1], bytes([1, 32, 0, 65])+code[-6:],
                code[:-3]+bytes([99, 32, 32]), code[:-4]+bytes([8, 50, 32, 32])):
        with pytest.raises(ValueError):
            run(bad)
    for pair in ((mask[:-1], scores), (mask, scores.astype(np.float64)), (mask,), (mask, mask)):
        with pytest.raises(ValueError):
            run(code, pair)


@native
@pytest.mark.parametrize('vertical', [True, False])
def test_group_flanked_runs_across_seams_and_keep_check_order(vertical):
    from scout_navigation.roadmap import _passages

    root = (-128, -128)
    m = full_layer(root)
    # Multiple disjoint runs, one crossing a negative tile boundary. Odd
    # negative midpoint sums distinguish floor division from truncation.
    def point(u, v):
        return (v, u) if vertical else (u, v)

    def block(u, v):
        x, y = point(u, v)
        tile_data = m.tiles[x//128, y//128]
        tile_data['direct'][y % 128, x % 128] = False
        tile_data['veto'][y % 128, x % 128] = True

    for u in list(range(-148, -108)) + list(range(-78, -72)):
        for v in (-138, -118):
            block(u, v)
    block(-75, -126)
    block(-165, -128)
    block(-92, -128)
    old = None
    for i in range(3):
        if i == 2:
            block(-129, -128)
        m.layer = Layer(m)
        reference = Layer(m)
        expected = list(_passages(reference))
        batch = backend.batch_for(m.layer, old)
        actual = list(_passages(m.layer, batch=batch))
        assert actual == expected
        assert list(m.layer.cache.items()) == list(reference.cache.items())
        if i < 2:
            assert any(xy == point(-129, -128) for xy, _, _ in actual)
            assert any(t.denied for t in batch.tiles.values())
        old = batch.tiles


@native
def test_invalid_passage_input():
    a = np.ones((192, 192), bool)
    valid = ((0, 0), [(1, 4, 22)], a, {})
    for entries in ((valid, valid), (((0, 0), [(0, -1, -2)], a, {}),),
                    (((0, 0), [], a[:-1], {}),), (((0, 0), [None], a, {}),)):
        with pytest.raises(ValueError):
            backend.ops.passages(entries, False, 16, (0, 8), {}, lambda *_: ())


@native
@pytest.mark.parametrize('prior', [False, True])
def test_complete_support_counts_with_veto_and_expiry(prior, monkeypatch):
    from scout_navigation.engine import support_counts

    m = full_layer((-128, 0), prior)
    rng = np.random.default_rng(811)
    for t in m.tiles.values():
        valid = t['direct']
        valid &= rng.random(valid.shape) < .45
        t['hard'] |= ~valid & (rng.random(valid.shape) < .2)
        t['veto'] |= t['hard'] | (~valid & (rng.random(valid.shape) < .1))
    sweep = {(i, j) for i in range(-260, -5, 2) for j in range(-128, 130, 3)}
    sweep |= {(-1, 2), (-128, -1), (-129, 0), (3**30, 0), (2**63-1, -2**63)}
    m.expired = set(sorted(sweep)[::7])
    assert backend.support_counts(m, sweep) is not None
    for cells in [sweep, set(), {(-129, -1)}, {(-128, -1)}, {(0, 0)}]:
        actual = support_counts(m, cells, 'swept_')
        with monkeypatch.context() as patched:
            patched.setattr(backend, 'ops', None)
            expected = support_counts(m, cells, 'swept_')
        assert actual == expected
    assert backend.support_counts(m, {(np.int64(-129), -1)}) is None
    assert backend.support_counts(m, {(2**80, -1)}) is None
    assert backend.support_counts(m, list(sweep)) is None
    m.hard = set(m.hard)
    assert backend.support_counts(m, sweep) is None


@native
def test_invalid_support_buffers():
    m = np.ones((128, 128), bool)
    row = ((0, 0), m, m, m)
    for entries in ((row, row), (((0, 0), m, m, m[:-1]),),
                    (((0, 0), m, m.astype(np.uint8), m),), (1,)):
        with pytest.raises(ValueError):
            backend.ops.support_counts(entries, {(1, 0)}, frozenset(), set())


@native
def test_prepare_geometry_before_first_site():
    from scout_navigation.motion import template

    backend._encode.cache_clear()
    backend._motions.cache_clear()
    _spans.cache_clear()
    template.cache_clear()
    backend.prepare_geometry()
    functions = (backend._encode, backend._motions, _spans, template)
    misses = [f.cache_info().misses for f in functions]
    assert misses == [3, 3, 80, 80]
    backend.prepare_geometry()
    mission = full_layer((0, 0))
    assert not mission.layer.cache
    batch = backend.batch_for(mission.layer)
    for group in (tuple(range(16)), (0, 8), (4, 12)):
        assert compare_heads(mission, (0, 0), group, batch) == group
    assert [f.cache_info().misses for f in functions] == misses


def test_prepare_geometry_does_nothing_without_extension(monkeypatch):
    monkeypatch.setattr(backend, 'ops', None)
    monkeypatch.setattr(backend, '_encode', lambda group: pytest.fail('unexpected native warmup'))
    monkeypatch.setattr(backend, '_motions', lambda group: pytest.fail('unexpected native warmup'))
    backend.prepare_geometry()


@native
@pytest.mark.parametrize('prior', [False, True])
def test_replaced_support_reader_takes_python_path(prior, monkeypatch):
    m = full_layer((-1, 0), prior)
    assert backend.batch_for(m.layer) is not None
    bits = m.layer.bits
    monkeypatch.setattr(bits, 'missing', lambda x, y: bits.window)
    assert backend.batch_for(m.layer) is None
    assert not m.layer.ok(m.root)
    m.layer.bits = storage.SupportBits(m.tiles, 'veto')
    assert backend.batch_for(m.layer) is None
    m.layer.bits = SimpleNamespace(missing=lambda x, y: 0)
    assert backend.batch_for(m.layer) is None
