"""GPU geometry checks and byte comparisons for the pinned auxiliary filter."""
from io import BytesIO

import numpy as np
import pytest

from scout_perception import mapper_cuda as kernels, runtime, upstream


@pytest.fixture(scope='module')
def cp():
    cupy = pytest.importorskip('cupy')
    try:
        if not cupy.cuda.runtime.getDeviceCount():
            pytest.skip('No CUDA device')
    except cupy.cuda.runtime.CUDARuntimeError as exc:
        pytest.skip(f'Cannot access CUDA device: {exc}')
    return cupy


def test_scan_checks_every_hit_and_transform(cp):
    world = cp.arange(129*3, dtype=cp.float32).reshape(129, 3)
    optics = world + cp.float32(.25)
    center = cp.asarray([10., -25., .125], dtype=cp.float32)
    rot = cp.eye(3, dtype=cp.float32)
    values = [world-center, optics-center, rot, world, optics, center]
    kernels.validate_scan(cp, *values)
    for key, index, changed in [(0, (-1, 1), np.nan), (1, (-1, 0), np.inf),
                                (2, (2, 2), .999), (3, (-1, 2), 70000.),
                                (4, (0, 0), 0.), (5, (2,), 1.)]:
        bad = [a.copy() for a in values]
        bad[key][index] = changed
        with pytest.raises(ValueError):
            kernels.validate_scan(cp, *bad)
    for key, changed in [(0, values[0][:0]), (1, values[1][:-1]), (2, rot[:2]),
                         (3, world.astype(cp.float64)), (4, optics[::-1]), (5, center[:2])]:
        with pytest.raises(ValueError):
            kernels.validate_scan(cp, *[changed if i == key else a for i, a in enumerate(values)])
    with pytest.raises(ValueError, match='origin order'):
        kernels.validate_scan(cp, world-center, world-center, rot, world, world, center)


@pytest.mark.parametrize('count', [1, 127, 128, 129, 48845])
def test_bin_error_all_active_and_empty(cp, count):
    rng = np.random.default_rng(487)
    anchor = (-3305, 4102)
    cells = rng.integers(1, 292, (count, 2))
    world = np.ones((count, 3), dtype=np.float32)
    world[:, :2] = (cells-146+anchor)*.04 + rng.uniform(-.02, .02, (count, 2))
    bins = np.zeros((count, 3), dtype=np.float32)
    bins[:, 0] = cells[:, 0]*293 + cells[:, 1]
    for active in [np.ones(count, bool), np.zeros(count, bool), rng.random(count) < .65]:
        bins[:, 2] = active
        expected = np.abs(world[active, :2]-(cells[active]-146+anchor)*.04)
        assert kernels.bin_error(cp, cp.asarray(world), cp.asarray(bins), anchor) == (
            int(active.sum()), float(expected.max()) if expected.size else 0.)
    bins[-1, 2] = 1.
    world[-1, 0] = np.nan
    assert kernels.bin_error(cp, cp.asarray(world), cp.asarray(bins), anchor)[1] > .0201
    with pytest.raises(ValueError):
        kernels.bin_error(cp, cp.asarray(world), cp.asarray(bins[:-1]), anchor)


def test_filter_matches_original_on_dilations(cp):
    path = runtime.mapper_weights(runtime.RAW)
    if not path.is_file():
        pytest.skip('External mapper assets not installed')
    src = upstream.sources119(runtime.RAW)
    original = upstream.module(src, upstream.BASE+'traversability_filter.py')
    data = upstream.FilterData(BytesIO(upstream.exact(path.read_bytes(), upstream.AUX))).load()
    weights = [data['conv'+key+'.weight'] for key in ('1', '2', '3', '_final')]
    baseline = original.get_filter_cupy(*weights)
    current = kernels.make_filter(cp, weights)
    rng = np.random.default_rng(260)
    x = np.zeros((293, 293), np.float32)
    x[0, 0] = x[-1, -1] = x[146, 146] = 1.
    for a in [x, np.ones_like(x), rng.normal(0., .5, x.shape).astype(np.float32)]:
        gpu = cp.asarray(a)
        expected = baseline(gpu).get()
        for _ in range(2):
            result = current(gpu).get()
            assert result.shape == expected.shape and result.dtype == expected.dtype
            assert result.tobytes() == expected.tobytes()
    with pytest.raises(ValueError):
        current(cp.asarray(x).T)


@pytest.mark.parametrize('noise,tick_ns', [(.0001, 200_000_000), (.01, 100_000_000)])
@pytest.mark.parametrize('base_z', [0., 1.125])
def test_flat_veto_expiry_and_counts(cp, noise, tick_ns, base_z):
    rng = np.random.default_rng(637)
    base_z = np.float64(base_z)
    shape = (291, 291)
    ns = 10_100_000_000
    anchor = (7, -12)
    threshold = np.array([-.04, .04, .885], dtype=np.float32)
    offsets = np.r_[np.nextafter(threshold, -np.inf), threshold, np.nextafter(threshold, np.inf),
                    np.float32(np.nan), np.float32(0), np.float32(.005)]
    z = cp.asarray((rng.choice(offsets, shape)+base_z).astype(np.float32))
    v = cp.asarray(rng.choice(np.array([.25, .2501, .251, .26, .4, np.inf], np.float32), shape))
    observed = cp.isfinite(z) & (v <= .25)
    rejected = cp.isfinite(z) & ~observed
    stamps = cp.asarray(rng.choice([np.nan, 10.1, 10., 9.9, 9.899999998, 5., 11.], (293, 293)))
    candidates = cp.asarray(rng.integers(0, 2, (293, 293)).astype(np.float32))
    world = cp.zeros((4351, 3), dtype=cp.float32)
    world[:, 2] = cp.asarray(rng.choice(offsets, len(world))) + base_z
    xy = cp.asarray(rng.integers(-200, 201, (len(world), 2), dtype=np.int32))
    xy[:3] = cp.asarray(anchor, dtype=cp.int32)
    world[:3, 2] = base_z+.15
    delta = z - base_z
    hard = cp.isfinite(z) & ((delta < -.04) | ((delta > .04) & (delta < .885)))
    hit_z = world[:, 2] - base_z
    conflict = (hit_z < -.04) | ((hit_z > .04) & (hit_z < .885))
    ij = 145-(xy-cp.asarray(anchor, dtype=cp.int32))
    hit = ij[cp.all((ij >= 0) & (ij < 291), axis=1) & conflict]
    hard[hit[:, 0], hit[:, 1]] = True
    stamp = stamps[1:-1, 1:-1][::-1, ::-1]
    age = cp.maximum(ns/1e9-stamp, 0.)
    decay = cp.floor((age*1e9+1.)/tick_ns)*noise
    expired = (rejected & (v > .25) & (abs(delta) <= .04) & ~hard & cp.isfinite(stamp) &
               (age > 0.) & ~(candidates[1:-1, 1:-1][::-1, ::-1] > 0) & (v-decay <= .25))
    above = cp.isfinite(z) & (delta >= .885)
    veto = hard | (rejected & ~expired) | above
    obs, rej = observed.copy(), rejected.copy()
    a, b, c, d, e, counts = kernels.flat_classify(cp, z, v, obs, rej, world, xy, anchor,
                                                 base_z, stamps, candidates, ns, tick_ns, noise)
    for expected, got in zip((hard, expired, above, veto, age, observed & ~above, rejected | above),
                             (a, b, c, d, e, obs, rej)):
        np.testing.assert_array_equal(expected.get(), got.get())
    assert counts == [len(hit), int(expired[25:-25, 25:-25].sum())] + [
        int(mask[132:159, 132:159].sum()) for mask in (expired, hard, veto, above)]


@pytest.mark.parametrize('n', [1, 31, 32, 33, 127, 128, 129, 255, 256, 257, 4097, 48845*71])
def test_original_visibility_slot_ids(cp, n):
    rng = np.random.default_rng(553)
    cells = cp.asarray(rng.integers(0, 1000, size=n, dtype=np.int32))
    for sentinel in (1, 250, 1001):
        ids = kernels.active_events(cp, cells, sentinel)
        assert ids.dtype == cp.int64
        assert cp.array_equal(ids, cp.flatnonzero(cells < sentinel))
    cells.fill(1000)
    assert not kernels.active_events(cp, cells, 999).size
    cells[-1] = 0
    assert kernels.active_events(cp, cells, 999).get().tolist() == [n-1]


def test_invalid_visibility_buffer(cp):
    bad = [cp.empty(0, cp.int32), cp.zeros((3, 2), cp.int32),
           cp.zeros(8, cp.int32)[::2], cp.zeros(3, cp.int64)]
    for cells in bad:
        with pytest.raises(ValueError):
            kernels.active_events(cp, cells, 10)


def test_reuse_only_current_ray_prefix(cp):
    from scout_perception.fusion121 import DeterministicFusion
    fusion = DeterministicFusion.__new__(DeterministicFusion)
    fusion.optimized = True
    fusion._ray_storage = None
    sentinel = 293**2
    for slots in (1025, 10, 1026, 524289, 65):
        old = fusion._ray_storage
        planes = fusion._buffers(slots, sentinel)
        if old is not None and old.shape[1] >= slots:
            assert fusion._ray_storage is old
        assert all(arr.flags.c_contiguous and arr.shape == (slots,) for arr in planes)
        assert [arr.dtype for arr in planes] == [cp.int32, cp.float32, cp.float32, cp.int32]
        assert bool((planes[0] == sentinel).all())
        for i, arr in enumerate(planes):
            arr.fill(i)
        assert all(bool((arr == i).all()) for i, arr in enumerate(planes))
