"""One 2-D label per position. No terrain reader, heading or vehicle type in astar()."""
import hashlib
import heapq
import math
import numpy as np
from scipy import ndimage

STEP = .04
WIDTH = .37
RADIUS = math.hypot(.485, WIDTH)
MODES = ('mean', 'geometry', 'minimum')
DELTAS = tuple((i, j, STEP*math.hypot(i, j)) for i in (-1, 0, 1)
               for j in (-1, 0, 1) if i or j)


def closed_clearance(valid):
    """Distance from cell centres to forbidden *closed squares*, outside included.

    The projection onto any square has both coordinates on the half-cell lattice.
    Padded forbidden centres are at even indices, each square spans 3 x 3 samples.
    """
    forbidden = ~np.pad(valid, 1)
    high = np.zeros(tuple(2*n-1 for n in forbidden.shape), dtype=bool)
    high[::2, ::2] = forbidden
    squares = ndimage.maximum_filter(high, size=3, mode='constant', cval=0)
    edt = ndimage.distance_transform_edt(~squares, sampling=STEP/2)
    return edt[2:-2:2, 2:-2:2].copy()


def scalar_map(m, mode):
    """Reduce measured current terrain to an orientation-free scalar raster."""
    assert mode in MODES
    tx, ty = zip(*m.tiles)
    size = 128
    ox, oy = min(tx)*size, min(ty)*size
    shape = ((max(ty)+1)*size-oy, (max(tx)+1)*size-ox)
    prior, direct, veto, scored, hard = [np.zeros(shape, bool) for _ in range(5)]
    risk = np.zeros(shape, '<f8')
    if m.prior:
        x, y = map(np.asarray, zip(*m.prior))
        assert x.min() >= ox and y.min() >= oy and x.max()-ox < shape[1] and y.max()-oy < shape[0]
        prior[y-oy, x-ox] = True
    for (i, j), tile in m.tiles.items():
        x, y = size*i-ox, size*j-oy
        area = np.s_[y:y+size, x:x+size]
        for field, base in [('direct', direct), ('veto', veto), ('scored', scored), ('hard', hard)]:
            base[area] = tile[field]
        if mode != 'geometry':
            use = tile['direct'] & tile['scored']
            rows = tile['scores'][use].astype('float64')
            assert rows.shape == (int(use.sum()), 8) and np.all((rows >= 0) & (rows <= 1))
            risk[area][use] = 1.-(rows.mean(1) if mode == 'mean' else rows.min(1))
    assert not (direct & veto).any() and not (hard & ~veto).any()
    valid = (direct | prior) & ~veto & ~hard
    missing = valid & ~prior & ~scored
    prior_support = valid & prior & ~direct
    prior_fallback = valid & prior & ~(direct & scored)
    if mode != 'geometry':
        risk[missing] = 1.
    d = closed_clearance(valid)
    assert (d > 0).shape == shape and np.array_equal(d > 0, valid)
    C = np.exp(-np.maximum(0., d-WIDTH)/(RADIUS-WIDTH))
    cost = 1. + np.maximum(C, risk)
    cost[d <= WIDTH] = np.inf
    # The search receives only this array, its origin, and two XY addresses.
    cost.flags.writeable = False
    counts = dict(supported=int(valid.sum()), direct=int(direct.sum()), veto=int(veto.sum()),
                  hard=int(hard.sum()), prior_support=int(prior_support.sum()),
                  prior_fallback=int(prior_fallback.sum()), missing_off_prior=int(missing.sum()),
                  measured_scored=int((direct & scored).sum()), allowed=int(np.isfinite(cost).sum()))
    assert counts['supported'] == counts['prior_fallback'] + counts['measured_scored'] + counts['missing_off_prior']
    meta = dict(origin=(ox, oy), shape_yx=shape, counts=counts,
                cost_sha256=hashlib.sha256(cost.astype('<f8', copy=False).tobytes()).hexdigest(),
                missing_sha256=hashlib.sha256(missing.tobytes()).hexdigest())
    def samples(path):
        result = []
        for x, y in path:
            k = y-oy, x-ox
            tag = ('prior_support' if prior_support[k] else 'prior_missing_score' if prior_fallback[k]
                   else 'missing_off_prior' if missing[k] else 'measured_scored')
            result.append((float(d[k]), float(C[k]), float(risk[k]), tag))
        return result
    return cost, (ox, oy), meta, samples


def astar(cost, origin, start, goal, cap=200000):
    """Eight adjacent moves with no corner cutting. A pop with stale g is not expanded."""
    ox, oy = origin
    height, width = cost.shape
    gx, gy = goal
    def allowed(x, y):
        return 0 <= x-ox < width and 0 <= y-oy < height and math.isfinite(cost[y-oy, x-ox])
    log = dict(cap=cap, pops=0, stale=0, expanded=0, improved=0, generated=0, corner_blocks=0)
    for key, point in [('start', start), ('goal', goal)]:
        if not allowed(*point):
            return None, dict(log, status=key+'_excluded', at=point)
    g = {start: 0.}
    parent = {}
    queue = [(STEP*math.dist(start, goal), -0., *start)]
    while queue:
        _, neg, x, y = heapq.heappop(queue)
        log['pops'] += 1
        if -neg != g[x, y]:
            log['stale'] += 1
            continue
        if (x, y) == goal:
            back = [goal]
            while back[-1] != start:
                back.append(parent[back[-1]])
            path = tuple(reversed(back))
            assert len(path) == len(set(path))
            return path, dict(log, status='xy_found', distinct=len(g), cost=-neg, nodes=len(path),
                              length_m=STEP*sum(math.dist(a, b) for a, b in zip(path, path[1:])))
        if log['expanded'] >= cap:
            return None, dict(log, status='xy_budget')
        log['expanded'] += 1
        for dx, dy, length in DELTAS:
            i, j = x+dx, y+dy
            log['generated'] += 1
            if not allowed(i, j):
                continue
            if dx and dy and not (allowed(i, y) and allowed(x, j)):
                log['corner_blocks'] += 1
                continue
            new = -neg + length*float(cost[j-oy, i-ox])
            if new < g.get((i, j), math.inf):
                log['improved'] += 1
                g[i, j] = new
                parent[i, j] = x, y
                heapq.heappush(queue, (new+STEP*math.hypot(gx-i, gy-j), -new, i, j))
    return None, dict(log, status='xy_disconnected', distinct=len(g))
