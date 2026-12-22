"""Pure XY visibility graph restricted to ordered A* anchors. No navigation imports."""
from math import fsum, gcd, hypot, isfinite

PAIRS = 200000
ATOMS = 2000000
ROUNDING_M = 1.e-12
STEP_M = .04
# Each binary64 unit price is in [.04, .18], hence exactly expressible over 2**60.
# Integer sums avoid making anchor tie-breaks depend on grouping roundoff.
SCALE = 1 << 60


def scaled(n):
    out = int(n*SCALE)
    assert out/SCALE == n
    return out


def as_atom(p, q):
    dx, dy = q[0]-p[0], q[1]-p[1]
    count = gcd(abs(dx), abs(dy))
    if not count:
        return None
    a, b = dx//count, dy//count
    return (a, b, count) if max(abs(a), abs(b)) <= 2 else None


def stencil(dx, dy):
    """All touched CLOSED squares and each square's fraction of total length."""
    if gcd(abs(dx), abs(dy)) != 1 or max(abs(dx), abs(dy)) > 2:
        raise ValueError('expected primitive XY displacement')
    if not dx or not dy:
        return ((0,0,.5), (dx,dy,.5))
    if abs(dx) == abs(dy):
        return ((0,0,.5), (dx,0,0.), (0,dy,0.), (dx,dy,.5))
    if abs(dx) == 2:
        return ((0,0,.25), (dx//2,0,.25), (dx//2,dy,.25), (dx,dy,.25))
    return ((0,0,.25), (0,dy//2,.25), (dx,dy//2,.25), (dx,dy,.25))


def unit_cost(cost, origin, p, dx, dy, work):
    x, y = p[0]-origin[0], p[1]-origin[1]
    height, width = cost.shape
    terms = []
    for a, b, fraction in stencil(dx, dy):
        work['grid_reads'] += 1
        if not (0 <= y+b < height and 0 <= x+a < width):
            return None
        z = float(cost[y+b, x+a])
        if not isfinite(z):
            return None
        if not 1. <= z <= 2.:
            raise ValueError('out-of-range scalar')
        terms.append(fraction*z)
    return STEP_M*hypot(dx,dy)*fsum(terms)


def bends(path):
    edges = [(b[0]-a[0], b[1]-a[1]) for a,b in zip(path, path[1:])]
    return sum(a != b for a,b in zip(edges, edges[1:]))


def simplify(cost, origin, raw, enabled):
    """Minimize chord count, integral, length and anchor indices, in that order."""
    assert raw and isinstance(raw, tuple)
    work = dict(pairs=0, atoms=0, original_atoms=len(raw)-1, grid_reads=0,
                accepted=0, unrepresentable=0, blocked=0, too_costly=0)
    audit = dict(enabled=enabled, work=work, pair_cap=PAIRS, atom_cap=ATOMS,
                 raw_nodes=len(raw), raw_bends=bends(raw))
    original = []
    for a, b in zip(raw, raw[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        assert max(abs(dx),abs(dy)) == 1
        price = unit_cost(cost, origin, a, dx, dy, work)
        assert price is not None
        original.append(price)
    audit.update(raw_integral=fsum(original), raw_length_m=fsum(STEP_M*hypot(b[0]-a[0], b[1]-a[1])
                                                            for a,b in zip(raw, raw[1:])))
    work['original_reads'] = work['grid_reads']
    if not enabled:
        return raw, dict(audit, status='original', anchors=tuple(range(len(raw))),
                         integral=audit['raw_integral'], length_m=audit['raw_length_m'],
                         nodes=len(raw), bends=audit['raw_bends'])
    prefix = [0]
    for price in original:
        prefix.append(prefix[-1]+scaled(price))
    best = [(0, 0, 0, (0,))]
    back = []
    for j in range(1, len(raw)):
        winner, record = None, None
        for i in range(j):
            if work['pairs'] >= PAIRS:
                return None, dict(audit, status='pair_budget', stop=(i,j))
            work['pairs'] += 1
            spec = as_atom(raw[i], raw[j])
            if spec is None:
                work['unrepresentable'] += 1
                continue
            dx, dy, count = spec
            x, y = raw[i]
            prices = []
            for k in range(count):
                if work['atoms'] >= ATOMS:
                    return None, dict(audit, status='sight_budget', stop=(i,j,k))
                work['atoms'] += 1
                price = unit_cost(cost, origin, (x+k*dx, y+k*dy), dx, dy, work)
                if price is None:
                    work['blocked'] += 1
                    break
                prices.append(price)
            else:
                price, replaced = sum(map(scaled, prices)), prefix[j]-prefix[i]
                if price-replaced > int(ROUNDING_M*SCALE):
                    work['too_costly'] += 1
                    continue
                work['accepted'] += 1
                legs, total, length, indices = best[i]
                label = (legs+1, total+price, length+scaled(STEP_M*hypot(dx,dy))*count, indices+(j,))
                if winner is None or label < winner:
                    winner = label
                    record = dict(i=i, j=j, integral=price/SCALE, replaces=replaced/SCALE, vector=(dx,dy), count=count)
        assert winner is not None  # Adjacent path atoms have identical integration and full support.
        best.append(winner)
        back.append(record)
    legs, total, length, indices = best[-1]
    total, length = total/SCALE, length/SCALE
    chords = [back[j-1] for j in indices[1:]]
    result = [raw[0]]
    for rec in chords:
        dx, dy = rec['vector']
        assert result[-1] == raw[rec['i']]
        for _ in range(rec['count']):
            result.append((result[-1][0]+dx, result[-1][1]+dy))
        assert result[-1] == raw[rec['j']]
    assert work['pairs'] == sum(work[k] for k in ('accepted','blocked','unrepresentable','too_costly'))
    assert work['pairs'] == len(raw)*(len(raw)-1)//2
    assert total <= audit['raw_integral'] + max(1, legs)*ROUNDING_M
    assert length <= audit['raw_length_m'] + max(1, legs)*ROUNDING_M
    return tuple(result), dict(audit, status='simplified' if tuple(result)!=raw else 'unchanged',
                              anchors=indices, chords=chords, integral=total, length_m=length,
                              nodes=len(result), bends=bends(result))
