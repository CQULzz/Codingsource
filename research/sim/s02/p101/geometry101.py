"""P101/1. Finite closed surfaces. Numerical arguments only, no asset access."""
from math import isfinite, ulp
from typing import NamedTuple

T = 100_000_000


class Scene101(NamedTuple):
    floor: tuple     # (xmin, xmax, ymin, ymax, z), all binary64
    screens: tuple   # (xmin, xmax, ymin, ymax, zmin, zmax) per screen


def need(ok, why):
    if not ok:
        raise ValueError(why)


def _vec(v, size, label):
    need(type(v) is tuple and len(v) == size and
         all(type(x) is float and isfinite(x) for x in v), label)


def boxes101(scene):
    need(type(scene) is Scene101 and type(scene.screens) is tuple
         and len(scene.screens) <= 63, "scene or object-mask capacity")
    f = scene.floor
    _vec(f, 5, "finite floor required")
    need(f[0] < f[1] and f[2] < f[3], "floor must have area")
    for s in scene.screens:
        _vec(s, 6, "finite screen, including height, required")
        need(s[0] <= s[1] and s[2] <= s[3] and s[4] < s[5]
             and (s[0] < s[1] or s[2] < s[3]), "inverted or line screen")
    rows = (f + (f[4],),) + scene.screens
    need(len(set(rows)) == len(rows), "duplicate object")
    return rows


def _ray(o, v):
    _vec(o, 3, "origin")
    _vec(v, 3, "direction")
    # Sanity check on a previously normalized input. No axis is snapped.
    need(abs(sum(x*x for x in v) - 1.) <= 16*ulp(1.), "unit direction required")


def _encode(best, mask):
    if best is None:
        return None, 0
    num, den = best
    need(den > 0 and 0 <= num <= 15*den and mask > 0, "invalid first parameter")
    d = num / den
    need((num == 0 or d > 0.) and ((5*num < den) == (d < .2)),
         "uncertain binary64 range class")
    return d, mask


def _ratios(values):
    return tuple(x.as_integer_ratio() for x in values)


def _lift(values, scale):
    return tuple(num * (scale // den) for num, den in values)


def clipper101(scene):
    """Direct intersection of exact parameter intervals, including singleton cuts."""
    src = tuple(_ratios(row) for row in boxes101(scene))
    base = max(d for row in src for _, d in row)
    ints = tuple(_lift(row, base) for row in src)

    def first(o, v):
        _ray(o, v)
        data = _ratios(o + v)
        scale = max(base, max(d for _, d in data))
        a = _lift(data, scale)
        mul = scale // base
        best, mask = None, 0
        for k, r in enumerate(ints):
            ln, ld, hn, hd = 0, 1, 15, 1
            for j in range(3):
                delta = a[j+3]
                left, right = r[2*j]*mul - a[j], r[2*j+1]*mul - a[j]
                if delta == 0:
                    if left > 0 or right < 0:
                        break
                    continue
                if delta < 0:
                    left, right, delta = -right, -left, -delta
                if left*ld > ln*delta:
                    ln, ld = left, delta
                if right*hd < hn*delta:
                    hn, hd = right, delta
                if ln*hd > hn*ld:
                    break
            else:
                if best is None or ln*best[1] < ld*best[0]:
                    best, mask = (ln, ld), 1 << k
                elif ln*best[1] == ld*best[0]:
                    mask |= 1 << k
        return _encode(best, mask)
    return first


def _entry_face(row, borders, o, v, origin, direction):
    # Starting outside implies a first contact on an initially violated face.
    # Substitute that face parameter directly into both transverse coordinates.
    inside = True
    for j in range(3):
        if o[j] < row[2*j]:
            if v[j] <= 0.:
                return None
            side = 2*j
        elif o[j] > row[2*j+1]:
            if v[j] >= 0.:
                return None
            side = 2*j+1
        else:
            continue
        inside = False
        a, b = borders[side]
        x, y = origin[j]
        u, w = direction[j]
        n, d = (a*y - b*x)*w, b*y*u
        if d < 0:
            n, d = -n, -d
        if n > 15*d:
            return None
        for m in range(3):
            if m == j:
                continue
            x, y = origin[m]
            u, w = direction[m]
            p, q = x*w*d + u*y*n, y*w*d
            low, high = borders[2*m:2*m+2]
            if p*low[1] < q*low[0] or p*high[1] > q*high[0]:
                break
        else:
            return n, d
    return (0, 1) if inside else None


def faces101(scene):
    """Separate first-contact oracle. Takes no claimed distances or slot statuses."""
    boxes = tuple((row, _ratios(row)) for row in boxes101(scene))

    def first(o, v):
        _ray(o, v)
        origin, direction = _ratios(o), _ratios(v)
        contacts = []
        for k, (row, borders) in enumerate(boxes):
            t = _entry_face(row, borders, o, v, origin, direction)
            if t is not None:
                contacts.append((t[0], t[1], k))
        if not contacts:
            return None, 0
        # Select all minima without using the direct solver's running winner.
        n0, d0, _ = contacts[0]
        for n, d, _ in contacts[1:]:
            if n0*d > n*d0:
                n0, d0 = n, d
        tied = sum(1 << k for n, d, k in contacts if n*d0 == n0*d)
        return _encode((n0, d0), tied)
    return first


def first_batch101(scene):
    """P100 callback signature, with object identity kept out of its public reply."""
    first = clipper101(scene)

    def batch(queries, near, far):
        need(type(near) is type(far) is float and near == 0. and far == 15.,
             "cast from zero to fifteen")
        need(type(queries) is tuple and 1 <= len(queries) <= 1024, "batch size")
        prev = off = -1
        epoch = None
        replies = []
        for query in queries:
            need(type(query) is tuple and len(query) == 5, "query shape")
            b, t, absolute, o, v = query
            need(type(b) is type(t) is type(absolute) is int and prev < b < 57600
                 and off < t < T and absolute >= t and absolute % T == t,
                 "beam order, offset or absolute time")
            if epoch is None:
                epoch = absolute - t
            need(epoch == absolute - t, "mixed packet")
            distance, _ = first(o, v)
            replies.append((b, t, absolute, "miss" if distance is None else "first", distance))
            prev, off = b, t
        return tuple(replies)
    return batch
