"""A110/1. Independent pre-decision diagnostic, never an issuer.
Two externally bound (absolute_begin_ns, whole_price_ns, first_packet) tuples.
Only nominal calibration bytes, never a returned-hit list. Not run in this ticket.
"""
from bisect import bisect_left
from fractions import Fraction
from hashlib import sha256
from math import cos, isfinite, pi, remainder, sin, tau
from struct import iter_unpack, pack

T = 100_000_000
TABLE = '2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662'


def _need(x, why):
    if not x:
        raise ValueError(why)


def _pose(p):
    _need(type(p) is tuple and len(p) == 4 and type(p[3]) is int
          and p[3] in (-1, 0, 1) and all(type(z) is float and isfinite(z) for z in p[:3])
          and abs(p[2]) <= pi, 'canonical root or cut')
    return pack('<3db', *p)


def _valid(dt, d, a):
    _need(type(d) is type(a) is float and isfinite(d+a) and not (d and a)
          and abs(d)*1e9 <= dt+.5+1.e-6
          and abs(a)/(pi/2)*1e9 <= dt+.5+1.e-6, 'leg')


def _prepare(case):
    begin, price, p = case
    _need(type(begin) is int and begin >= T and not begin % T
          and type(price) is int and price > 0 and type(p) is dict
          and type(p['end_ns']) is int and p['end_ns'] == T, 'not a moving-page quote')
    start, cut, pad = p['start'], p['cut'], p['pad_ns']
    raw, eff = p['parts'], p['effective']
    root = _pose(start)
    _need(type(pad) is int and pad == max(T-price, 0)
          and type(raw) is type(eff) is tuple and 1 <= len(raw) == len(eff) <= 256,
          'one paid head, final padding only')
    x, y, h, g = start
    s = r = 0.
    left = 0
    raw_key, wire_key, plan, law = [], [], [], []
    for part, e in zip(raw, eff):
        _need(type(part) is type(e) is tuple and len(part) == len(e) == 3, 'fragment')
        t, d, a = part
        u, dx, da = e
        _need(type(t) is type(u) is int and left < t == u <= T, 'clock')
        dt = t-left
        _valid(dt, d, a)
        _valid(dt, dx, da)
        ns, nr = s+d, r+a
        _need((not d or ns != s) and (not a or nr != r)
              and pack('<dd', ns-s, nr-r) == pack('<dd', dx, da), 'wire subtraction')
        s, r = ns, nr
        if not (dx or da):
            _need(t == T and pad == dt and pack('<dd', dx, da) == bytes(16), 'idle')
        else:
            _need(t <= T-pad, 'motion during padding')
        raw_key.append(pack('<qdd', t, d, a))
        wire_key.append(pack('<qdd', t, dx, da))
        # Exact rates of the represented effective increments, per nanosecond.
        rates = (Fraction(dx)/dt, Fraction(da)/dt)
        if law and law[-1][1:] == rates:
            law[-1] = (t, *rates)
        else:
            law.append((t, *rates))
        plan.append((left, t, x, y, h, dx, da))
        x, y, h = x+dx*cos(h), y+dx*sin(h), remainder(h+da, tau)
        if dx:
            g = 1 if dx > 0 else -1
        left = t
    _need(left == T and _pose(cut) == _pose((x, y, h, g)), 'cut drift')
    return dict(begin=begin, root=root, price=price, raw=tuple(raw_key),
                wire=tuple(wire_key), cut=cut, pad=pad, law=tuple(law),
                ends=tuple(row[1] for row in plan), plan=plan)


def _interval(a, b):
    i = j = left = 0
    while left < T:
        u, v = a[i], b[j]
        right = min(u[0], v[0])
        if u[1:] != v[1:]:
            return (left, right)
        i += int(u[0] == right)
        j += int(v[0] == right)
        left = right
    return None


def _at(a, t):
    lo, hi, x, y, h, d, r = a['plan'][bisect_left(a['ends'], t)]
    f = (t-lo)/(hi-lo)
    return x+d*f*cos(h), y+d*f*sin(h), remainder(h+r*f, tau)


def _angles(p):
    x, y, h = p[:3]
    return (x, y, pi if h == -pi else h)


def _samples(a, b, times):
    bits = numeric = None
    count = 0
    for ident, t in times:
        u, v = _at(a, t), _at(b, t)
        if bits is None and pack('<3d', *u) != pack('<3d', *v):
            bits = (ident, t)
        if numeric is None and _angles(u) != _angles(v):
            numeric = (ident, t)
        count += 1
    return dict(count=count, first_bits=bits, first_numeric=numeric)


def _slots(table):
    _need(type(table) is bytes and len(table) == 48845*56
          and sha256(table).hexdigest() == TABLE, 'only the fixed N129 calibration')
    prev = last = -1
    for k, t, *xyz in iter_unpack('<II6d', table):
        _need(prev < k < 57600 and last < t < T and all(map(isfinite, xyz)), 'slot')
        yield k, t
        prev, last = k, t


def compare110(left, right, *, calibration=None):
    """Caller certifies comparable page, full eligibility, origin and clock.
    A missing schedule never becomes evidence that unequal spellings agree there.
    """
    try:
        a, b = _prepare(left), _prepare(right)
        _need((a['root'], a['begin']) == (b['root'], b['begin']), 'root or time mismatch')
        witness = _interval(a['law'], b['law'])
        c, d = a['cut'], b['cut']
        same_cut = _pose(c) == _pose(d)
        same_wire = a['wire'] == b['wire']
        same_pad = a['pad'] == b['pad']
        ms = _samples(a, b, ((i, i*1_000_000) for i in range(100)))
        beams = None if calibration is None else _samples(a, b, _slots(calibration))
        # Conservative separation strictly inside the canonical yaw chart.
        q = abs(c[2]-d[2])
        separate = max(abs(c[0]-d[0]), abs(c[1]-d[1])) > 1.e-6 or 1.e-6 < q < 6.
        sampled_bits_equal = same_wire or (beams is not None and beams['first_bits'] is None)
        same_price = a['price'] == b['price']
        return dict(status='conditional', raw_equal=a['raw'] == b['raw'],
                    effective_equal=same_wire, n129_equal=same_wire and same_cut and same_pad,
                    first_open_interval_ns=witness, continuous_equal=witness is None,
                    ms_0_to_99=ms, nominal_slots=beams, cut_bits_equal=same_cut,
                    cut_numeric_equal=_angles(c) == _angles(d) and c[3] == d[3],
                    last_gear_equal=c[3] == d[3], pad_equal=same_pad,
                    whole_price_equal=same_price, paid_head_ns=T,
                    p56_end_pose_disjoint_sufficient=separate,
                    same_price_and_effect_sufficient=(same_price and witness is None
                        and same_cut and same_pad and sampled_bits_equal
                        and ms['first_bits'] is None),
                    authorized=False)
    except (ValueError, TypeError, KeyError, OverflowError, IndexError) as exc:
        return dict(status='unresolved', reason=str(exc), authorized=False)
