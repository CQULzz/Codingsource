"""I87 | Pure Scout mechanics, source binding and typed stop reasons. No driver."""
import hashlib
import json
import math

T = 100_000_000
RIG = 'c47a79ba0b55f3e6040b28465e908f58234cc550d5dc27cb5f8ba901262624bb'
INDOOR_Z = -0.005843221999999981
STILL = ((T, 0., 0.),)
SPEED_EPS_NS = 0.500001


class Reject(ValueError):
    """Cannot issue. This is not a geometric proof of disconnectedness."""


def need(value, reason):
    if not value:
        raise Reject(reason)


def ns(n, positive=False):
    need(type(n) is int and n >= int(positive), 'clock_or_integer')
    return n


def name(x):
    need(type(x) is str and bool(x), 'empty_identifier')
    return x


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False,
        ensure_ascii=False, separators=(',', ':')).encode()).hexdigest()


def finite(x):
    need(type(x) in (float, int) and math.isfinite(x), 'nonfinite_scalar')
    return float(x)


def gear(g):
    need(type(g) is int and g in (-1, 0, 1), 'invalid_gear')
    return g


def pose(p):
    need(type(p) in (tuple, list) and len(p) == 4, 'pose_shape')
    return (finite(p[0]), finite(p[1]), finite(p[2]), gear(p[3]))


def same(a, b, tol=1.e-9):
    # Only compare route or odometry roundoff. Never alter a supplied pose.
    x, y, a0, g = pose(a)
    u, v, b0, h = pose(b)
    return (g == h and math.hypot(x-u, y-v) <= tol and
            abs(math.remainder(a0-b0, math.tau)) <= tol)


def advance(start, ds, da):
    x, y, a, g = pose(start)
    return (x + ds*math.cos(a), y + ds*math.sin(a), a+da,
            1 if ds > 0 else -1 if ds < 0 else g)


def limits(ds, da, dt):
    ns(dt, True)
    need(not(ds and da), 'simultaneous_turn_and_drive')
    need(abs(ds)*1e9 <= dt + SPEED_EPS_NS and
         abs(da)*2e9/math.pi <= dt + SPEED_EPS_NS, 'P56_speed')


def parts(raw):
    need(type(raw) in (list, tuple) and 1 <= len(raw) <= 256, 'packet_size')
    prev = 0
    s = angle = 0.
    out = []
    for part in raw:
        need(type(part) in (list, tuple) and len(part) == 3, 'part_shape')
        t, ds, da = ns(part[0], True), finite(part[1]), finite(part[2])
        limits(ds, da, t-prev)
        # JointTrajectory is transmitted cumulatively and differenced by the receiver.
        limits((s+ds)-s, (angle+da)-angle, t-prev)
        out.append((t, ds, da))
        prev, s, angle = t, s+ds, angle+da
    need(prev == T, 'not_one_P56_packet')
    return tuple(out)


def trace(start, raw):
    p = pose(start)
    d = r = 0.
    shift = idle = 0
    path = []
    prev = 0
    for t, ds, da in parts(raw):
        q = advance(p, ds, da)
        d += abs(ds)
        r += abs(da)
        shift += int(p[3] * q[3] == -1)
        if not ds and not da:
            idle += t-prev
        path.append((t, q))
        p, prev = q, t
    return dict(end=p, path=path, distance_m=d, rotation_rad=r,
                shifts=shift, stationary_ns=idle)


def packets(start, primitives, *, cost_ns, end):
    """Original P56 cumulative wire arithmetic. Only packet 0 may be proposed."""
    from research.sim.s02.p56.port56 import pack, wire_parts
    p = pose(start)
    ns(cost_ns, True)
    need(bool(primitives), 'empty_word')
    need(all(a['ds_m'] or a['dyaw_rad'] for a in primitives), 'no_implicit_wait')
    need(sum(ns(a['dt_ns'], True) for a in primitives) == cost_ns, 'wrong_price')
    pad = (-cost_ns) % T
    try:
        transport = pack(primitives, tail_ns=pad)
    except ValueError as e:
        raise Reject('P56/' + str(e)) from e
    out = []
    for j, raw in enumerate(transport):
        wire = wire_parts(raw)
        stop = trace(p, wire)['end']
        out.append(dict(start=p, parts=raw, effective=wire, end=stop,
                        pad_ns=pad if j+1 == len(transport) else 0,
                        future_only=(j != 0)))
        p = stop
    need(same(p, end), 'word_endpoint_or_cost')
    return out
