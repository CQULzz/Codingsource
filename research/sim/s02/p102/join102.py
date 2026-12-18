"""P102/1. Numerical joins for a finite D model, never authority to move.
Modules C and wire are the pinned N92 contract and its actual P56 packetizer.
No imports of a planner, page producer, scene, controller or asset loader.
"""
import math
import struct
from hashlib import sha256
from typing import NamedTuple

from ..p101.seam101 import ROOT, T, _state, _hex, begin101
from ..p101.geometry101 import need


class Frame102(NamedTuple):
    arm: str
    index: int
    begin_ns: int
    end_ns: int
    parent: str
    packet: dict                  # actual one-packet numerical input, local end_ns=T


class Cursor102(NamedTuple):
    domain: str
    count: int
    cut: tuple
    versions: tuple              # only page versions already used for a step
    carry: object                # None or (original-word fingerprint, next, exclusive end)
    chain: str


class Price102(NamedTuple):
    cost_ns: int
    paid_ns: int
    pad_ns: int
    count: int


class Join102(NamedTuple):
    basis: str
    parts: tuple
    effective: tuple
    start: tuple
    cut: tuple
    pad_ns: int                  # this packet, not the priced interval
    kind: str
    source_index: int
    interval_end: int
    replaced: bool
    version: object
    carry: object


def same(a, b):
    """Typed, order-preserving equality of small literal projections."""
    if type(a) is not type(b):
        return False
    if type(a) is float:
        return math.isfinite(a) and struct.pack('<d', a) == struct.pack('<d', b)
    if type(a) in (tuple, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if type(a) is dict:
        return same(tuple(a.items()), tuple(b.items()))
    return (a is None or type(a) in (int, str, bytes, bool)) and a == b


def _digest(x):
    return sha256(b'P102/1\0' + repr(x).encode('utf8')).hexdigest()


def _eq(a, b, reason):
    need(same(a, b), reason)


def _raw_step(p, d, a):
    x, y, h, g = p
    return x+d*math.cos(h), y+d*math.sin(h), h+a, 1 if d > 0 else -1 if d < 0 else g


def _parts102(wire, raw, eff, pad):
    need(type(pad) is int and 0 <= pad < T, 'residual range')
    _eq(eff, wire.wire_parts(raw), 'changed realization')
    for pieces in (raw, eff):
        need(type(pieces) is tuple and 1 <= len(pieces) <= 256, 'packet size')
        for k, part in enumerate(pieces):
            need(type(part) is tuple and len(part) == 3 and type(part[0]) is int
                 and all(type(v) is float and math.isfinite(v) for v in part[1:]),
                 'noncanonical leg')
            if pad and k == len(pieces)-1:
                _eq(part, (T, 0., 0.), 'not a literal terminal rest')
                need(k > 0 and pieces[k-1][0] == T-pad, 'rest start or duration')
            else:
                need(bool(part[1]) != bool(part[2]), 'hidden wait or mixed motion')


def word102(C, wire, t):
    """Repack the FULL original quote, never a subword. No map or scoring calls."""
    need(C.TICK == wire.T == T and C.wire.pack is wire.pack
         and C.wire.wire_parts is wire.wire_parts, 'different packet contract')
    need(type(t) is dict and t['level'] == 'paid' and t['issued'] is False
         and t['authorized'] is False, 'not the analytic quote')
    _hex(t['token'])
    need(type(t['route_id']) is str and t['route_id'].strip(), 'route identity')
    controls, root, chart = t['controls'], t['root'], t['chart']
    _state(root)
    need(type(controls) is tuple and 0 < len(controls) <= 128, 'empty or long word')
    need(type(chart) is dict and tuple(chart) == ('entry', 'lead', 'words')
         and type(chart['lead']) is type(chart['words']) is tuple, 'chart shape')
    entry, lead, words = chart['entry'], chart['lead'], chart['words']
    if entry is None:
        need(not lead and not words, 'unbound chart')
        expect, segments, final = {}, ((0, 0, len(controls), None, None, 'literal'),), None
    else:
        _eq(C.state(entry), entry, 'entry')
        expect, segments, final = C._chart(entry, lead, words)
        need(len(lead) + len(expect) == len(controls), 'chart count')
        _eq(controls[:len(lead)], lead, 'entry controls')
    _eq((t['segments'], t['end_state']), (segments, final), 'segments or destination')
    elapsed, nominal, prim = 0, root, []
    for i, act in enumerate(controls):
        need(type(act) is tuple and len(act) == 2 and
             all(type(v) in (float, int) and math.isfinite(v) for v in act)
             and abs(act[0]) <= 16 and bool(act[0]) != bool(act[1]), 'invalid atom')
        j, u, cmd = expect.get(i, (-1 if entry is not None else 0, None, None))
        if u is not None:
            need(act == C.T.signed(u[2], cmd), 'chart command')
        dt = C.time_ns(act)
        need(type(dt) is int and dt > 0 and elapsed+dt <= 128*T, 'atom duration')
        q = C.advance(nominal, act)
        _state(q)
        prim.append(dict(cmd=C.name(act), ds_m=act[0], dyaw_rad=act[1], dt_ns=dt,
                         start=nominal, end=q, start_ns=elapsed, end_ns=elapsed+dt, segment=j))
        elapsed += dt
        nominal = q
    _eq((t['primitives'], t['end']), (tuple(prim), nominal), 'nominal control trail')
    pad = (-elapsed) % T
    _eq((t['cost_ns'], t['paid_ns']), (elapsed, elapsed+pad), 'original prices')
    blocks = wire.pack(prim, tail_ns=pad)
    packets = t['packets']
    need(type(packets) is tuple and len(packets) == len(blocks) == (elapsed+pad)//T,
         'whole packet count')
    raw_pose = nav = root
    for k, (raw, packet) in enumerate(zip(blocks, packets, strict=True)):
        before, nav_before = raw_pose, nav
        tail = pad if k+1 == len(blocks) else 0
        effective = wire.wire_parts(raw)
        _parts102(wire, raw, effective, tail)
        for _, d, a in effective:
            raw_pose = _raw_step(raw_pose, d, a)
            nav = C.advance(nav, (d, a))
            need(C.hits(nav, raw_pose), 'N92 pose disagreement')
        wanted = dict(parts=raw, effective=effective, start=before, cut=raw_pose,
                      nav_start=nav_before, nav_cut=nav, end_ns=(k+1)*T, pad_ns=tail)
        _eq(packet, wanted, 'wrong original packet at '+str(k))
    need(C.hits(nav, nominal), 'N92 nominal disagreement')
    return Price102(elapsed, elapsed+pad, pad, len(blocks))


def begin102(model):
    # Share the geometry and the cap, never a P101 cursor or payment.
    seed = begin101(model)
    return Cursor102(seed.domain, 0, ROOT, (), None, _digest(('root', seed.domain, ROOT)))


def _cursor(model, c):
    root = begin102(model)
    need(type(c) is Cursor102 and c.domain == root.domain and type(c.count) is int
         and 0 <= c.count <= model.horizon and type(c.versions) is tuple
         and len(c.versions) == max(0, c.count-1), 'foreign cursor')
    _hex(c.chain)
    _state(c.cut)
    if not c.count:
        _eq(tuple(c), tuple(root), 'substituted root')
    else:
        need(c.chain != root.chain and len(set(c.versions)) == len(c.versions),
             'reused origin or page')
        for version in c.versions:
            _hex(version)
        if c.carry is not None:
            need(type(c.carry) is tuple and len(c.carry) == 3 and c.count >= 2,
                 'bad residual')
            word, lo, hi = c.carry
            _hex(word)
            need(type(lo) is type(hi) is int and 0 < lo < hi <= 128 and lo <= len(c.versions)
                 and hi-lo <= model.horizon-c.count, 'residual outside budget')


def _compatible(C, wire, p):
    """Conservative common domain. Check only this actual packet, not unused motion."""
    raw = p['start']
    nav = p['nav_start']
    wrapped = raw
    need(_state(raw) == _state(nav), 'distinct starts')
    for i, (stop, d, a) in enumerate(p['effective']):
        before = raw
        raw = _raw_step(raw, d, a)
        nav = C.advance(nav, (d, a))
        q, g = wire._end(wrapped[:3], wrapped[3], ((stop, d, a),))
        wrapped = (*q, g)
        need(_state(raw) == _state(wrapped) == _state(nav),
             'ambiguous yaw, signed zero or position at leg '+str(i))
        if not d and not a:
            need(_state(before) == _state(raw), 'rest changed pose or gear')
    need(_state(raw) == _state(p['cut']) == _state(p['nav_cut']), 'different endpoint')


def _page(model, c, page):
    # Immutable projection of d before _choose: no scoring, source or read calls.
    need(type(page) is tuple and len(page) == 6, 'missing page context')
    arm, i, parent, token, end_ns, root = page
    _hex(token)
    _eq((arm, i, parent, end_ns, root), (model.arm, c.count-1,
        c.versions[-1] if c.versions else None, c.count*T, c.cut), 'arm or page seam')
    need(token not in c.versions, 'stale current version')
    return token


def _chosen(book, offer):
    # terms contain refusals. selected indexes offers, not the physical row in terms.
    need(type(book) is dict and type(offer) is dict and 'stop' not in book, 'not selected')
    k = book['selected']
    need(type(k) is int and k >= 0, 'empty selection')
    indexed = [(j, r) for j, r in enumerate(book['terms']) if 'index' in r]
    for z, (j, r) in enumerate(indexed):
        _eq((r['id'], r['index']), (j, z), 'noncontiguous offer index')
    need(k < len(indexed), 'selection outside offers')
    row = indexed[k][1]
    _eq(offer['meta'], row, 'wrong occurrence')
    need(row['fits'] is True and same(row['failures'], ()), 'failed or unaffordable')
    _hex(row['checks_sha'])
    return row


def _checks(C, t, a, b, row, root):
    """Project existing N92 dependencies as in I133, without rating any material."""
    lo, hi = a*T, b*T
    stamps = tuple(k*T+s for k, packet in enumerate(t['packets'])
                   for s, _, _ in packet['parts'])
    checks = t['checks']
    need(type(checks) is tuple and checks and checks[0][0] == 'root_stop',
         'missing original root stop')
    for required in ('request', 'effective', 'wire_stop'):
        _eq(tuple(z[3] for z in checks if z[0] == required), stamps,
            'different cut sequence: '+required)
    local = []
    if a:
        body, keys = C.geometry((0., 0.), root, (0., 0.))
        local.append(('root_stop', -1, 0, None, tuple(sorted(body)), tuple(sorted(keys))))
    for kind, j, i, u, body, keys in checks:
        if u is not None:
            need(type(u) is int and kind in ('request', 'effective', 'wire_stop',
                 'unwrapped_request', 'unwrapped_effective', 'unwrapped_stop'), 'cut class')
            if not lo < u <= hi:
                continue
            u -= lo
        elif kind in ('root_stop', 'entry_stop'):
            if a:
                continue
        else:
            need(kind in ('atom', 'atom_stop') and type(i) is int
                 and 0 <= i < len(t['primitives']), 'nominal class')
            atom = t['primitives'][i]
            if atom['start_ns'] >= hi or atom['end_ns'] <= lo:
                continue
        if row['kind'] != 'packet_stop' or C._first_check(kind, u):
            local.append((kind, j, i, u, body, keys))
    need(sha256(repr(tuple(local)).encode('ascii')).hexdigest() == row['checks_sha'],
         'wrong current stop/check projection')


def join102(model, c, frame, *, wire, C, page=None, book=None, offer=None):
    """Check one packet before optics. Inputs come from the original selected occurrence."""
    _cursor(model, c)
    need(type(frame) is Frame102 and c.count < model.horizon, 'horizon or frame type')
    _eq(tuple(frame[:5]), (model.arm, c.count, c.count*T, (c.count+1)*T, c.chain),
        'frame arm, serial, time or parent')
    need(wire.T == T, 'different clock')
    p = frame.packet
    if c.count == 0:
        need(page is None and book is None and offer is None, 'action before root')
        rest = ((T, 0., 0.),)
        expected = dict(start=ROOT, cut=ROOT, parts=rest,
                        effective=wire.wire_parts(rest), end_ns=T, pad_ns=0)
        _eq(p, expected, 'only I133 initial REST')
        basis = _digest((c.domain, tuple(frame), 'initial'))
        return Join102(basis, rest, expected['effective'], ROOT, ROOT, 0,
                       'initial', -1, 0, False, None, None)
    token = _page(model, c, page)
    row = _chosen(book, offer)
    t = offer['t']
    price = word102(C, wire, t)
    rid = t['route_id']
    source = book['sources'][rid]
    _eq(source, dict(goal=row['goal'], source=row['source'], chart=t['chart'],
                     controls=t['controls'], packets=t['packets'], original_root=t['root'],
                     material=t['token'], cost_ns=price.cost_ns, paid_ns=price.paid_ns),
        'mismatched whole source')
    word = _digest((rid, t['token'], t['root'], row['goal'], t['chart'],
                    t['controls'], t['packets'], price.cost_ns, price.paid_ns))
    a, b, kind = row['start'], row['end'], row['kind']
    n = price.count
    need(type(a) is type(b) is int and 0 <= a < b <= n
         and b-a <= model.horizon-c.count, 'interval or remaining budget')
    need(type(kind) is str, 'interval kind')
    if a == 0:
        need(t['token'] == token and row['source'] in ('connection', 'answer'),
             'wrong fresh origin')
        need((kind == 'route' and b == n) or (kind == 'packet_stop' and b == 1 < n)
             or (kind == 'prefix' and 2 <= b < n), 'wrong fresh cut')
    else:
        need(c.carry is not None and c.carry[:2] == (word, a)
             and row['source'] == 'old_wire_rechecked' and t['token'] == c.versions[-a],
             'foreign, expired or reopened suffix')
        limit = c.carry[2]
        need((kind == 'continuation' and b == limit) or
             (kind == 'old_prefix' and b < limit), 'suffix extension or mislabel')
    packets = t['packets']
    route = tuple(dict(q, end_ns=(i+1)*T) for i, q in enumerate(packets[a:b]))
    _eq((row['route_id'], row['parent'], row['version'], row['terminal'],
         row['end_pose'], row['service_pose'], row['nominal_full_ns'],
         row['wire_ns'], row['pad_ns'], offer['first_only']),
        (rid, t['token'], token, b == n, route[-1]['cut'], t['end_state'],
         price.cost_ns, (b-a)*T, route[-1]['pad_ns'], kind == 'packet_stop'),
        'offer identity, end or price')
    _eq(offer['packets'], route, 'changed residual wire')
    _eq(book['selected_literal'], (t['controls'], t['chart'],
        tuple(q['effective'] for q in route)), 'changed selected literal')
    _eq(book['first'], route[0], 'book first packet')
    _eq(p, route[0], 'actual packet differs from paid cut')
    need(_state(p['start']) == _state(c.cut), 'discontinuous numerical pose')
    _compatible(C, wire, p)
    _checks(C, t, a, b, row, c.cut)
    own_pad = price.pad_ns if a+1 == n else 0
    need(p['pad_ns'] == own_pad, 'premature or missing rest')
    carry = (word, a+1, b) if a+1 < b else None
    replaced = c.carry is not None and a == 0
    basis = _digest((c.domain, tuple(frame), page, word, row['id'], row['index'],
                     kind, row['checks_sha'], a, b, own_pad, c.carry, carry))
    return Join102(basis, p['parts'], p['effective'], p['start'], p['cut'],
                   own_pad, kind, a, b, replaced, token, carry)


def stop102(model, c, reason):
    """A terminal description only. No extra packet, no continuation cursor."""
    _cursor(model, c)
    need(type(reason) is str and reason in ('deadline', 'no_selection', 'veto', 'fault'),
         'unknown stop')
    need((reason == 'deadline') == (c.count == model.horizon) or reason == 'fault',
         'deadline mismatch')
    return dict(reason=reason, packets=c.count, elapsed_ns=c.count*T, cut=c.cut,
                abandoned=c.carry, last_chain=c.chain)
