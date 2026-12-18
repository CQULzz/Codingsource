"""P103/1. Offline D arithmetic on a closed, independently checked prefix.
No evidence issuer, files, world, object numbers, predictions or reference keys.
"""
from array import array
from bisect import bisect_left
from hashlib import sha256
from heapq import merge
import math
from struct import Struct, pack
from typing import NamedTuple

from research.leader.s02.bs.curves import PHASES, TICK

SLOT = Struct('<IIBd')
HIT = Struct('<3fII3fd')
N = 48845
NO_REF = 'no_independent_reference_for_analytic_model'


class Scope103(NamedTuple):
    profile: str                 # P101/1 or P102/1, never a mixture
    arm: str
    domain: str                  # arm-specific original cursor domain
    initial_chain: str
    context: str                 # precommitted COMMON conditions, excluding arm and method
    method: str
    budget: int                  # includes the root scan
    clock: str                   # model_end or controlled_delivery


class Tag103(NamedTuple):
    profile: str
    arm: str
    domain: str
    index: int
    begin_ns: int
    end_ns: int
    parent: str
    basis: str                   # Numeric101.basis or Numeric102.joined.basis
    segment: str                 # exploration
    initial: bool


class Packet103(NamedTuple):
    tag: Tag103
    slots: bytes
    hits: bytes


class Checked103(NamedTuple):
    tag: Tag103                  # independently retained corresponding inputs
    next_chain: str              # returned by audit101 / audit102
    delivery_ns: int             # first legal delivery, relative to this run's origin
    counts: tuple
    slots_sha: str
    hits_sha: str


class End103(NamedTuple):
    arm: str
    domain: str
    last_chain: str              # last credited packet, or initial_chain
    delivered: int               # admitted through the cutoff
    paid: int
    pending: str                 # none, paid_undelivered, paid_late, unknown
    reason: str
    stop_ns: int                 # independently known actual end, same clock


class Point103(NamedTuple):
    index: int
    packet_end_ns: int
    delivery_ns: int
    rows: int
    duplicates: int
    revisited: int
    new: int
    cumulative: int


class Curve103(NamedTuple):
    phase: str
    points: tuple
    initial_raw: object
    added_after_root: object
    last_raw: object
    observed_area_key_ns: object
    first_bands: tuple           # inclusive raw-count ranks (lo, hi, delivery_ns)
    unreached_from: int
    unbound_reason: str


class Arm103(NamedTuple):
    scope: Scope103
    end: End103
    through_ns: int
    root_fingerprint: object     # comparison only, no secret object field
    curves: tuple


def _need(ok, why):
    if not ok:
        raise ValueError(why)


def _sha(x):
    return type(x) is str and len(x) == 64 and all(c in '0123456789abcdef' for c in x)


def _nat(x):
    return type(x) is int and x >= 0


def _header(s, end):
    _need(type(s) is Scope103 and type(end) is End103, 'wrong summary boundary')
    _need(s.profile in ('P101/1', 'P102/1') and type(s.arm) is str and s.arm
          and all(_sha(x) for x in (s.domain, s.initial_chain, s.context, s.method))
          and type(s.budget) is int and 1 <= s.budget <= 49
          and s.clock in ('model_end', 'controlled_delivery'), 'scope')
    _need((end.arm, end.domain) == (s.arm, s.domain) and _sha(end.last_chain)
          and all(_nat(x) for x in (end.delivered, end.paid, end.stop_ns))
          and end.delivered <= end.paid <= min(end.delivered+1, s.budget)
          and end.stop_ns >= end.paid*TICK, 'terminal count or time')
    _need(end.reason in ('complete', 'withdrawn', 'no_action', 'declared', 'veto',
          'collision', 'timeout', 'unpaid', 'fault', 'guard', 'lost', 'unverified'),
          'ambiguous termination')
    _need(end.pending in ('none', 'unknown', 'paid_undelivered', 'paid_late')
          and (end.paid > end.delivered) == (end.pending in ('paid_undelivered','paid_late'))
          and (end.pending != 'unknown' or end.paid < s.budget), 'pending occurrence')
    limit = s.budget*TICK
    _need(end.pending != 'paid_late' or
          (s.clock == 'controlled_delivery' and end.stop_ns > limit), 'late evidence')
    if end.reason == 'complete':
        _need(end.delivered == s.budget and end.stop_ns == limit
              and end.pending == 'none', 'incomplete horizon')
    return min(limit, end.stop_ns)


def _bind(s, i, parent, last, through, raw, checked):
    _need(type(raw) is Packet103 and type(checked) is Checked103, 'projection type')
    for tag in (raw.tag, checked.tag):
        _need(type(tag) is Tag103 and all(_nat(v) for v in
              (tag.index, tag.begin_ns, tag.end_ns)) and tag.initial is (i == 0)
              and _sha(tag.basis) and tag.segment == 'exploration'
              and (tag.profile, tag.arm, tag.domain, tag.index, tag.begin_ns,
                   tag.end_ns, tag.parent) ==
                  (s.profile, s.arm, s.domain, i, i*TICK, (i+1)*TICK, parent),
              ('wrong packet, phase or predecessor', i))
    _need(raw.tag == checked.tag and _sha(checked.next_chain) and
          type(checked.counts) is tuple and len(checked.counts) == 3
          and all(_nat(n) for n in checked.counts) and sum(checked.counts) == N,
          ('audit disagreement', i))
    stamp = checked.delivery_ns
    _need(_nat(stamp) and last < stamp <= through and raw.tag.end_ns <= stamp
          and (s.clock != 'model_end' or stamp == raw.tag.end_ns), ('delivery clock', i))
    _need(type(raw.slots) is bytes and len(raw.slots) == N*SLOT.size
          and type(raw.hits) is bytes and len(raw.hits) == checked.counts[2]*HIT.size
          and sha256(raw.slots).hexdigest() == checked.slots_sha
          and sha256(raw.hits).hexdigest() == checked.hits_sha, ('changed bytes', i))


def _key(xyz, shift):
    # Local bijection only. No interpretation as an external reference code.
    value = 0
    for x in xyz:
        u = (x - shift)/.2 + .5
        n = round(u)
        k = (n if abs(u-n) <= 1.e-10 else math.floor(u)) + (1 << 20)
        _need(0 <= k < (1 << 21), 'unrepresentable phase coordinate')
        value = (value << 21) | k
    return value


def _packet(raw, checked):
    distinct = (set(), set())
    counts = [0, 0, 0]
    offset = beam = -1
    cursor = 0
    for b, t, kind, d in SLOT.iter_unpack(raw.slots):
        _need(beam < b < 57600 and offset < t < TICK and kind < 3, 'slot order')
        beam, offset = b, t
        counts[kind] += 1
        if kind == 0:
            _need(pack('<d', d) == bytes(8), 'miss with distance')
            continue
        _need(math.isfinite(d) and 0. <= d <= 15. and (d < .2) == (kind == 1),
              'near or retained classification')
        if kind == 1:
            continue
        _need(cursor+HIT.size <= len(raw.hits), 'missing retained return')
        x, y, z, bid, tau, ox, oy, oz, hit_d = HIT.unpack_from(raw.hits, cursor)
        _need((bid, tau) == (b, t) and hit_d == d and
              all(map(math.isfinite, (x, y, z, ox, oy, oz))), 'row order, range or point')
        cursor += HIT.size
        for keys, shift in zip(distinct, (0., .1), strict=True):
            keys.add(_key((x, y, z), shift))
    _need(cursor == len(raw.hits) and tuple(counts) == checked.counts,
          'extra return or slot totals')
    return distinct


class _Seen:
    """P78's disjoint runs, using uint64 arrays instead of importing its native stack."""
    def __init__(self):
        self.runs = {}
        self.total = 0

    def add(self, keys):
        new = []
        for key in keys:
            for run in self.runs.values():
                i = bisect_left(run, key)
                if i < len(run) and run[i] == key:
                    break
            else:
                new.append(key)
        n = len(new)
        if n:
            buf, level = array('Q', sorted(new)), 0
            while level in self.runs:
                buf = array('Q', merge(buf, self.runs.pop(level)))
                level += 1
            self.runs[level] = buf
            self.total += n
        return n


def _curve(phase, rows, stop):
    first, area = [], 0
    for p in rows:
        if p.new:
            first.append((p.cumulative-p.new+1, p.cumulative, p.delivery_ns))
            area += p.new * (stop-p.delivery_ns)
    initial = rows[0].new if rows else None
    final = rows[-1].cumulative if rows else None
    return Curve103(phase, tuple(rows), initial, final-initial if rows else None,
                    final, area if rows else None, tuple(first), (final or 0)+1, NO_REF)


def summarize103(scope, end, checked, packets):
    """One closed exploration prefix. No speculative, return or unreviewed inputs.
    checked and packets are separate, finite, already clipped streams in original order.
    """
    through = _header(scope, end)
    parent, last, root = scope.initial_chain, 0, None
    chains = {parent}
    bases = set()
    seen, rows = (_Seen(), _Seen()), ([], [])
    for i, check, raw in zip(range(end.delivered), checked, packets, strict=True):
        _bind(scope, i, parent, last, through, raw, check)
        _need(check.next_chain not in chains and raw.tag.basis not in bases,
              ('reused occurrence', i))
        chains.add(check.next_chain)
        bases.add(raw.tag.basis)
        distinct = _packet(raw, check)
        if i == 0:
            root = (check.slots_sha, check.hits_sha)
        last = check.delivery_ns
        for history, seq, keys in zip(seen, rows, distinct, strict=True):
            n = history.add(keys)
            hits = check.counts[2]
            seq.append(Point103(i, raw.tag.end_ns, last, hits, hits-len(keys),
                                len(keys)-n, n, history.total))
        parent = check.next_chain
    _need(parent == end.last_chain, 'unmatched terminal cursor')
    return Arm103(scope, end, through, root, tuple(
        _curve(phase, seq, through) for phase, seq in zip(PHASES, rows, strict=True)))


def first103(curve, k):
    """Raw count rank only, no reference or implicit target count."""
    _need(type(curve) is Curve103 and type(k) is int and k > 0, 'rank')
    for low, high, time in curve.first_bands:
        if low <= k <= high:
            return time
    return None


def _relation(a, b):
    return 'left' if a > b else 'right' if a < b else 'equal'


def _group(rows, low, high, label):
    if rows and rows[-1][2] == label:
        rows[-1] = (rows[-1][0], high, label)
    else:
        rows.append((low, high, label))


def _compare(a, b, stop):
    # Each event applies at the timestamp, including an event at the cutoff.
    totals, area, event = [0, 0], [0, 0], {}
    boundaries = {0}
    for j, curve in enumerate((a, b)):
        for p in curve.points:
            if p.delivery_ns > stop:
                break
            event.setdefault(p.delivery_ns, []).append((j, p.cumulative))
            area[j] += p.new*(stop-p.delivery_ns)
            if p.new:
                boundaries.add(p.cumulative)
    trace = []
    leaders = set()
    for t in sorted({0, stop, *event}):
        for j, value in event.get(t, ()):
            totals[j] = value
        side = _relation(*totals)
        if side != 'equal':
            leaders.add(side)
        trace.append((t, *totals, side))
    bands = []
    edges = sorted(boundaries)
    for lo, hi in zip(edges, edges[1:]):
        x, y = first103(a, hi), first103(b, hi)
        if x is not None and x > stop:
            x = None
        if y is not None and y > stop:
            y = None
        if x is None:
            rel = 'neither' if y is None else 'right_only'
        elif y is None:
            rel = 'left_only'
        else:
            rel = _relation(y, x)
        _group(bands, lo+1, hi, rel)
    # Open-ended integer query domain. This is NOT a denominator.
    _group(bands, edges[-1]+1, None, 'neither')
    relation = 'crossing' if len(leaders) == 2 else next(iter(leaders), 'equal')
    return dict(phase=a.phase, through_ns=stop, raw_relation=relation,
                events=tuple(trace), common_area_key_ns=tuple(area),
                common_raw=tuple(totals), first_relation=tuple(bands))


def compare103(left, right):
    """Paired raw-count diagnostics only, with no success verdict on censored trials."""
    _need(type(left) is type(right) is Arm103, 'model arms')
    a, b = left.scope, right.scope
    _need(a.arm != b.arm and a.domain != b.domain and a.initial_chain != b.initial_chain
          and (a.profile, a.context, a.budget, a.clock) ==
              (b.profile, b.context, b.budget, b.clock), 'not a like-for-like pair')
    if not left.root_fingerprint or not right.root_fingerprint:
        return dict(status='no_common_root', phases=None)
    _need(left.root_fingerprint == right.root_fingerprint, 'different first observation')
    stop = min(left.through_ns, right.through_ns)
    if any(x.curves[0].points[0].delivery_ns > stop for x in (left, right)):
        return dict(status='no_common_delivered_prefix', phases=None)
    full = left.end.reason == right.end.reason == 'complete'
    return dict(status='complete' if full else 'prefix_only',
                phases=tuple(_compare(x, y, stop) for x, y in
                             zip(left.curves, right.curves, strict=True)))
