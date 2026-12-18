"""Post-run arithmetic on independently admitted counters. No source authentication.

Per packet: (zero_based_index, physical_end_ns, elapsed_delivery_ns,
             (main_new_inside, main_new_outside), (shift_new_inside, shift_new_outside)).
For an unbound phase use (None, raw_new) instead. Inside/outside are disjoint
new 3-D identities, deduplicated by a separate admissible judge. No forecasts.
"""
from dataclasses import dataclass
from itertools import product
from typing import NamedTuple

TICK = 100_000_000
BUDGET = 2400
PHASES = ('main', 'shift')
SCENES = ('indoor', 'tunnel')
NAV = ('cheapest_arrival', 'n95', 'layered', 'cold')
STRATEGY = ('rate', 'e91', 'cumulative', 'ordinary')
SLOTS = tuple(product(SCENES, NAV, STRATEGY))
STOP = frozenset(('complete', 'no_action', 'timeout', 'declared', 'collision',
                  'unpaid', 'guard', 'unverified', 'error', 'lost', 'unknown'))


def require(test, reason):
    if not test:
        raise ValueError(reason)


def count(n):
    return type(n) is int and n >= 0


def sha(h):
    return type(h) is str and len(h) == 64 and all(c in '0123456789abcdef' for c in h)


class Domain(NamedTuple):
    # The commit covers the effective key definition, origin, phase and sampling.
    commit: str
    size: int


@dataclass(frozen=True)
class Frame:
    index: int
    end: int
    elapsed: int
    main: tuple
    shift: tuple


@dataclass(frozen=True)
class Curve:
    phase: str
    domain: object
    clock: str
    cutoff: int
    through: int
    complete: bool
    # (delivery_ns, cumulative raw, cumulative inside, cumulative outside)
    points: tuple
    area_key_ns: object
    discrete_q: object
    fraction: object

    def first(self):
        """Return exact inclusive intervals [lo,hi] of T(k), None for not reached."""
        if self.domain is None:
            return None
        result = []
        previous = 0
        for stamp, _, inside, _ in self.points:
            if inside > previous:
                result.append((previous + 1, inside, stamp))
            previous = inside
        if previous < self.domain.size:
            result.append((previous + 1, self.domain.size, None))
        return tuple(result)


@dataclass(frozen=True)
class Arm:
    slot: tuple
    run: str
    context: str
    method: str
    reason: str
    frames: int
    curves: tuple
    # No inference of real exposure or safety from empty counters.
    def curve(self, phase, clock):
        return next(c for c in self.curves if c.phase == phase and c.clock == clock)


def summarize(*, slot, run, context, method, domains, frames, reason):
    """Pure BSL arithmetic, not the short-trial scorer or a credential verifier.

    All frames belong to one original run. The upstream independent collector
    binds the two histories by occurrence, source, arm and root before this call.
    """
    require(type(slot) is tuple and slot in SLOTS, 'slot')
    require(type(run) is str and bool(run) and sha(context) and sha(method), 'binding')
    require(type(domains) is tuple and len(domains) == 2, 'phase count')
    for d in domains:
        require(d is None or (type(d) is Domain and sha(d.commit) and
                              count(d.size) and d.size > 0), 'domain')
    require(None in domains or domains[0].commit != domains[1].commit, 'phase collision')
    require(type(reason) is str and reason in STOP, 'termination')
    a = [[], []]
    raw = [0, 0]
    inside = [0, 0]
    elapsed = 0
    for i, f in enumerate(frames):
        require(i < BUDGET and type(f) is Frame and count(f.index) and f.index == i, 'order')
        require(count(f.end) and f.end == (i + 1) * TICK, 'simulation clock')
        require(count(f.elapsed) and f.elapsed > elapsed, 'delivery order')
        elapsed = f.elapsed
        for n, (d, record) in enumerate(zip(domains, (f.main, f.shift))):
            require(type(record) is tuple and len(record) == 2, 'record')
            hit, other = record
            require(count(other) and (hit is None if d is None else count(hit)), 'hits')
            raw[n] += (hit or 0) + other
            inside[n] += hit or 0
            require(d is None or inside[n] <= d.size, 'overflow')
            a[n].append((f.end, elapsed, raw[n],
                         inside[n] if d else None, raw[n] - inside[n] if d else None))
    length = len(a[0])
    require(reason != 'complete' or length == BUDGET, 'missing frames')
    curves = []
    cutoff = BUDGET * TICK
    for n, d in enumerate(domains):
        for column, clock in enumerate(('physical', 'elapsed')):
            pts = tuple((p[column], *p[2:]) for p in a[n] if p[column] <= cutoff)
            through = min(cutoff, a[n][-1][column]) if length else 0
            # A failure retains all previously observed values but never receives
            # a completed arm score. The elapsed curve must actually cover the horizon.
            full = reason == 'complete' and through == cutoff
            area = ratio = discrete = None
            if full and d is not None:
                area = sum((end - p[0]) * p[2] for p, end in zip(
                    pts, [x[0] for x in pts[1:]] + [cutoff]))
                ratio = (pts[-1][2] if pts else 0, d.size)
                if clock == 'physical':
                    discrete = (sum(p[2] for p in pts), BUDGET * d.size)
            curves.append(Curve(PHASES[n], d, clock, cutoff, through, full, pts,
                                area, discrete, ratio))
    return Arm(slot, run, context, method, reason, length, tuple(curves))


def _first_compare(a, b, stop):
    """Merge first-hit intervals without O(|reference|) expansion."""
    x, y = a.first(), b.first()
    i = j = 0
    lo = 1
    groups = []
    while i < len(x) and j < len(y):
        hi = min(x[i][1], y[j][1])
        tx, ty = x[i][2], y[j][2]
        tx = tx if tx is not None and tx <= stop else None
        ty = ty if ty is not None and ty <= stop else None
        if tx is None:
            relation = 'neither' if ty is None else 'right_only'
        elif ty is None:
            relation = 'left_only'
        else:
            relation = 'left' if tx < ty else 'right' if ty < tx else 'equal'
        if groups and relation == groups[-1][2]:
            groups[-1] = (groups[-1][0], hi, relation)
        else:
            groups.append((lo, hi, relation))
        i += x[i][1] == hi
        j += y[j][1] == hi
        lo = hi + 1
    require(lo == a.domain.size + 1, 'interval partition')
    return tuple(groups)


def compare(left, right, phase, clock):
    """Separate terminal, dominance and all first-hit ranking reversals."""
    require(type(left) is Arm and type(right) is Arm and left.run != right.run, 'duplicate')
    require(left.slot != right.slot and left.slot[0] == right.slot[0]
            and left.context == right.context, 'task mismatch')
    require(phase in PHASES and clock in ('physical', 'elapsed'), 'axis')
    a, b = left.curve(phase, clock), right.curve(phase, clock)
    require(a.domain is not None and a.domain == b.domain, 'unbound or different reference')
    stop = min(a.through, b.through)
    full = a.complete and b.complete
    if not stop:
        return dict(status='no_common_exposure', through_ns=0, verdict=None, first=None)
    points = sorted({0, stop} | {p[0] for c in (a, b) for p in c.points if p[0] <= stop})
    last = [0, 0]
    idx = [0, 0]
    both = []
    for t in points:
        for j, c in enumerate((a, b)):
            while idx[j] < len(c.points) and c.points[idx[j]][0] <= t:
                last[j] = c.points[idx[j]][2]
                idx[j] += 1
        both.append((t, *last))
    left_leads = any(x > y for _, x, y in both)
    right_leads = any(x < y for _, x, y in both)
    side = ('crossing' if left_leads and right_leads else
            'left' if left_leads else 'right' if right_leads else 'equal')
    return dict(status='complete' if full else 'prefix', through_ns=stop,
                verdict=side if full else None, prefix_relation=side,
                first=_first_compare(a, b, stop), both=tuple(both),
                terminal_delta=last[0]-last[1] if full else None)


def matrix(arms):
    """Keep all 32 planned slots, including missing arms and failed prefixes."""
    rows = dict.fromkeys(SLOTS)
    seen, roots, versions, references = set(), {}, {}, {}
    for arm in arms:
        require(type(arm) is Arm and arm.slot in rows and rows[arm.slot] is None
                and arm.run not in seen, 'repeat')
        scene, nav, strategy = arm.slot
        require(roots.setdefault(scene, arm.context) == arm.context, 'context')
        require(versions.setdefault((nav, strategy), arm.method) == arm.method, 'method')
        for phase in PHASES:
            d = arm.curve(phase, 'physical').domain
            if d is not None:
                require(references.setdefault((scene, phase), d) == d, 'reference')
        rows[arm.slot] = arm
        seen.add(arm.run)
    return rows
