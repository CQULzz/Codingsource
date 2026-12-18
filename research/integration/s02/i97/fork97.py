"""I97. Pure pre-decision diagnostic, never a motion or visibility certificate.

Only for an externally verified I87-format menu of eligible flat words plus
their one-packet decompositions. No collection, commands, policy imports or I/O.
"""
from fractions import Fraction
from hashlib import sha256
from math import isfinite
from itertools import combinations

T = 100_000_000


def _check(value, reason):
    if not value:
        raise ValueError(reason)


def _label(x):
    _check(type(x) is str and x, "empty_label")
    return x


def _ns(x):
    _check(type(x) is int and x >= 0, "clock")
    return x


def _num(x):
    _check(type(x) in (int, float) and isfinite(x), "nonfinite")
    return float(x)


def _pose(p):
    _check(len(p) == 4 and type(p[3]) is int and p[3] in (-1, 0, 1), "pose")
    return tuple(_num(x).hex() for x in p[:3]) + (p[3],)


def _tag(obj):
    # Only tuples of canonical ints, strings and rationals reach this function.
    return sha256(repr(obj).encode("ascii")).hexdigest()


def _packet(parts):
    prev = 0
    rates, literal = [], []
    for until, ds, yaw in parts:
        dt = _ns(until) - prev
        d, a = _num(ds), _num(yaw)
        _check(dt > 0 and until <= T and not (d and a), "fragment")
        literal.append((until, d.hex(), a.hex()))
        speed = (Fraction(d) / dt, Fraction(a) / dt)
        if rates and rates[-1][1] == speed:
            rates[-1] = (until, speed)
        else:
            rates.append((until, speed))
        prev = until
    _check(prev == T, "missing_end_or_stop")
    return tuple(literal), tuple(rates)


def _events(row, version, seen, cost):
    _check(row["version"] == version and row["ok"] is True, "foreign_or_ineligible")
    _check(_ns(row["cost_ns"]) == cost and cost > 0, "price")
    out = {}
    for t, k in row["events"]:
        _check(0 < _ns(t) <= cost and t % T == 0, "event_clock")
        _check(_label(k) not in seen and k not in out, "non_new_or_duplicate")
        out[k] = t
    return out


def _audit(request, control):
    _check(request["schema"] == "C71-choice-1", "schema")
    version = _label(request["version"])
    _pose(request["pose"])
    now, end = _ns(request["now_ns"]), _ns(request["budget_ns"])
    _check(now <= end and (end - now) % T == 0, "horizon")
    h = end - now
    seen = {_label(k) for k in request["seen"]}
    _check(len(seen) == len(request["seen"]), "seen")
    rows = request["candidates"]
    by_id = {_label(r["id"]): r for r in rows}
    _check(len(rows) == len(by_id) and set(control) == set(by_id), "denominator")
    paths, raw, times, costs, goals = {}, {}, {}, {}, {}
    for u, row in by_id.items():
        steps = tuple(_packet(p) for p in control[u])
        price = len(steps) * T
        _check(0 < price <= h, "word_horizon")
        raw[u] = tuple(p[0] for p in steps)
        paths[u] = tuple(p[1] for p in steps)
        goals[u], costs[u] = _pose(row["goal"]), price
        times[u] = _events(row, version, seen, price)

    parent = {}
    for u, row in by_id.items():
        for tail in row["tails"]:
            v = _label(tail["id"])
            _check(len(paths[u]) == 1 and v in by_id and v not in parent
                   and not tail["tails"], "decomposition")
            _check(raw[u] == raw[v][:1] and _pose(tail["goal"]) == goals[v],
                   "different_prefix_or_goal")
            extra = _events(tail, version, seen, costs[v] - T)
            joined = dict(times[u])
            for k, t in extra.items():
                joined.setdefault(k, T + t)
            _check(joined == times[v], "noncomposable_first_times")
            parent[v] = u
    _check(set(parent) == {u for u in by_id if costs[u] > T}, "missing_owner")
    # Same physical head with distinct literal subdivisions: report, never
    # assume bit-identical feedback. Compare exact rate functions before hashing.
    modes = ("ordinary", "v1", "cumulative", "rolling", "rate", "nearest")
    ranks = {m: [] for m in modes}
    area = {u: h * len(t) - sum(t.values()) for u, t in times.items()}
    for u, row in by_id.items():
        n, c = len(times[u]), costs[u]
        if n:
            for m, val in (("ordinary", area[u]), ("cumulative", n),
                           ("rate", Fraction(n, c)), ("nearest", -c)):
                ranks[m].append((val, c, u, None))
        for m in ("v1", "rolling"):
            def value(v):
                return area[v] if m == "v1" else len(times[v])
            # E79 favours no advisory tail on equal score, then shorter tail,
            # then tail ID. Outer ties use HEAD cost and head ID.
            opts = [(value(u), 0, "")] if n else []
            for tail in row["tails"]:
                v = tail["id"]
                if len(times[v]) > n:
                    opts.append((value(v), costs[v] - c, v))
            if opts:
                val, _, tid = min(opts, key=lambda z: (-z[0], z[1], z[2]))
                ranks[m].append((val, c, u, tid or None))

    winners, reps, summary = {}, {}, {}
    for m, pool in ranks.items():
        top = max((x[0] for x in pool), default=None)
        ties = sorted((c, u, v) for s, c, u, v in pool if s == top)
        winners[m] = {paths[u][0] for _, u, _ in ties}
        reps[m] = paths[ties[0][1]][0] if ties else None
        summary[m] = dict(
            score=None if top is None else [abs(top.numerator), top.denominator],
            # One canonical best continuation per tied E79 head, not all tails.
            heads=[dict(id=u, advisory=v, packet=_tag(paths[u][0]),
                        literal=_tag(raw[u][0]), first_piece=_tag(raw[u][0][0]),
                        forecast_count=len(times[v or u]), first_sum_ns=sum(times[v or u].values()),
                        plan_cost_ns=costs[v or u]) for _, u, v in ties],
            representative=ties[0][1] if ties else None,
            packets=sorted(_tag(k) for k in winners[m]))
    def relation(a, b):
        if not winners[a] or not winners[b]:
            return "no_service"
        if winners[a].isdisjoint(winners[b]):
            return "must_change_packet"
        if reps[a] != reps[b]:
            return "representatives_differ_overlap"
        return "same_representative_packet"

    forks = []
    for u, v in combinations(sorted(parent), 2):
        if paths[u][0] != paths[v][0] or paths[u] == paths[v]:
            continue
        first = next((i for i, (a, b) in enumerate(zip(paths[u], paths[v]), 1)
                      if a != b), None)
        # A shorter word expiring isn't an instruction to wait at a fork.
        left, right = times[u].keys() - times[v].keys(), times[v].keys() - times[u].keys()
        forks.append(dict(ids=[u, v], identical_first_literal=raw[u][0] == raw[v][0],
                          first_different_packet=first, different_goal=goals[u] != goals[v],
                          exclusive=[len(left), len(right)],
                          both_after_split=first is not None and
                          any(times[u][k] >= first*T for k in left) and
                          any(times[v][k] >= first*T for k in right)))
    return dict(status="composable", horizon_ns=h, flat=len(rows), decompositions=len(parent),
                empty=not rows, methods=summary, structural_pairs=forks,
                equal_optimal_packets=winners["ordinary"] == winners["v1"],
                equal_optimal_counts=winners["cumulative"] == winners["rolling"],
                versus_v1={m: relation("v1", m) for m in modes if m != "v1"})


def audit_menu(request, control):
    """Return diagnostics only. An invalid/incomplete page never proves exclusion."""
    try:
        return _audit(request, control)
    except (KeyError, TypeError, ValueError, IndexError, OverflowError) as exc:
        return dict(status="not_identified", reason=str(exc) if isinstance(exc, ValueError)
                    else type(exc).__name__)
