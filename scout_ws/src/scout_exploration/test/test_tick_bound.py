"""Counterexample checks for the second-leg tick bound, without a map or ROS."""
from collections import Counter
from functools import lru_cache
from heapq import heappop, heappush
import json
from math import atan2, hypot
from pathlib import Path

if __package__:
    from .tick_bound import lower_ticks
else:
    from tick_bound import lower_ticks


DATA = Path(__file__).resolve().parents[3] / "evidence" / "exploration"
# Quarter-turn replication gives the 16 primitive directions in counterclockwise order.
V = [(1, 0), (2, 1), (1, 1), (1, 2)]
for _ in range(3):
    V.extend([(-y, x) for x, y in V[-4:]])


def _frames(remaining, cap, tol):
    """Consume this atom only. The next waypoint gets its own first tick."""
    n = 0
    while remaining > tol:
        remaining -= min(remaining, cap)
        n += 1
    return n


@lru_cache(None)
def _atom(h, cmd):
    x, y = V[h]
    if cmd in "+-":
        k = (h + (1 if cmd == "+" else -1)) % 16
        a, b = V[k]
        # Dot and cross products avoid taking a raw difference across +/-pi.
        angle = atan2(abs(x*b-y*a), x*a+y*b)
        return 0, 0, k, _frames(angle, .12, 1.e-6)
    assert cmd in "FR"
    sign = 1 if cmd == "F" else -1
    return sign*x, sign*y, h, _frames(hypot(x, y)/25, .06, 1.e-5)


def _word(start, word):
    x, y, h, g = start
    ticks = 1
    for cmd in word:
        dx, dy, h, n = _atom(h, cmd)
        x, y, ticks = x+dx, y+dy, ticks+n
        if cmd in "FR":
            g = 1 if cmd == "F" else -1
    return (x, y, h, g), ticks


def _exact(h):
    """Dijkstra on the infinite obstacle-free XY-heading lattice.

    Terminal gear is free, and neither action costs nor available actions depend
    on the incoming gear. Only the targets are cropped, never the search space.
    """
    start = (0, 0, h)
    queue = [(0, start)]
    best = {start: 0}
    results = {}
    while len(results) < 25*16:
        cost, u = heappop(queue)
        if cost != best[u]:
            continue
        x, y, a = u
        if abs(x) <= 2 and abs(y) <= 2:
            results[u] = cost+1
        for cmd in "FR+-":
            dx, dy, k, dt = _atom(a, cmd)
            v = (x+dx, y+dy, k)
            if cost+dt < best.get(v, float("inf")):
                best[v] = cost+dt
                heappush(queue, (cost+dt, v))
    return results


def test_obstacle_free_exact_costs():
    gaps = Counter()
    # Quarter-turn symmetry cuts the oracle to four Dijkstra searches.
    for h in range(4):
        exact = _exact(h)
        if h == 1:
            assert exact[1, 0, 3] == 10
        for (x, y, k), optimum in exact.items():
            for rotation in (0, 4, 8, 12):
                start = (-9, 13, h+rotation, 0)
                goal = (x-9, y+13, (k+rotation) % 16, None)
                estimate = lower_ticks(start, goal)
                assert type(estimate) is int and 1 <= estimate <= optimum, (start, goal, estimate, optimum)
                gaps[optimum-estimate] += 1
                x, y = -y, x
    assert sum(gaps.values()) == 6400
    # A nonintegral mixture of heading 1 forwards and heading 3 backwards
    # attains (1, 0) in two relaxed translation ticks, versus three integral.
    assert lower_ticks((0, 0, 1, 1), (1, 0, 3, None)) == 9
    assert gaps[0] and sum(gaps.values()) > gaps[0]
    print("Exact Dijkstra minus bound (ticks), 6400 targets:", dict(sorted(gaps.items())))
    print("Strict relaxation (0,0,1) -> (1,0,3): bound 9, exact 10, including one acknowledgement")


def test_atom_tails_reversals_and_arrival():
    for h, (x, y) in enumerate(V):
        for incoming in (-1, 0, 1, None):
            for terminal in (-1, 0, 1, None):
                start = (0, 0, h, incoming)
                assert lower_ticks(start, (0, 0, h, terminal)) == 1
                for sign in (-1, 1):
                    for count in (1, 3, 7):
                        end = (sign*count*x, sign*count*y, h, terminal)
                        # Each primitive advances at most one cell per frame
                        # in either coordinate. A straight word meets that limit.
                        assert lower_ticks(start, end) == 1 + count*max(abs(x), abs(y))
                    k = (h+sign) % 16
                    pivot = _atom(h, "+" if sign == 1 else "-")[3]
                    assert lower_ticks(start, (0, 0, k, terminal)) == 1+pivot
    assert lower_ticks((0, 0, 8, 1), (0, 0, 9, -1)) == 5
    assert lower_ticks((0, 0, 9, -1), (0, 0, 8, 1)) == 5
    s = (0, 0, 1, -1)
    u, a = _word(s, "FFF")
    v, b = _word(u, "RRR")
    assert v == s and a == b == 7 and a+b == _word(s, "FFFRRR")[1]+1
    assert lower_ticks(s, u)+lower_ticks(u, v) == a+b
    # No combining four 4-cm atoms into three 6-cm controller steps.
    assert lower_ticks((0, 0, 0, 0), (4, 0, 0, None)) == 5


def test_captured_routes():
    """Include over-budget and losing words. No claim that geometric words are safe."""
    path = DATA / "frozen87_recheck.jsonl"
    if not path.exists():
        import pytest
        pytest.skip("Requires the paired Indoor v1..87 capture audit")
    stats = Counter()
    for record in map(json.loads, path.read_text().splitlines()):
        assert record["matched_frozen_winner"] and record["on_grid"]
        for row in record["fixed_audit"]["routes_scored"]:
            u, v = tuple(row["first"]), row["next_goal"]
            if v is None:
                continue
            end, n = _word(u, row["next_word"])
            assert end[:3] == tuple(v[:3])
            first = next(r for r in record["fixed_audit"]["routes_scored"]
                         if r["first"] == row["first"] and not r["next_goal"])
            assert first["first_word"] == row["first_word"] and first["ticks"]+n == row["ticks"]
            bound = lower_ticks(u, tuple(v))
            assert 1 <= bound <= n, (record["version"], u, v, bound, n)
            assert bound == lower_ticks(u, end)
            stats["geometric" if row["approximate"] else "verified"] += 1
            if row["ticks"] > 150:
                stats["over_budget"] += 1
            if first["ticks"]+bound > 150:
                assert row["ticks"] > 150
                stats["excluded_by_bound"] += 1
    assert stats["verified"] == 12 and stats["geometric"] > 0
    print("Paired Indoor v1..87 second legs:", dict(stats))
