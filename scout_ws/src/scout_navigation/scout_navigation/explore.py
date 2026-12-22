"""Receding-horizon frontier service using only the current task map."""
from functools import lru_cache
from math import atan2, cos, hypot, pi, sin

from .roadmap import Roadmap, _angle
from .terrain import T


@lru_cache(8)
def _rays(radius, count):
    """Conservative grid traversal. A corner crossing touches both side cells."""
    fan = []
    for i in range(count):
        a = 2*pi*i/count
        dx, dy = cos(a), sin(a)
        ix, iy = (1 if dx >= 0 else -1), (1 if dy >= 0 else -1)
        sx = 1/abs(dx) if abs(dx) > 1e-12 else float("inf")
        sy = 1/abs(dy) if abs(dy) > 1e-12 else float("inf")
        tx, ty, x, y, ray = sx/2, sy/2, 0, 0, []
        while min(tx, ty) <= radius:
            if abs(tx-ty) < 1e-9:
                ray.append(((x+ix, y), (x, y+iy)))
                x, y, tx, ty = x+ix, y+iy, tx+sx, ty+sy
            elif tx < ty:
                x, tx = x+ix, tx+sx
            else:
                y, ty = y+iy, ty+sy
            ray.append(((x, y),))
        fan.append(tuple(ray))
    return tuple(fan)


def frontier(m, xy, radius=60, rays=96):
    """Predict visible first unknown cells. No look-through, no simulated map access."""
    x, y = xy
    gain = set()
    for ray in _rays(radius, rays):
        for group in ray:
            points = [(x+i, y+j) for i, j in group]
            if any(q in m.veto for q in points):
                break
            missing = [q for q in points if q not in m.direct]
            if missing:
                gain.update(q for q in missing if q not in m.seen)
                break
    return frozenset(gain)


class Explorer:
    def __init__(self, mission):
        self.m = mission
        self.graph = Roadmap(mission)

    def decide(self, *, policy="pair", budget_ns=15_000_000_000, sense_ns=100_000_000,
               shortlist=4, heading_options=2):
        """One stop or a feasible ordered pair. Return the first leg only for feedback.
        sense_ns is a nominal capture cost. No future scan is supplied to this function.
        """
        if (policy not in ("pair", "gain", "rate") or type(budget_ns) is not int
                or budget_ns <= 0 or type(sense_ns) is not int or sense_ns < 0
                or shortlist < 1 or heading_options < 1):
            raise ValueError("bad policy, budget or shortlist")
        g, m = self.graph, self.m
        g.refresh()
        root = m.root
        out = dict(task=m.task, version=m.version, root=root, policy=policy,
                   observed=len(m.seen), budget_ns=budget_ns, sense_ns=sense_ns,
                   candidates=[], failures=[], continuation_trials=0)
        if not m.layer.ok(root):
            return dict(out, status="unsafe_root", plan=None, why=m.layer.why(root, "S"))
        gains, sites = {}, []
        for xy, heads, _ in g.sites.values():
            x, y = xy
            dist = hypot(x-root[0], y-root[1])
            if not dist:
                continue
            gains[xy] = frontier(m, xy)
            if not gains[xy]:
                continue
            bearing = atan2(y-root[1], x-root[0])
            # Include a departure pointing outwards and, if possible, a reverse approach.
            options = []
            for yaw in (bearing, bearing+pi, T.TH[root[2]]):
                h = min(heads, key=lambda a: (_angle(T.TH[a], yaw), a))
                if h not in options:
                    options.append(h)
            sites.append((xy not in g.unvisited, -len(gains[xy]), dist, xy,
                          options[:heading_options]))

        plans, ports = [], []
        for _, _, _, xy, heads in sorted(sites)[:shortlist]:
            for h in heads:
                t = (*xy, h, None)
                ports.append(t)
                leg = g.plan(t)
                if not leg["ok"] or leg["ns"]+sense_ns > budget_ns:
                    out["failures"].append(dict(goal=t, status=leg["status"] if not leg["ok"]
                                                else "time_budget", stats=leg["stats"]))
                    continue
                plans.append(leg)
        if not plans:
            return dict(out, status="no_verified_service" if sites else "no_predicted_frontier",
                        plan=None)

        # Build the same one-leg menu for all policies. A second leg must itself replay
        # from the FIRST leg's actual arrival gear, not from the current root.
        best = None
        for leg in plans:
            u = leg["end"]
            first = gains[u[:2]]
            dt = leg["ns"] + sense_ns
            value = len(first) if policy == "gain" else len(first)*1e9/dt
            row = dict(goal=leg["goal"], end=u, gain=len(first), ns=dt,
                       predicted_union=len(first), total_ns=dt, score=value, next_goal=None)
            if policy == "pair":
                for v in ports:
                    other = gains[v[:2]] - first
                    if not other or dt+sense_ns >= budget_ns:
                        continue
                    out["continuation_trials"] += 1
                    follow = g.plan(v, start=u)
                    if not follow["ok"]:
                        out["failures"].append(dict(start=u, goal=v, status=follow["status"],
                                                    stats=follow["stats"]))
                        continue
                    total = dt + follow["ns"] + sense_ns
                    score = (len(first)+len(other))*1e9/total
                    if total <= budget_ns and score > row["score"]:
                        row.update(score=score, next_goal=v, total_ns=total,
                                   predicted_union=len(first)+len(other),
                                   next_word=follow["word"])
            out["candidates"].append(row)
            key = (-row["score"], dt, -leg["margin"], u)
            if best is None or key < best[0]:
                best = key, row, leg
        return dict(out, status="selected", choice=best[1], plan=best[2])
