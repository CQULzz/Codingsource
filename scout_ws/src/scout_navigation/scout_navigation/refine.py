"""Optional, bounded refinements for the sparse roadmap. No ROS imports.

The default online planner remains Roadmap. A failed coarse closed set is not a
physical veto. Refine only the unresolved connection and replay every candidate.
"""
from functools import lru_cache
from heapq import heappop, heappush
from math import ceil

from . import lattice as T
from .connect import hit, quick, spin
from .roadmap import Roadmap


@lru_cache(256)
def _turn_prices(h, k):
    # Reverse motion can follow either sign of every one of eight axes.
    single, pairs = [], []
    for i in range(8):
        a,b = T.V[i]
        price = T.ns(i,"F")
        turn = min(spin(h,x)+spin(x,k) for x in (i,i+8))
        single.append((a,b,price,turn))
        for j in range(i+1,8):
            c,d = T.V[j]
            det = a*d-b*c
            via = min(spin(x,y)+min(spin(h,x)+spin(y,k),spin(h,y)+spin(x,k))
                      for x in (i,i+8) for y in (j,j+8))
            pairs.append((i,j,price,T.ns(j,"F"),det,via))
    return tuple(single), tuple(pairs)


def turn_bound(u, t):
    """Relax obstacle-free motion to fractional runs along the visited axes.

    For any allowed axis set, minimizing translation cost under the two
    displacement equalities has a basic optimum with at most two signed runs.
    Visiting just those axes cannot cost more rotation than visiting the whole
    set. Minimize over all singles/pairs, using integer division downward.
    """
    dx, dy = t[0]-u[0], t[1]-u[1]
    if not dx and not dy:
        return spin(u[2],t[2])
    axes, pairs = _turn_prices(u[2],t[2])
    cross = [abs(dx*b-dy*a) for a,b,_,_ in axes]
    best = 10**30
    for i,(a,b,price,turn) in enumerate(axes):
        if not cross[i]:
            best = turn + price * (abs(dx//a) if a else abs(dy//b))
            break
    for i,j,pi,pj,det,turn in pairs:
        if turn < best:
            value = turn + (cross[j]*pi+cross[i]*pj)//det
            if value < best:
                best = value
    return best


def fine_search(layer, start, target, cap, incumbent=None):
    """4 cm A* with exact labels, bounded terminal shots and a verified incumbent.

    Reopen improved gear-aware labels. A shot supplies an upper bound only. Search
    continues until the frontier proves this bound or the expansion cap is met.
    Feasibility repair without an incumbent stops at the first certified route.
    """
    best, labels = incumbent, {start:0}
    q = [(turn_bound(start,target), 0, 0, start, "")]
    pops = checks = shots = serial = improvements = 0

    def done(reason):
        return best, dict(status=reason, cap=cap, pops=pops, shots=shots, checked=checks,
                          labels=len(labels), improvements=improvements)

    while q:
        f, neg, _, u, word = heappop(q)
        g = -neg
        if g != labels[u]:
            continue
        if best is not None and f >= best[0]:
            return done("bound_proven")
        if hit(u,target):
            best = g, word
            improvements += 1
            return done("goal")
        if pops >= cap:
            return done("budget")
        pops += 1
        if (u[0]-target[0])*(u[1]-target[1]) == 0 or pops%8 == 1:
            shot, stats = quick(layer,u,target,elbows=False,limit=6)
            checks += stats["atom_checks"]
            shots += stats["tried"]
            if shot and (best is None or g+shot[0] < best[0]):
                best = g+shot[0], word+"".join(shot[1])
                improvements += 1
                if incumbent is None:
                    return done("shot")
        for c in T.CMDS:
            checks += 1
            if not layer.ok(u,c):
                continue
            v = T.next_state(u,c)
            nd = g + T.ns(u[2],c)
            if nd >= labels.get(v,10**30):
                continue
            nf = nd + turn_bound(v,target)
            if best is not None and nf >= best[0]:
                continue
            serial += 1
            labels[v] = nd
            heappush(q,(nf,-nd,serial,v,word+c))
    return done("bound_proven" if best is not None else "exhausted")


class RepairRoadmap(Roadmap):
    """An experimental option. Never mix failed 8 cm labels with exact 4 cm states."""
    def _connect(self, s, t, hybrid_cap):
        edge = super()._connect(s,t,hybrid_cap)
        if not edge or edge["ok"]:
            return edge
        coarse = edge["hybrid"]
        left = hybrid_cap - coarse["pops"]
        # Budget exhaustion alone is not an alias witness. The physical gates
        # remain unmodified; the finer closed set can try other measured poses.
        if not (left > 0 and coarse["status"] == "binned_exhausted" and coarse["aliases"]):
            return edge
        result, report = fine_search(self.layer,s,t,left)
        edge["refinement"] = report
        if result:
            price, word = result
            proof = self.layer.replay(s,word,audit=True)
            if not (proof["ok"] and hit(proof["end"],t) and proof["ns"] == price):
                raise AssertionError("invalid refined edge")
            edge.update(ok=True, word=word, end=proof["end"], ns=price, margin=proof["margin"])
        return edge


class RefinedRoadmap(RepairRoadmap):
    """Opt in separately to spending unused blocks on improving verified routes."""
    def plan(self, goal, *, start=None, max_edges=36, max_hybrid=5,
             hybrid_cap=400, astar_cap=3500):
        plan = super().plan(goal, start=start, max_edges=max_edges, max_hybrid=max_hybrid,
                            hybrid_cap=hybrid_cap, astar_cap=astar_cap)
        stats = plan["stats"]
        if not plan["ok"] or stats.get("cache_hit"):
            return plan
        blocks = max_hybrid - stats["hybrid_calls"]
        if blocks <= 0 or hybrid_cap <= 0 or stats["connected"] >= max_edges:
            return plan
        s,t = plan["start"],plan["goal"]
        old = plan["ns"], plan["word"]
        # Spend only unused search blocks. A continued frontier uses one block
        # for each started group of hybrid_cap new expansions.
        candidate, report = fine_search(self.layer,s,t,blocks*hybrid_cap,old)
        report.update(initial_ns=old[0], final_ns=candidate[0],
                      blocks=ceil(report["pops"]/hybrid_cap))
        stats = dict(stats, quality=report)
        stats["hybrid_calls"] += report["blocks"]
        stats["connected"] += int(bool(report["pops"]))
        plan = dict(plan, stats=stats)
        if candidate[0] < old[0]:
            ns, word = candidate
            proof = self.layer.replay(s,word,audit=True)
            if not (proof["ok"] and proof["ns"] == ns and hit(proof["end"],t)):
                raise AssertionError("replacement failed full route verification")
            edge = dict(method="refined", version=self.version, start=s,target=t,
                        word=word, ok=True, end=proof["end"], ns=ns, margin=proof["margin"])
            plan.update(word=word, segments=[edge], waypoints=[s,proof["end"]],
                        **{k:proof[k] for k in ("ns","end","margin","prior_checks")})
        self.solution[s,t] = plan.copy()
        return plan
