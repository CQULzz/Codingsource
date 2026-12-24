"""Sparse SE(2) roadmap with lazy, directed, gear-aware local certification."""
from collections import Counter, defaultdict
from functools import lru_cache
from heapq import heappop, heappush
from math import atan2, hypot, pi, remainder

import numpy as np

from .connect import quick, hybrid, turns
from .connect import lower
from .connect import hit
from .terrain import T, pose
from . import grid_backend
from .storage import SIZE, apron as tile_apron

SIDE = 24
LINK = 40
INF = 10**30


def tile(x, y):
    return (x + SIDE//2)//SIDE, (y + SIDE//2)//SIDE


def _sites(layer, ports=None, batch=None):
    # A genuine stop requires at least the inscribed disk of the body.
    # Rank by capped cross clearance, then distance to tile centre.
    # The capped horizontal/vertical run score is computed in the same 16-cell
    # halo across tile seams. A mask is eroded one cross arm at a time (not a disk).
    blocks = defaultdict(list)
    for (tx, ty), tile_data in layer.m.tiles.items():
        if not tile_data["direct"].any():
            continue
        if batch is not None and SIDE == 24:
            for ij, row in batch.rank((tx, ty)):
                blocks[ij].append(row)
            continue
        apron = tile_apron(layer.m.tiles, (tx, ty), "direct", 16)
        if ports is not None:
            ranked = ports.rank((tx, ty), apron, blocks)
            if ranked is None:
                continue
        if (grid_backend.ops is not None and SIZE == 128 and SIDE == 24
                and abs(tx) <= 2**40 and abs(ty) <= 2**40):
            rows = grid_backend.ops.rank_tile(apron, tx, ty)
            for ij, row in rows:
                blocks[ij].append(row)
            if ports is not None:
                ranked.extend(rows)
            continue
        arm = tile_data["direct"].copy()
        clear = np.zeros_like(arm, dtype=np.int8)
        for r in range(1, 17):
            arm &= apron[16-r:16-r+SIZE, 16:-16]
            arm &= apron[16+r:16+r+SIZE, 16:-16]
            arm &= apron[16:-16, 16-r:16-r+SIZE]
            arm &= apron[16:-16, 16+r:16+r+SIZE]
            if r >= 9:
                clear[arm] = r
        y, x = np.nonzero(clear)
        if not len(x):
            continue
        neg = -clear[y, x]
        x, y = x+tx*SIZE, y+ty*SIZE
        i, j = tile(x, y)
        d2 = (x-i*SIDE)**2 + (y-j*SIDE)**2
        order = np.lexsort((y, x, d2, neg, j, i))
        diff = (np.diff(i[order]) != 0) | (np.diff(j[order]) != 0)
        at = np.where(np.r_[True, diff], np.arange(len(order)), 0)
        keep = order[(np.arange(len(order)) - np.maximum.accumulate(at)) < 6]
        for k in keep.tolist():
            ij = int(i[k]), int(j[k])
            row = int(neg[k]), int(d2[k]), int(x[k]), int(y[k])
            blocks[ij].append(row)
            if ports is not None:
                ranked.append((ij, row))
    sites = {}
    for ij, rows in sorted(blocks.items()):
        for neg, _, x, y in sorted(rows)[:6]:
            # Keep heading ports, including diagonal-only passages.
            if batch is not None:
                heads = batch.heads((x, y))
            elif ports is not None:
                heads = ports.heads((x, y))
            else:
                heads = tuple(h for h in range(16) if layer.ok((x, y, h))
                              and any(layer.ok((x, y, h), c) for c in "FR+-"))
            if heads:
                sites[x, y] = ((x, y), heads, -neg)
                break
    return sites


def _contiguous(coords):
    ordered = sorted(coords)
    lo = hi = ordered[0]
    for value in ordered[1:]:
        if value != hi+1:
            yield lo, hi
            lo = value
        hi = value
    yield lo, hi


def _passages(layer, ports=None, batch=None):
    """Keep short openings that world tiling alone can miss, and their approaches."""
    # An aperture shorter than the circumscribed diameter can fit a straight
    # sweep without allowing a pivot. Use only observed, flanked free runs.
    width = 2*int(T.B/T.S+.5)+1
    radius = int(hypot(T.A, T.B)/T.S+.5)+1
    for vertical in (False, True):
        def point(u, v):
            return (v, u) if vertical else (u, v)
        axial = (4, 12) if vertical else (0, 8)
        groups = defaultdict(list)
        if batch is not None and 1 <= width < 2*radius <= 32:
            for u, a, b in batch.flanked(not vertical, width, 2*radius):
                groups[(a, b)].append(u)
        else:
            for u, a, b in layer.passage_runs(not vertical, width, 2*radius):
                if (width <= b-a+1 < 2*radius and point(u, a-1) in layer.m.veto
                        and point(u, b+1) in layer.m.veto):
                    groups[(a, b)].append(u)
        for (a, b), coords in sorted(groups.items()):
            # One midpoint per contiguous throat, plus the two pivot zones.
            for lo, hi in _contiguous(coords):
                for u in ((lo+hi)//2, lo-radius-1, hi+radius+1):
                    xy = point(u, (a+b)//2)
                    if xy not in layer.m.direct:
                        continue
                    if batch is not None:
                        heads = batch.heads(xy, axial)
                    elif ports is not None:
                        heads = ports.heads(xy, axial)
                    else:
                        heads = tuple(h for h in axial if layer.ok((*xy, h))
                                      and any(layer.ok((*xy, h), c) for c in "FR"))
                    if heads:
                        yield xy, heads, (b-a)//2


def _angle(a, b):
    return abs(remainder(a-b, 2*pi))


@lru_cache(maxsize=8192)
def _arrival_heads(dx, dy, heads):
    """Angles depend only on relative position and this version's heading list."""
    bearing = atan2(dy, dx)
    return tuple(min(heads, key=lambda h: (_angle(T.TH[h], yaw), h))
                 for yaw in (bearing, bearing+pi))


def _unvisited(sites, visits):
    """Only points in the same or a bordering bin can intersect the visit disk."""
    radius = hypot(T.A, T.B)+T.S/2**.5+.100001
    width = int(radius / T.S) + 1
    buckets = defaultdict(list)
    for x, y in visits:
        buckets[x//width, y//width].append((x, y))
    result = set()
    for x, y in sites:
        i, j = x//width, y//width
        if all(hypot(x-u, y-v)*T.S > radius
               for a in (i-1, i, i+1) for b in (j-1, j, j+1)
               for u, v in buckets.get((a, b), ())):
            result.add((x, y))
    return result


class Roadmap:
    """Materialize local arcs on demand. A provisional arc never authorizes motion."""
    def __init__(self, mission, *, passages=True, update_profile="full"):
        self.m = mission
        self.passages = passages
        if update_profile not in ("full", "incremental", "ports"):
            raise ValueError("update_profile must be full, incremental or ports")
        self.local_checks = self.port_index = None
        if update_profile == "ports":
            from .ports import PortIndex
            self.port_index = PortIndex()
        if update_profile == "incremental":
            from .updates import LocalChecks
            self.local_checks = LocalChecks()
        self._geometry = {}
        self.version = -1
        self.edges = {}
        self.refresh()

    def refresh(self):
        if not self.m.layer:
            raise ValueError("first observation required")
        if self.version == self.m.version:
            return
        self.layer = self.m.layer
        checks = self.local_checks.begin(self.layer) if self.local_checks else self.layer
        if self.port_index is not None:
            self.port_index.begin(self.layer)
        batch = grid_backend.batch_for(checks, self._geometry) if self.port_index is None else None
        self._geometry = batch.tiles if batch else {}
        self.sites = _sites(checks, self.port_index, batch)
        self.throats = set()
        if self.passages:
            for xy, heads, clearance in _passages(checks, self.port_index, batch):
                self.throats.add(xy)
                other = self.sites.get(xy, (xy, (), 0))[1]
                self.sites[xy] = (xy, tuple(sorted(set(other + heads))), clearance)
        self.bins = defaultdict(list)
        for xy, site in self.sites.items():
            self.bins[tile(*xy)].append(site)
        self.version = self.m.version
        self.feedback, self.previous = [], {}
        for (s, t), edge in self.edges.items():
            if not edge["ok"]:
                continue
            check = checks.replay(s, edge["word"], audit=True)
            if check["ok"]:
                self.previous[s, t] = edge["word"]
            self.feedback.append(dict(start=s, target=t, old_version=edge["version"],
                                      status="rechecked" if check["ok"] else "withdrawn",
                                      check=check))
        self.edges = {}
        self.neighbors = {}
        self.solution = {}
        if self.port_index is not None:
            self.unvisited = self.port_index.unvisited(self.sites)
            return
        self.unvisited = _unvisited(self.sites, self.m.visited)

    def bootstrap_sites(self):
        """Short, reversible observation poses. Never add these to the measured graph.

        Each port has a swept, certified approach, a further translation and a
        reverse route to this root. The score ranks present terrain support only.
        No prior cell enters coverage. No leg is dispatched by this function.
        """
        self.refresh()
        if hasattr(self, "_bootstrap") and self._bootstrap[0] == self.version:
            return self._bootstrap[1]
        out, proofs = {}, {}
        self.bootstrap_proofs = proofs
        self._bootstrap = self.version, out
        m, layer, s = self.m, self.layer, self.m.root
        if not m.prior or not m.direct or not layer.ok(s):
            return out
        # The entire body, HT reader and centre must stay inside the *fixed*
        # prior. A conservative inner disk filters all candidate centrelines.
        center = m.prior_center
        def inside(u):
            return hypot(u[0]*T.S-center[0], u[1]*T.S-center[1]) <= 3.-.69
        if not inside(s):
            return out
        # Use actual, current evidence only for ranking. Unknown-only sectors,
        # directions with no reversible transition, and pivots alone are excluded.
        a = np.asarray(list(m.direct), dtype=np.float32)
        rx, ry = a[:, 0]-s[0], a[:, 1]-s[1]
        local = rx*rx+ry*ry <= 52**2
        rx, ry = rx[local], ry[local]
        ranked = []
        for bearing, (dx, dy) in enumerate(T.V):
            pitch = hypot(dx, dy)
            along, lateral = (rx*dx+ry*dy)/pitch, abs(rx*dy-ry*dx)/pitch
            strip = along[(lateral <= 9.5) & (along > 0)]
            if not len(strip):
                continue
            for gear, step in ((1, "F"), (-1, "R")):
                h = (bearing + (8 if gear < 0 else 0)) % 16
                turn = next((w for w in sorted(turns(s[2],h), key=len) if layer.replay(s,w)["ok"]), None)
                if turn is None:
                    continue
                u = (*s[:2], h, s[3])
                candidates = []
                for n in range(1, int(1.2/(T.S*pitch))+1):
                    if not layer.ok(u, step):
                        break
                    u = T.next_state(u, step)
                    if not inside(u) or not layer.ok(u):
                        break
                    length = n*pitch
                    if length*T.S < .48:
                        continue
                    # Require support near the footprint boundary and beyond the
                    # candidate, plus a real additional move from the arrival.
                    near = int(np.count_nonzero(abs(strip-length)<=10))
                    ahead = int(np.count_nonzero((strip>length) & (strip<=length+16)))
                    if not near or not ahead:
                        continue
                    w = T.next_state(u, step)
                    if not inside(w) or not layer.ok(u, step) or not layer.ok(w):
                        continue
                    candidates.append((-(near+ahead), -ahead, length, u, turn+step*n, step))
                if not candidates:
                    continue
                # Pick the strongest measured boundary in each travel direction.
                rank, ahead, length, u, word, further = min(candidates)
                back = T.invert(word)
                check = layer.replay(s, word, audit=True)
                if not check["ok"] or check["end"] != u:
                    continue
                onward = layer.replay(u, further, audit=True)
                retreat = layer.replay(u, back, audit=True)
                if not (onward["ok"] and retreat["ok"] and retreat["end"][:3]==s[:3]):
                    continue
                xy = u[:2]
                # Cross clearance is measured on the admitted support, not a
                # synthetic ground measurement or virtual road-network vertex.
                clearance = 0
                for r in range(1,17):
                    if not all((xy[0]+r*vx, xy[1]+r*vy) in layer.support
                               for vx,vy in ((1,0),(-1,0),(0,1),(0,-1))):
                        break
                    clearance = r
                proofs[u[:3]] = dict(version=self.version, approach=word, next_word=further,
                                     return_word=back, end=u, next_end=onward["end"],
                                     return_end=retreat["end"], support=-rank+ahead,
                                     ahead=-ahead, distance_m=length*T.S)
                ranked.append((rank, ahead, check["ns"], xy, h, clearance))
        for _, _, _, xy, h, clearance in sorted(ranked):
            old = out.get(xy, (xy, (), clearance))
            out[xy] = (xy, old[1]+(h,), clearance)
        return out

    def summary(self):
        self.refresh()
        return dict(version=self.version, direct=len(self.m.direct), sites=len(self.sites),
                    poses=sum(len(z[1]) for z in self.sites.values()),
                    unvisited_sites=len(self.unvisited), passage_sites=len(self.throats),
                    good_arcs=sum(e["ok"] for e in self.edges.values()),
                    rejected_arcs=sum(not e["ok"] for e in self.edges.values()),
                    changes=dict(Counter(e["status"] for e in self.feedback)))

    def _nearby(self, p):
        xy = p[:2]
        if xy in self.neighbors:
            return self.neighbors[xy]
        i, j = tile(*xy)
        proposals = []
        for a in range(i-2, i+3):
            for site in (s for b in range(j-2, j+3) for s in self.bins.get((a, b), ())):
                (x, y), heads, _ = site
                dx, dy = x-xy[0], y-xy[1]
                if not 0 < dx*dx+dy*dy <= LINK*LINK:
                    continue
                # Forward-facing and reverse-facing arrivals are distinct directed ports.
                for h in _arrival_heads(dx, dy, tuple(heads)):
                    proposals.append((x, y, h, None))
        self.neighbors[xy] = tuple(dict.fromkeys(proposals))
        return self.neighbors[xy]

    def _astar(self, s, t, cap):
        # None is an optimistic arrival gear only. Labels are re-bound before connecting.
        dist, prev = {s: 0}, {}
        q = [(lower(s, t), 0, 0, s)]
        serial = pops = 0
        while q:
            _, nd, _, u = heappop(q)
            if dist[u] != -nd:
                continue
            if hit(u, t):
                path = []
                while u != s:
                    u, port = prev[u]
                    path.append(port)
                return path[::-1], pops, "selected"
            if pops >= cap:
                return None, pops, "astar_budget"
            pops += 1
            ports = self._nearby(u)
            if hypot(t[0]-u[0], t[1]-u[1]) <= LINK:
                ports = (t,) + tuple(p for p in ports if p[:3] != t[:3])
            for port in ports:
                e = self.edges.get((u, port))
                if e is not None and not e["ok"]:
                    continue
                v = e["end"] if e else port
                cost = -nd + (e["ns"] if e else lower(u, v))
                if cost < dist.get(v, INF):
                    serial += 1
                    dist[v], prev[v] = cost, (u, port)
                    heappush(q, (cost+lower(v, t), -cost, serial, v))
        return None, pops, "no_candidate"

    def _connect(self, s, t, hybrid_cap):
        dx, dy = t[0]-s[0], t[1]-s[1]
        straight = any(dx*b == dy*a for a, b in T.V)
        prior = self.previous.get((s, t))
        answer, cluster = quick(self.layer, s, t, prior=prior,
                                elbows=not straight, limit=16)
        info = dict(start=s, target=t, version=self.version, cluster=cluster,
                    method="primitives", hybrid=None)
        if answer is None:
            if not hybrid_cap:
                return None
            info["method"] = "hybrid"
            answer, info["hybrid"] = hybrid(self.layer, s, t, cap=hybrid_cap)
        info["ok"] = answer is not None
        if answer:
            ns, pieces = answer
            word = "".join(pieces)
            proof = self.layer.replay(s, word)
            if not proof["ok"] or not hit(proof["end"], t) or proof["ns"] != ns:
                raise AssertionError("connector did not replay to requested pose and price")
            info.update(word=word, end=proof["end"], ns=ns, margin=proof["margin"])
        self.edges[s, t] = info
        return info

    def plan(self, goal, *, start=None, max_edges=36, max_hybrid=5,
             hybrid_cap=400, astar_cap=3500):
        """Feasibility-first lazy A*. Never claim no physical path on search failure."""
        self.refresh()
        s, t = pose(self.m.root if start is None else start), pose(goal, goal=True)
        cached = self.solution.get((s, t))
        if cached is not None:
            # The graph is lazy. A repeat query must not discard a certified path
            # in favour of a different optimistic edge on this immutable version.
            return dict(cached, stats=dict(astar_pops=0, searches=0, connected=0,
                                           hybrid_calls=0, cache_hit=True))
        for key, old in tuple(self.edges.items()):
            if not old["ok"] and old["hybrid"]["cap"] < hybrid_cap:
                del self.edges[key]
        stats = dict(astar_pops=0, searches=0, connected=0, hybrid_calls=0)
        out = dict(task=self.m.task, version=self.version, start=s, goal=t, ok=False,
                   stats=stats, failures=[])
        if not self.layer.ok(s) or not self.layer.ok(t):
            return dict(out, status="unsupported_pose",
                        why=self.layer.why(s if not self.layer.ok(s) else t, "S"))
        while True:
            path, pops, status = self._astar(s, t, astar_cap-stats["astar_pops"])
            stats["astar_pops"] += pops
            stats["searches"] += 1
            if path is None:
                return dict(out, status=status)
            u, route = s, []
            for port in path:
                edge = self.edges.get((u, port))
                if edge is None:
                    if stats["connected"] >= max_edges:
                        return dict(out, status="edge_budget")
                    cap = hybrid_cap if stats["hybrid_calls"] < max_hybrid else 0
                    edge = self._connect(u, port, cap)
                    if edge is None:
                        return dict(out, status="hybrid_budget")
                    stats["connected"] += 1
                    stats["hybrid_calls"] += int(edge["method"] == "hybrid")
                if not edge["ok"]:
                    if edge not in out["failures"]:
                        out["failures"].append(edge)
                    break
                route.append(edge)
                u = edge["end"]
            else:
                word = "".join(e["word"] for e in route)
                audit = self.layer.replay(s, word, audit=True)
                if (not audit["ok"] or not hit(audit["end"], t) or
                        audit["ns"] != sum(e["ns"] for e in route)):
                    raise AssertionError("full route replay mismatch")
                self.solution[s, t] = dict(out, ok=True, status="verified", word=word, segments=route,
                            waypoints=[s] + [e["end"] for e in route], **{
                                k: audit[k] for k in ("ns", "margin", "prior_checks", "end")})
                return self.solution[s, t].copy()

    def prefix(self, plan, atoms):
        """Return a rechecked offline proposal from the measured root, never send it."""
        if (not plan["ok"] or plan["task"] != self.m.task or
                plan["version"] != self.m.version or plan["start"] != self.m.root or
                type(atoms) is not int or atoms <= 0):
            raise ValueError("stale or invalid route")
        word = plan["word"][:atoms]
        proof = self.m.layer.replay(self.m.root, word, audit=True)
        if not proof["ok"]:
            raise ValueError("prefix failed recheck")
        return word, proof
