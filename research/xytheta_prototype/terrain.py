"""Offline task-local XYθ evidence. Units are world cells, heading IDs and ns."""
from bisect import bisect_right
from collections import defaultdict
from functools import lru_cache
from math import isfinite, remainder, tau
from itertools import groupby

import numpy as np

from research.leader.s02.c73.prior import zone
from research.navigation.s02.n39 import terrain as T
from research.navigation.s02.n70.board import next_state
from research.navigation.s02.n85.masks import template


def pose(p, goal=False):
    p = tuple(p)
    if goal and len(p) == 3:
        p += (None,)
    if (len(p) != 4 or not all(type(x) is int for x in p[:3]) or
            not 0 <= p[2] < 16 or not ((goal and p[3] is None) or
                                      (type(p[3]) is int and p[3] in (-1, 0, 1)))):
        raise ValueError("expected (grid_x, grid_y, heading_0_to_15, gear)")
    return p


def world(u):
    return (u[0] * T.S, u[1] * T.S, T.TH[u[2]])


def from_world(x, y, theta, gear):
    """Reject unregistered poses. Never move a measured root by rounding it."""
    i, j = round(x / T.S), round(y / T.S)
    h = min(range(16), key=lambda k: abs(remainder(theta-T.TH[k], tau)))
    if not (abs(x-i*T.S) <= 1e-9 and abs(y-j*T.S) <= 1e-9
            and abs(remainder(theta-T.TH[h], tau)) <= 1e-10):
        raise ValueError("off-lattice pose needs a separate ingress connector")
    return pose((i, j, h, gear))


def _runs(points):
    """Inclusive x-runs, keyed by y. Handles negative and non-contiguous coordinates."""
    rows = defaultdict(list)
    for x, y in points:
        rows[y].append(x)
    for y, xs in rows.items():
        for _, group in groupby(enumerate(sorted(xs)), lambda p: p[1]-p[0]):
            it = (x for _, x in group)
            a = b = next(it)
            for b in it:
                pass
            yield y, a, b


@lru_cache(None)
def _spans(h, c):
    return tuple(_runs(template(h, c)[2]))


def _xy(q):
    if len(q) != 2 or any(type(x) is not int for x in q):
        raise ValueError("invalid world cell")
    return tuple(q)


class Mission:
    """One task only. No sensors, control, clocks or truth are read by this class."""
    def __init__(self, task, start, *, sim_prior=False):
        if not isinstance(task, str) or not task:
            raise ValueError("task id")
        self.task = task
        self.start = self.root = pose(start)
        x, y = self.start[:2]
        self.prior = (zone(world(self.start)[:2], (x-76, y-76), (153, 153))
                      if sim_prior else frozenset())
        self.seen, self.direct, self.veto, self.visited = set(), set(), set(), set()
        self.scores, self.low = {}, {}
        self.pending, self.risk_keys = set(), set()
        self.page_token = None
        self.version, self.ns, self.history = 0, -1, []
        self.layer = None

    def update(self, *, task, parent, ns, root, direct, scores, obstacles=(),
               replace=(), readbacks=(), pending=(), risk_keys=()):
        """Commit a world delta. replace explicitly invalidates old support/context.
        scores[q] holds all eight admitted channels, never predictions for unscored cells.
        readbacks are measured intermediate poses, never planned waypoints.
        """
        root = pose(root)
        if (task != self.task or type(parent) is not int or parent != self.version or
                type(ns) is not int or ns <= self.ns or (not parent and root != self.start)):
            raise ValueError("task, parent, clock or initial pose mismatch")
        direct = {_xy(q) for q in direct}
        obstacles = {_xy(q) for q in obstacles}
        replace = {_xy(q) for q in replace}
        visits = [pose(q) for q in readbacks]
        pending = {_xy(q) for q in pending}
        risk_keys = {tuple(k) for k in risk_keys}
        if any(len(k) != 4 or any(type(z) is not int for z in k)
               or not 0 <= k[2] < 8 or k[3] not in (50, 65) for k in risk_keys):
            raise ValueError("invalid directional veto")
        if pending.intersection(scores):
            raise ValueError("inconsistent score status")
        if direct & obstacles:
            raise ValueError("contradictory support")
        valid = {}
        for xy, row in scores.items():
            xy = _xy(xy)
            row = tuple(float(v) for v in row)
            if len(row) != 8 or not all(isfinite(v) and 0 <= v <= 1 for v in row):
                raise ValueError("eight finite directional probabilities required")
            valid[xy] = row

        # No mutation prior to validating the whole frame.
        self.veto.update(obstacles)
        self.seen.update(direct | obstacles)
        self.direct.difference_update(replace)
        self.direct.update(direct)
        self.direct.difference_update(self.veto)
        self.risk_keys.update(risk_keys)
        self.pending.difference_update(replace | obstacles | valid.keys())
        self.pending.update(pending)
        for q in replace | obstacles | pending:
            self.scores.pop(q, None)
        self.scores.update(valid)
        if self.prior:
            # C73 simulation mode latches effective negative evidence by direction.
            for q, row in valid.items():
                for k, value in enumerate(row):
                    if value < .65:
                        key = (*q, k)
                        self.low[key] = min(value, self.low.get(key, 1.))
        self.visited.update(q[:2] for q in visits + [root])
        self.version += 1
        self.ns, self.root = ns, root
        self.page_token = None
        self.history.append(dict(task=task, parent=parent, version=self.version, ns=ns,
                                 root=root, seen=len(self.seen), direct=len(self.direct),
                                 veto=len(self.veto), scored=len(self.scores)))
        self.layer = Layer(self)
        return self.version

    def ingest_public(self, packet, *, readbacks=()):
        """Offline copy of published T72 layers [y,x,k]. Not a page authenticator."""
        p = packet
        if (p["run_id"] != self.task or p["frame_id"] != "map" or p["cell"] != T.S
                or p["reference"] != "front" or tuple(p["origin"]) != (0., 0.)
                or p["phase"] != "published" or p["parent"] != self.page_token
                or p["i"] != self.version or p["version"] != self.version+1
                or (self.version and self.page_token is None)
                or not p["token"] or p["token"] != p["map_token"]
                or p["token"] == self.page_token or p["ready_ns"] != p["end_ns"]
                or tuple(p["center"]) != world(self.start)[:2]):
            raise ValueError("misregistered, stale or unpublished input")
        root = from_world(*p["root"])
        x, y = _xy(p["low"])
        d, ob, can, ev = (np.asarray(p[k]) for k in ("direct", "veto", "scorable", "evaluated"))
        s = np.asarray(p["scores"])
        if (any(a.shape != (241, 241) or a.dtype.kind != "b" for a in (d, ob, can, ev))
                or s.shape != (241, 241, 8) or np.any((d & ob) | (can & ~d) | (ev & ~can))
                or (ev.any() and p["ht_delivery_ns"] != p["end_ns"])):
            raise ValueError("invalid public layers")
        def points(mask):
            j, i = np.nonzero(mask)
            return list(zip((i+x).tolist(), (j+y).tolist()))
        blocked = {_xy(q) for q in p["veto_world"]}
        if not set(points(ob)) <= blocked:
            raise ValueError("lost obstacle history")
        version = self.update(task=p["run_id"], parent=p["i"], ns=p["end_ns"], root=root,
                              direct=set(points(d))-blocked, obstacles=blocked,
                              scores=dict(zip(points(ev), s[ev])), pending=points(can & ~ev),
                              replace=((x+i, y+j) for j in range(241) for i in range(241)),
                              readbacks=readbacks, risk_keys=p["risk_keys"])
        self.page_token = p["token"]
        self.history[-1]["source_token"] = self.page_token
        return version

    def ingest_ht(self, packet, *, task, parent, root, readbacks=()):
        """World-aligned HT packet, native [k,-x,-y] layout, 241x241 crop."""
        stamp = np.asarray(packet["ns"])
        xy = np.asarray(packet["xy"], dtype=float)
        if (stamp.ndim or stamp.dtype.kind not in "iu" or xy.shape != (3,) or
                not np.isfinite(xy).all() or abs(xy[2]-T.S) > 1e-8 or
                not np.allclose(xy[:2]/T.S, np.rint(xy[:2]/T.S), rtol=0, atol=1e-5) or
                float(packet.get("map_yaw", 0)) or float(packet.get("heading_offset", 0)) or
                list(packet.get("channel_order", range(8))) != list(range(8))):
            raise ValueError("unaligned HT packet")
        ph, v, ob, me = (np.asarray(packet[k]) for k in ("ph", "v", "ob", "me"))
        h, s = np.asarray(packet["h"]), np.asarray(packet["s"])
        if (any(a.shape != (241, 241) or a.dtype.kind != "b" for a in (ph, v, ob, me))
                or h.shape != me.shape or s.shape != (8, 241, 241)
                or np.any(me & (~ph | ob | ~np.isfinite(h)))):
            raise ValueError("HT mask or score layout")
        x, y = (int(round(a/T.S)) + 120 for a in xy[:2])
        def points(mask):
            return [(x-i, y-j) for i, j in zip(*(a.tolist() for a in np.nonzero(mask)))]
        scored = v & ph & ~ob
        values = dict(zip(points(scored), s[:, scored].T))
        crop = ((x-i, y-j) for i in range(241) for j in range(241))
        return self.update(task=task, parent=parent, ns=int(stamp), root=root,
                           direct=points(me), scores=values, obstacles=points(ob),
                           replace=crop, readbacks=readbacks)


class Layer:
    """Adapter for both N71 connectors. All decisions are bound to a single map."""
    world = staticmethod(world)

    def __init__(self, mission):
        self.m, self.version, self.map = mission, mission.version, self
        self.support = (mission.direct | mission.prior) - mission.veto
        self.rows = defaultdict(list)
        for y, a, b in _runs(self.support):
            self.rows[y].append((a, b))
        self.cache = {}

    def current(self):
        if self.version != self.m.version:
            raise ValueError("superseded XYθ map")

    def _check(self, p, c):
        m = self.m
        x, y, h = p
        for j, a, b in _spans(h, c):
            row = self.rows.get(y+j, ())
            i = bisect_right(row, (x+a, float("inf"))) - 1
            if i < 0 or row[i][1] < x+b:
                q = next((x+u, y+j) for u in range(a, b+1)
                         if (x+u, y+j) not in self.support)
                return ("obstacle" if q in m.veto else "unknown", q, -1.)
        margin = 1.
        for dx, dy, k, z in template(h, c)[1]:
            q = (x+dx, y+dy)
            key = (*q, k)
            score = m.scores.get(q)
            if (*key, z) in m.risk_keys:
                return ("direction_veto", (*key, z), -1.)
            if m.low.get(key, 1.) < z/100:
                return ("latched_low", (*key, m.low[key], z), -1.)
            if score is None:
                if q in m.pending:
                    return ("unpaid_score", key, -1.)
                ox, oy = T.OFF[k]
                if q not in m.prior or (q[0]-ox, q[1]-oy) not in m.prior:
                    return ("no_score", key, -1.)
                margin = 0.
            elif score[k] < z/100:
                return ("direction", (*key, score[k], z), -1.)
            else:
                margin = min(margin, score[k]-z/100)
        return ("ok", None, margin)

    def check(self, u, c):
        self.current()
        key = (*u[:3], c)
        if key not in self.cache:
            self.cache[key] = self._check(u[:3], c)
        return self.cache[key]

    def ok(self, u, c="S"):
        return self.check(u, c)[0] == "ok"

    def why(self, u, c):
        return self.check(u, c)[:2]

    def risk(self, u, c):
        return self.check(u, c)[2]

    def replay(self, u, word, *, audit=False):
        """Check every transition and final stop. Audit bypasses the memoized checks."""
        self.current()
        ns, prior, margin = 0, 0, 1.
        for i, c in enumerate(word + "S"):
            if c not in T.CMDS and i != len(word):
                raise ValueError("unsupported control")
            reason, key, gap = self._check(u[:3], c) if audit else self.check(u, c)
            if reason != "ok":
                return dict(ok=False, at=u, index=i, cmd=c, reason=reason, key=key)
            if self.m.prior and audit:
                x, y, h = u[:3]
                _, gates, cells = template(h, c)
                prior += int(any((x+a, y+b) not in self.m.direct for a, b in cells)
                             or any((x+a, y+b) not in self.m.scores for a, b, _, _ in gates))
            if c != "S":
                ns += T.ns(u[2], c)
                margin = min(margin, gap)
                u = next_state(u, c)
        return dict(ok=True, end=u, ns=ns, margin=margin, prior_checks=prior)
