"""Streaming task-local XYθ evidence. Units are world cells, heading IDs and ns."""
from collections import defaultdict
from functools import cached_property, lru_cache
from math import isfinite, remainder, tau
from itertools import groupby

import numpy as np

from .prior import zone
from . import lattice as T
from .lattice import next_state
from .motion import template
from . import grid_backend, storage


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


@lru_cache(maxsize=80)
def _footprint(h, c):
    """One mask for success and the original span order for the first failure."""
    r, stride = storage.SupportBits.radius, storage.SupportBits.stride
    spans = []
    mask = 0
    for j, a, b in _spans(h, c):
        if not (-r <= j <= r and -r <= a <= b <= r):
            raise ValueError("motion template exceeds support window")
        offset = (j+r)*stride + a+r
        bits = ((1 << (b-a+1))-1) << offset
        mask |= bits
        spans.append((bits, j, a-offset))
    return mask, tuple(spans)


def _first_missing(missing, spans):
    for bits, dy, bias in spans:
        gap = missing & bits
        if gap:
            # The lowest bit is the first missing x within this inclusive run.
            return bias + (gap & -gap).bit_length()-1, dy
    raise AssertionError("missing support outside motion spans")


class Mission:
    """One task only. No sensors, control, clocks or truth are read by this class."""
    def __init__(self, task, start, *, sim_prior=False, start_xy=None, incremental_low=False):
        if not isinstance(task, str) or not task:
            raise ValueError("task id")
        self.task = task
        self.start = self.root = pose(start)
        x, y = self.start[:2]
        self.prior_center = start_xy if start_xy is not None else world(self.start)[:2]
        x, y = (round(a/T.S) for a in self.prior_center)
        self.prior = (zone(self.prior_center, (x-76, y-76), (153, 153))
                      if sim_prior else frozenset())
        self.tiles, self.visited = {}, set()
        self.prior_indices = defaultdict(lambda: ([], []))
        for i, j in self.prior:
            ys, xs = self.prior_indices[i//storage.SIZE, j//storage.SIZE]
            ys.append(j % storage.SIZE)
            xs.append(i % storage.SIZE)
        # The prior is task-fixed. Avoid converting 17k Python indices every frame.
        self.prior_indices = {k: (np.asarray(ys, dtype=np.intp), np.asarray(xs, dtype=np.intp))
                              for k, (ys, xs) in self.prior_indices.items()}
        self.seen, self.direct, self.veto = set(), set(), set()
        if type(incremental_low) is not bool:
            raise ValueError("incremental_low must be a bool")
        self.scores, self.low = {}, {}
        if incremental_low:
            if sim_prior is not True or not self.prior:
                raise ValueError("incremental_low requires a nonempty simulation prior")
            from .low_refresh import Low
            self.low = Low()
            self._incremental_low = True
        self.hard = set()
        self.measured_seen = set()
        self.expired = set()
        self.pending, self.risk_keys = set(), set()
        self.page_token = None
        self.version, self.ns, self.history = 0, -1, []
        self.layer = None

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
        root = pose(root)
        if (task != self.task or type(parent) is not int or parent != self.version or
                int(stamp) <= self.ns or (not parent and root != self.start)):
            raise ValueError("task, parent, clock or initial pose mismatch")
        scored = v & ph & ~ob
        rows = s[:, scored].T
        if not np.isfinite(rows).all() or (rows < 0).any() or (rows > 1).any():
            raise ValueError("eight finite directional probabilities required")
        visits = [pose(q) for q in readbacks]

        # "ob" includes quality failures. Only explicit hard obstacles are permanent.
        # Missing or interpolated evidence never releases an existing veto.
        hard = np.asarray(packet.get("hard", np.zeros_like(ob)))
        if hard.shape != ob.shape or hard.dtype.kind != "b" or (hard & ~ob).any():
            raise ValueError("inconsistent obstacle masks")
        fresh = np.asarray(packet.get("fresh", me))
        if fresh.shape != me.shape or fresh.dtype.kind != "b" or (fresh & ~me).any():
            raise ValueError("fresh cells must be measured")
        expired = np.asarray(packet.get("expired", np.zeros_like(me)))
        if expired.shape != me.shape or expired.dtype.kind != "b" or (expired & (ob | me)).any():
            raise ValueError("expired cells must be unmeasured and unblocked")
        ii, jj = np.nonzero(expired)
        self.expired = set(zip((x-ii).tolist(), (y-jj).tolist()))
        storage.update(self.tiles, x, y, me, ob, hard, fresh, scored, s)
        for key in ("hard", "veto", "measured_seen", "seen", "direct"):
            setattr(self, key, storage.Cells(self.tiles, key))
        self.scores = storage.Values(self.tiles, "scored")
        if getattr(self, "_incremental_low", False):
            from .low_refresh import merge
            merge(self.low, x, y, s, scored)
        elif (self.prior and grid_backend.ops is not None and type(self.low) is dict
              and s.dtype == np.float32 and s.flags.aligned and abs(x) <= 2**40 and abs(y) <= 2**40):
            grid_backend.ops.merge_low(self.low, x, y, s, scored)
        elif self.prior:
            # Retain effective negative evidence separately from unmeasured prior cells.
            k, i, j = np.nonzero((s < .65) & scored[None, :, :])
            for key, value in zip(zip((x-i).tolist(), (y-j).tolist(), k.tolist()), s[k,i,j].tolist()):
                self.low[key] = min(value, self.low.get(key, 1.))
        self.visited.update(q[:2] for q in visits + [root])
        self.version += 1
        self.ns, self.root = int(stamp), root
        self.history.append(dict(task=task, parent=parent, version=self.version, ns=self.ns,
                                 root=root, seen=len(self.seen), direct=len(self.direct),
                                 veto=len(self.veto), scored=len(self.scores)))
        self.layer = Layer(self)
        return self.version


class Layer:
    """Adapter for both N71 connectors. All decisions are bound to a single map."""
    world = staticmethod(world)

    def __init__(self, mission):
        self.m, self.version = mission, mission.version
        self.direct_bits = storage.SupportBits(mission.tiles, "direct")
        if mission.prior:
            storage.prior_tiles(mission.tiles, mission.prior_indices)
            self.support = storage.Cells(mission.tiles, "support")
            self.bits = storage.SupportBits(mission.tiles, "support")
        else:
            self.support = mission.direct
            self.bits = self.direct_bits
        self.cache = {}

    @property
    def map(self):
        # Keep the connector alias without a cycle retaining an old action cache.
        return self.__dict__.get('_map', self)

    @map.setter
    def map(self, value):
        if value is self:
            self.__dict__.pop('_map', None)
        else:
            self._map = value

    @cached_property
    def direct_rows(self):
        self.current()
        return storage.runs(self.m.tiles, "direct")

    @cached_property
    def rows(self):
        self.current()
        return storage.runs(self.m.tiles, "support") if self.m.prior else self.direct_rows

    @cached_property
    def direct_runs(self):
        return storage.intervals(self.direct_rows)

    @cached_property
    def transposed_runs(self):
        self.current()
        return storage.intervals(storage.runs(self.m.tiles, "direct", True))

    def passage_runs(self, transpose, lo, hi):
        self.current()
        return storage.intervals(storage.runs(self.m.tiles, "direct", transpose, width=(lo, hi)))

    def current(self):
        if self.version != self.m.version:
            raise ValueError("superseded XYθ map")

    def _check(self, p, c):
        m = self.m
        x, y, h = p
        mask, spans = _footprint(h, c)
        missing = self.bits.missing(x, y) & mask
        if missing:
            dx, dy = _first_missing(missing, spans)
            q = x+dx, y+dy
            return ("obstacle" if q in m.veto else "unknown", q, -1.)
        return self.gates((x+dx, y+dy, k, z) for dx, dy, k, z in template(h, c)[1])

    def gates(self, readers):
        m, margin = self.m, 1.
        for gx, gy, k, z in readers:
            q = (gx, gy)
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
            elif float(score[k]) < z/100:
                return ("direction", (*key, float(score[k]), z), -1.)
            else:
                margin = min(margin, float(score[k])-z/100)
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

    def uses_prior(self, x, y, h, c):
        """Classify one already accepted lattice action on this immutable layer."""
        self.current()
        _, gates, cells = template(h, c)
        direct = self.m.direct
        if type(direct) is storage.Cells and direct.tiles is self.m.tiles and direct.field == "direct":
            if self.direct_bits.missing(x, y) & _footprint(h, c)[0]:
                return 1
        elif any((x+a, y+b) not in direct for a, b in cells):
            return 1
        return int(any((x+a, y+b) not in self.m.scores for a, b, _, _ in gates))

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
                prior += self.m.layer.uses_prior(x, y, h, c)
            if c != "S":
                ns += T.ns(u[2], c)
                margin = min(margin, gap)
                u = next_state(u, c)
        return dict(ok=True, end=u, ns=ns, margin=margin, prior_checks=prior)
