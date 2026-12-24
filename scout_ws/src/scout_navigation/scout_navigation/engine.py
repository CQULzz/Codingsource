"""State shared by ROS, the NPZ audit utility, and the exploration policy."""
from math import atan2, ceil, cos, dist, isfinite, pi, sin
from inspect import signature
from functools import lru_cache
from time import perf_counter

from . import grid_backend, lattice as T
from .motion import advance, angle, centre, direct, geometry, name, template
from .motion import measured_sweep
from .storage import record_footprint, update_undriven
from .roadmap import Roadmap
from .refine import RepairRoadmap
from .terrain import Mission, world


@lru_cache(maxsize=256, typed=True)
def _nearest_heading(yaw):
    # Exact yaw argument. Never round a continuous pose onto a lattice heading.
    return min(range(16), key=lambda h: abs(angle(yaw - T.TH[h])))


def quantize(p):
    """An address for the graph only. It cannot stand in for a motion."""
    if len(p) != 3 or not all(isfinite(z) for z in p):
        raise ValueError("finite x, y, yaw required")
    return round(p[0] / T.S), round(p[1] / T.S), _nearest_heading(p[2])


def check_motion(layer, p, action):
    """Check a continuous translation or pivot against the same gates as the lattice."""
    layer.current()
    body, keys = geometry((0., 0.), p, action)
    body.update(k[:2] for k in keys)
    body.update(centre(k) for k in keys)
    missing = body - layer.support
    if missing:
        veto = missing & layer.m.veto
        return ("obstacle" if veto else "unknown", min(veto or missing), -1.)
    return layer.gates(sorted(keys))


def short_turns(actions):
    """Prevent +/-pi quaternion aliasing on long in-place turns."""
    for ds, yaw in actions:
        n = max(1, ceil(abs(yaw)/(pi/2)))
        for _ in range(n):
            yield ds, yaw/n


def ingress(layer, measured):
    """Short verified pivot/drive/pivot into a nearby discrete chart, in either gear."""
    bad = check_motion(layer, measured, (0., 0.))
    if bad[0] != "ok":
        return None, bad
    i, j, h = quantize(measured[:3])
    exact = world((i, j, h))
    if (dist(measured[:2], exact[:2]) < 1.e-10 and abs(angle(measured[2]-exact[2])) < 1.e-10
            and layer.ok((i, j, h))):
        return dict(root=(i, j, h, measured[3]), points=[measured], word="",
                    margin=1., actions=()), None
    candidates = []
    for dx in range(-3, 4):
        for dy in range(-3, 4):
            xyh = (i+dx, j+dy, h)
            target = world(xyh)
            # Machine roundoff in the centre must not create a fictitious drive
            # or a gear change. Verify the pivot at the measured position.
            if dist(measured[:2], target[:2]) < 1.e-10:
                target = (*measured[:2], target[2])
            for commands in direct(measured, (*target, None)):
                # next_motion treats this position as reached. Do not construct
                # a pivot/drive/pivot to a point the tracker will never drive to.
                if any(0. < abs(d) <= 1.e-5 for d, _ in commands):
                    continue
                # Drop only yaw roundoff. Replay the retained commands from
                # the measured pose, never from the nominal grid address.
                commands = tuple((d,w) for d,w in commands if d or abs(w) > 1.e-10)
                cost = sum(abs(ds) + abs(w)*2/pi for ds, w in commands)
                candidates.append((cost, xyh, commands))
    # Split long turns only for candidates that can make the first ten.
    # Include all ties at the cutoff so the original action order decides.
    if len(candidates) > 10:
        candidates.sort(key=lambda item: item[:2])
        cutoff = candidates[9][:2]
        end = 10
        while end < len(candidates) and candidates[end][:2] == cutoff:
            end += 1
        del candidates[end:]
    ordered = sorted((cost, xyh, tuple(short_turns(commands))) for cost, xyh, commands in candidates)
    for _, xyh, actions in ordered[:10]:
        if not layer.ok(xyh):
            bad = (*layer.why(xyh, "S"), -1.)
            continue
        p = measured
        points = [p]
        margin = 1.
        for cmd in actions:
            gate = check_motion(layer, p, cmd)
            if gate[0] != "ok":
                bad = gate
                break
            margin = min(margin, gate[2])
            p = advance(p, cmd)
            points.append(p)
        else:
            target = world(xyh)
            if dist(target[:2], p[:2]) >= 1.e-10 or abs(angle(p[2]-target[2])) >= 1.e-10:
                continue
            return dict(root=(*xyh, p[3]), points=points, word="".join(map(name, actions)),
                        margin=margin, actions=actions), None
    return None, bad


def egress(layer, start, goal):
    """Connect the chart endpoint to the exact user pose; preserve vehicle heading."""
    if dist(start[:2], goal[:2]) < 1.e-10:
        # Eliminate a floating-point residue, never a physical offset.
        goal = (*start[:2], goal[2])
    initial = (*start, 0)
    candidates = sorted(direct(initial, (*goal, None)),
                        key=lambda commands: sum(abs(ds)+abs(w)*2/pi for ds,w in commands))
    why = ("no_connector", None)
    for commands in candidates:
        # Path encodes yaw as a quaternion, so no single turn may wrap by > pi.
        if any(abs(w) > pi for ds,w in commands):
            continue
        p, extra, word = initial, [], ""
        for action in short_turns(commands):
            check = check_motion(layer, p, action)
            if check[0] != "ok":
                why = check[:2]
                break
            p = advance(p, action)
            extra.append(p[:3])
            word += name(action)
        else:
            stop = check_motion(layer, p, (0.,0.))
            if stop[0] == "ok" and dist(p[:2], goal[:2]) < 1.e-9 and abs(angle(p[2]-goal[2])) < 1.e-9:
                return extra, word, None
            why = stop[:2]
    return [], "", why


@lru_cache(maxsize=256)
def _added_body(heading, previous, command):
    """Local geometry only. No map, permission or directional check is cached."""
    dx, dy, h = T.step((0, 0, heading), previous)
    prior = set(template(heading, previous)[0])
    return tuple((x, y) for x, y in template(h, command)[0]
                 if (x+dx, y+dy) not in prior)


def swept_cells(points, word, readers=None):
    """Union of touched closed body cells, distinct from HT gate-only readers."""
    if len(points) != len(word)+1:
        raise ValueError("action/path length mismatch")
    cells = set()
    previous = None
    if not word:
        return geometry((0., 0.), (*points[0], 0), (0., 0.))[0]
    for a, b, cmd in zip(points, points[1:], word):
        u = quantize(a)
        def exact(q, target):
            return dist(q[:2], target[:2]) < 1.e-10 and abs(angle(q[2]-target[2])) < 1.e-10
        if exact(a, world(u)) and exact(b, world(T.step(u, cmd))):
            body, gates, _ = template(u[2], cmd)
            # A preceding exact step contributed its entire footprint to this union.
            if previous is not None and previous[0] == u:
                body = _added_body(previous[1], previous[2], cmd)
            previous = T.step(u, cmd), u[2], cmd
            cells.update((u[0]+dx, u[1]+dy) for dx, dy in body)
            if readers is not None:
                readers.update((u[0]+dx, u[1]+dy, h, z) for dx, dy, h, z in gates)
        else:
            previous = None
            ds = dist(a[:2], b[:2])
            action = ((ds if cmd == "F" else -ds), 0.) if cmd in "FR" else (0., angle(b[2]-a[2]))
            if not exact(advance((*a, 0), action), b):
                raise ValueError("inconsistent swept segment")
            if name(action) != cmd:
                raise ValueError("action does not match signed geometry")
            body, gates = geometry((0., 0.), (*a, 0), action)
            cells.update(body)
            if readers is not None:
                readers.update(gates)
    return cells


def support_counts(m, cells, prefix):
    counts = grid_backend.support_counts(m, cells)
    if counts is None:
        direct = sum(q in m.direct for q in cells)
        prior = {q for q in cells if q in m.prior and q not in m.direct and q not in m.veto}
        assumed, hard, aged = len(prior), sum(q in m.hard for q in cells), len(prior & m.expired)
    else:
        direct, assumed, hard, aged = counts
    return {prefix+"support_cells": len(cells), prefix+"prior_cells": assumed,
            prefix+"prior_only_m2": round(assumed*T.S**2, 5),
            prefix+"measured_cells": direct, prefix+"unsupported_cells": len(cells)-direct-assumed,
            prefix+"hard_cells": hard, prefix+"expired_prior_cells": aged}


def render_route(bridge, plan):
    """Encode every checked transition, including reverse and in-place yaw changes."""
    s = bridge["root"]
    if s != plan["start"]:
        raise ValueError("route starts at a different ingress")
    points = [p[:3] for p in bridge["points"]]
    for command in plan["word"]:
        s = T.next_state(s, command)
        points.append(world(s))
    if s != plan["end"]:
        raise ValueError("route terminal mismatch")
    return points, bridge["word"] + plan["word"]


def parse_goal(value):
    if value in ("auto", ""):
        return value
    p = tuple(float(v) for v in value.split(","))
    quantize(p)
    return p


class Engine:
    def __init__(self, goal="", *, sim_prior=False, mode="navigation", policy="pair",
                 search_profile="baseline", prefix_profile="progress", update_profile="full",
                 scanner_profile="", recovery_profile="none", terminal_profile="none",
                 incremental_low=False, aede_scene=""):
        if mode not in ("navigation", "exploration"):
            raise ValueError("mode must be navigation or exploration")
        self.mode, self.policy, self.sim_prior = mode, policy, sim_prior
        if search_profile not in ("baseline","repair"):
            raise ValueError("search_profile must be baseline or repair")
        self.search_profile = search_profile
        if update_profile not in ("full", "incremental", "ports"):
            raise ValueError("update_profile must be full, incremental or ports")
        self.update_profile = update_profile
        if type(incremental_low) is not bool:
            raise ValueError("incremental_low must be a bool")
        if incremental_low:
            if sim_prior is not True or aede_scene not in ("indoor", "tunnel"):
                raise ValueError("incremental_low requires Indoor or Tunnel with a simulation prior")
            self._incremental_low = True
        if prefix_profile not in ("progress","detour","probe","sensor"):
            raise ValueError("prefix_profile must be progress, detour, probe or sensor")
        self.prefix_profile, self.detours = prefix_profile, None
        self.reselect = goal == "auto_reselect"
        if self.reselect and (sim_prior or mode != "navigation"):
            raise ValueError("auto_reselect requires replay navigation without a simulation prior")
        self._supported_stop = self._takeover = None
        self.goal = parse_goal("auto" if self.reselect else goal)
        if prefix_profile == "sensor":
            if not (sim_prior and mode == "navigation" and isinstance(self.goal, tuple)
                    and scanner_profile == "aede_planar_helios"):
                raise ValueError("sensor requires an explicit goal and calibrated planar AEDE navigation")
            self.scanner_profile = scanner_profile
            self.observation_attempts = set()
        if terminal_profile not in ("none", "evidence"):
            raise ValueError("terminal_profile must be none or evidence")
        if terminal_profile == "evidence" and not (
                sim_prior and mode == "navigation" and isinstance(self.goal, tuple)
                and prefix_profile in ("detour", "probe", "sensor")):
            raise ValueError("terminal evidence requires an explicit simulated observation goal")
        self.terminal_profile = terminal_profile
        self.terminal_evidence = None
        self.recovery = None
        if recovery_profile=="measured" and prefix_profile=="sensor":
            from .recovery import Recovery
            self.recovery = Recovery(self.goal)
        elif recovery_profile!="none":
            raise ValueError("measured recovery requires the calibrated sensor profile")
        self.mission = self.graph = self.bridge = self.decision = None
        self.trajectory = []
        self.driven_tiles = {}
        self.untraversed_cells = 0
        self.last_exec = "idle"
        self.issued_ns = self.issued_version = None
        self._interrupted_issue = None
        self.target = None
        self.path = []
        self.target_locked = False
        self.intermediate = None
        self.prefix_source = None
        self.terminal_word = ""
        self.update_ms = 0.

    def ingest(self, packet, xyz, gear=None, readbacks=()):
        begin = perf_counter()
        measured = tuple(map(float, xyz))
        self.gear_source = "odometry_twist"
        if gear is None:
            gear = 0
            self.gear_source = "unknown"
            if self.trajectory:
                x, y, yaw = measured
                prev = self.trajectory[-1]
                delta = (x-prev[0])*cos(yaw) + (y-prev[1])*sin(yaw)
                dt = (int(packet["ns"]) - self.mission.ns)*1e-9
                if dt > 0. and abs(delta) > max(.003, .025*dt):
                    gear = 1 if delta > 0 else -1
                    self.gear_source = "measured_displacement"
        address = (*quantize(measured), int(gear))
        if (len(packet["xy"]) != 3 or
                any(abs(a-b) > T.S/2 + 1.e-5 for a,b in zip(measured[:2], packet["xy"][:2]))):
            raise ValueError("matched HT window is not centered on measured odometry")
        if self.mission is None:
            self.mission = Mission("scout", address, sim_prior=self.sim_prior,
                                   start_xy=(0., 0.) if self.sim_prior else measured[:2],
                                   incremental_low=getattr(self, "_incremental_low", False))
        m = self.mission
        m.ingest_ht(packet, task=m.task, parent=m.version, root=address, readbacks=readbacks)
        self.measured = (*measured, int(gear))
        previous = self.trajectory[-1] if self.trajectory else None
        record_footprint(self.driven_tiles, measured_sweep(previous, measured))
        self.untraversed_cells = update_undriven(m.tiles, self.driven_tiles)
        self.trajectory.append(measured)
        self.bridge, self.why = ingress(m.layer, self.measured)
        if self.bridge:
            # Only measured samples enter m.visited. The ingress endpoint is virtual.
            m.root = self.bridge["root"]
        if self.graph is None:
            graph_type = RepairRoadmap if self.search_profile == "repair" else Roadmap
            self.graph = graph_type(m, update_profile=self.update_profile)
        else:
            self.graph.refresh()
        self.update_ms = 1000*(perf_counter() - begin)

    def _auto(self):
        """Select a feasible unvisited hub from current evidence only, never future frames."""
        m, g = self.mission, self.graph
        u = m.root
        trials = []
        for xy, heads, _ in g.sites.values():
            d = dist(xy, u[:2])*T.S
            if d < .36 or xy not in g.unvisited:
                continue
            a = atan2(xy[1]-u[1], xy[0]-u[0])
            h = min(heads, key=lambda n: abs(angle(T.TH[n]-a)))
            # Prefer a full waypoint connection, then a short direct leg.
            trials.append((xy not in g.unvisited, abs(d-1.8), abs(angle(T.TH[u[2]]-a)), (*xy, h)))
        failures = []
        for *_, t in sorted(trials)[:6]:
            plan = g.plan(t, max_hybrid=2, hybrid_cap=120)
            if plan["ok"]:
                self.goal = self.target = world(t)
                self.target_locked = True
                plan["auto_failures"] = failures
                return plan
            failures.append((t, plan["status"]))
        return dict(ok=False, status="no_verified_hub", auto_failures=failures)

    def interrupt_exploration(self, reason):
        """Withdraw an exploration dispatch without reporting a failed visit.

        The caller owns mode and goal arbitration. Keep the current measured
        ingress, map, graph, visit history and execution evidence intact.
        """
        if reason not in ("manual_goal", "return_home", "input_rejected"):
            raise ValueError("unknown exploration interruption")
        if self.issued_ns is not None or self.issued_version is not None:
            self._interrupted_issue = (self.issued_ns, self.issued_version)
        self.issued_ns = self.issued_version = None
        self.path, self.hubs, self.word = [], [], ""
        self.target, self.target_locked = None, False
        self.intermediate = self.prefix_source = self.decision = self.result = None
        self.terminal_word, self.terminal_evidence = "", None
        self.last_exec = "idle"

    def feedback(self, state, path_stamp_ns=None, version=None):
        # A same-map takeover may reissue the exact same clock/version pair.
        # No external report can identify which of those dispatches it names.
        # Internal invalidation has neither field and remains available.
        if self._interrupted_issue is not None and (path_stamp_ns is not None or version is not None):
            old_ns, old_version = self._interrupted_issue
            if ((path_stamp_ns is None or path_stamp_ns == old_ns) and
                    (version is None or version == old_version)):
                return False
        if path_stamp_ns is not None and path_stamp_ns != self.issued_ns:
            return False
        if version is not None and version != self.issued_version:
            return False
        if self.recovery:
            self.recovery.feedback(self,state)
        self.last_exec = state
        if state in ("invalidated", "failed", "rejected", "stopped", "fault", "reached"):
            self.path = []
        if self.sim_prior and self.decision and state in ("reached", "rejected", "fault", "stopped", "failed", "invalidated"):
            from scout_exploration import report
            report(self.mission, self.decision,
                   {"reached": "reached", "invalidated": "invalidated",
                    "stopped": "stalled"}.get(state, "failed"))
            self.decision = None
        return True

    def _remaining(self):
        """Revalidate the actual unfinished motion, without snapping back to the grid.

        The simulator executes at most one arc per acknowledged observation. A
        partial translation or rotation must lie on that same commanded arc.
        """
        if not (self.sim_prior and len(self.path) >= 2 and self.target is not None):
            return None
        if self.mode == "navigation" and self.goal != self.target:
            return None
        m = self.mission
        start = self.measured[:3]
        eps = 1e-6

        def match(a, b):
            return dist(a[:2], b[:2]) <= eps and abs(angle(a[2]-b[2])) <= eps

        # The controller skips an already reached pivot. Ignore only a
        # floating-point yaw residue, never a physical pivot or translation.
        first = 0
        if self.prefix_source == "sensor_probe":
            while first < len(self.word) and self.word[first] in "+-":
                a, b = self.path[first:first+2]
                if dist(a[:2], b[:2]) > 1.e-12 or abs(angle(a[2]-b[2])) > 1.e-10:
                    break
                first += 1
        if first == len(self.word):
            return None
        old, next_pose = self.path[first:first+2]
        i = first + int(match(start, next_pose))
        if i == first and not match(old, start):
            if self.word[first] in "FR":
                if (abs(angle(start[2]-old[2])) > eps or
                        abs(dist(old[:2], start[:2])+dist(start[:2], next_pose[:2])
                            - dist(old[:2], next_pose[:2])) > eps):
                    return None
            elif (dist(old[:2], start[:2]) > eps or
                  abs(abs(angle(start[2]-old[2]))+abs(angle(next_pose[2]-start[2]))
                      - abs(angle(next_pose[2]-old[2]))) > eps):
                return None
        points = [start] + self.path[i+1:]
        word = self.word[i:]
        prior_checks = 0
        for a, b, cmd in zip(points, points[1:], word):
            u = quantize(a)
            if (match(world(u), a) and match(world(T.step(u, cmd)), b)):
                if not m.layer.ok(u, cmd):
                    return None
                if m.prior:
                    prior_checks += m.layer.uses_prior(u[0], u[1], u[2], cmd)
            else:
                length = dist(a[:2], b[:2])
                delta = angle(b[2]-a[2])
                action = ((length if cmd == "F" else -length), 0.) if cmd in "FR" else (0., delta)
                if (name(action) != cmd or not match(advance((*a, 0), action), b)
                        or check_motion(m.layer, (*a, 0), action)[0] != "ok"):
                    return None
                body, keys = geometry((0., 0.), (*a, 0), action)
                prior_checks += int(not body <= m.direct or any(k[:2] not in m.scores for k in keys))
        if check_motion(m.layer, (*points[-1], 0), (0., 0.))[0] != "ok":
            return None
        return points, word, prior_checks

    def _goal_blocked(self):
        """A missing cell must not conceal a hard obstacle elsewhere in the stop box."""
        if not (self.sim_prior and self.mode == "navigation" and isinstance(self.goal, tuple)):
            return None
        stop = (*self.goal, 0)
        body = geometry((0., 0.), stop, (0., 0.))[0]
        return min((q for q in body if q in self.mission.hard), default=None)

    def _approach(self, goal, previous):
        """Choose one verified observation leg. Never declare the given goal reached."""
        m, g = self.mission, self.graph
        s = m.root
        distance = dist(s[:2], goal[:2])
        if not m.direct or distance*T.S <= .32:
            return previous
        if self.prefix_profile in ("detour","probe","sensor"):
            from .detour import Detours
            if self.detours is None or self.detours.goal != self.goal:
                self.detours = Detours(self.goal)
        tried = []
        if self.recovery and self.recovery.at_anchor:
            leg = self.detours.choose(m,g,goal,tried)
            if leg is not None:
                self.intermediate,self.prefix_source = world(leg["end"]),"observation_detour"
                return dict(leg,status="verified_prefix",terminal_reason=previous.get("why"),
                            prefix_trials=tried)
        for source in ("measured_hub", "prior_boundary"):
            sites = g.sites if source == "measured_hub" else g.bootstrap_sites()
            menu = []
            for xy, heads, _ in sites.values():
                if self.detours and self.detours.blocked(xy):
                    continue
                length = dist(xy, s[:2])
                progress = distance - dist(xy, goal[:2])
                if not heads or not (.24 <= length*T.S <= 1.6 and progress*T.S >= .20):
                    continue
                # Prefer direct progress and low pivot cost at the current root.
                bearing = atan2(goal[1]-xy[1], goal[0]-xy[0])
                for h in heads:
                    turn = abs(angle(T.TH[h]-T.TH[s[2]]))
                    onward = min(abs(angle(T.TH[h]-bearing)), abs(angle(T.TH[h]-bearing+pi)))
                    utility = progress/length - .28*turn - .14*onward + .12*progress*T.S
                    menu.append((-utility, (*xy, h)))
            for _, port in sorted(menu)[:6]:
                leg = g.plan(port, max_hybrid=1, hybrid_cap=120)
                if not leg["ok"]:
                    tried.append((port, leg["status"]))
                    continue
                # Recheck a physical reversal and a distinct next translation
                # starting in the ACTUAL arrival gear, never the estimated one.
                end = leg["end"]
                retreat = m.layer.replay(end, T.invert(leg["word"]), audit=True)
                further = [c for c in "FR" if m.layer.ok(end, c)
                           and dist(T.step(end[:3],c)[:2], goal[:2]) < dist(end[:2], goal[:2])]
                if (not retreat["ok"] or retreat["end"][:3] != s[:3] or not further):
                    tried.append((port, "no_return_or_successor"))
                    continue
                self.intermediate, self.prefix_source = world(port), source
                return dict(leg, status="verified_prefix", terminal_reason=previous.get("why"),
                            prefix_trials=tried)
        if self.prefix_profile in ("probe","sensor"):
            from .probe import probe
            leg = probe(m,goal)
            attempted = self.recovery.attempts(self) if self.recovery else None
            if self.recovery and leg and leg["end"][:2] in attempted:
                leg = None
            kind = "direction_probe"
            if leg is None and self.prefix_profile=="sensor" and m.layer.ok(goal):
                from .observation import propose
                leg, _ = propose(m,goal,self.trajectory,
                                 attempted if self.recovery else self.observation_attempts)
                kind = "sensor_probe"
            if leg is not None:
                # A return to the discrete root alone cannot certify recovery
                # when the measured vehicle required a continuous ingress.
                q = leg["probe_proof"]
                pose = (*world(q["return_end"]),q["return_end"][3])
                inverse = tuple((-d,-a) for d,a in reversed(self.bridge["actions"]))
                retreat_margin = q["return_margin"]
                for action in inverse:
                    check = check_motion(m.layer,pose,action)
                    if check[0]!="ok":
                        break
                    retreat_margin = min(retreat_margin, check[2])
                    pose = advance(pose,action)
                else:
                    if (dist(pose[:2],self.measured[:2]) < 1.e-8 and
                            abs(angle(pose[2]-self.measured[2])) < 1.e-8 and
                            check_motion(m.layer,pose,(0.,0.))[0]=="ok"):
                        q.update(measured_start=self.measured,return_pose=pose,
                                 ingress_word=self.bridge["word"],inverse_ingress=inverse)
                        self.intermediate,self.prefix_source = world(leg["end"]),kind
                        if kind=="sensor_probe":
                            q.update(measured_approach_margin=min(self.bridge["margin"], q["approach_margin"]),
                                     measured_return_margin=retreat_margin)
                            self.observation_attempts.add(leg["end"][:2])
                        port = (*leg["end"][:3],None)
                        arc = dict(ok=True,method=kind,start=s,target=port,version=m.version,
                                   word=leg["word"],end=leg["end"],ns=leg["ns"],margin=leg["margin"])
                        g.edges[s,port] = arc
                        return dict(leg,status="verified_prefix",segments=[arc],
                                    terminal_reason=previous.get("why"),prefix_trials=tried)
        if self.detours is not None and not (self.recovery and self.recovery.at_anchor):
            leg = self.detours.choose(m,g,goal,tried)
            if leg is not None:
                self.intermediate, self.prefix_source = world(leg["end"]), "observation_detour"
                return dict(leg,status="verified_prefix",terminal_reason=previous.get("why"),
                            prefix_trials=tried)
        return dict(previous, status="no_verified_prefix", terminal_reason=previous.get("why"),
                    prefix_trials=tried)

    def choose(self):
        m, g = self.mission, self.graph
        self.target = None
        if self.mode == "navigation" and isinstance(self.goal, tuple):
            self.target = self.goal
            if (dist(self.measured[:2], self.goal[:2]) < 1.e-8
                    and abs(angle(self.measured[2]-self.goal[2])) < 1.e-8):
                stop = check_motion(m.layer, self.measured, (0., 0.))
                if stop[0] == "ok":
                    return dict(ok=True, status="at_goal", version=m.version, start=m.root,
                                stationary=True)
        if not self.bridge:
            self.decision = None
            return dict(ok=False, status="unsafe_ingress", why=self.why)
        if self.mode == "exploration":
            from scout_exploration import decide
            # Older installations support only the original endpoint policies.
            # Do not retry a failed decision: that can mutate mission history twice.
            options = {"bridge": self.bridge} if "bridge" in signature(decide).parameters else {}
            self.decision = decide(m, g, policy=self.policy, **options)
            plan = self.decision["plan"]
            if not plan:
                return dict(ok=False, status=self.decision["status"])
            self.target = world(plan["end"])
            return plan
        if self.goal == "auto":
            return self._auto()
        if not self.goal:
            return dict(ok=False, status="waiting_goal")
        goal = quantize(self.goal)
        if self.terminal_profile == "evidence":
            from .terminal import skip_goal
            if skip_goal(self, goal):
                return self._approach(goal, dict(ok=False, status="terminal_gate_missing",
                                                 why=("no_score", self.terminal_evidence["missing"])))
        result = g.plan(goal)
        if (self.sim_prior and result["status"] == "unsupported_pose"
                and result["why"][0] == "unknown"):
            return self._approach(goal, result)
        if (self.sim_prior and self.prefix_profile in ("detour","probe","sensor") and result["status"] in
                ("no_candidate","hybrid_budget","edge_budget","astar_budget")
                and dist(m.root[:2],goal[:2])*T.S > (.32 if self.prefix_profile in ("probe","sensor") else 1.6)):
            return self._approach(goal,result)
        return result

    def manual_goal(self, goal):
        """A user goal or cancellation ends automatic selection for this mission."""
        if goal != "":
            quantize(goal)
        if self.reselect or self._takeover is not None:
            previous = self._takeover["old_goal"] if self._takeover else self.target
            self._takeover = dict(enabled=False, event="manual" if goal else "cancelled",
                                  old_goal=previous, new_goal=goal or None)
        self.reselect = self.target_locked = False
        self._supported_stop = None
        self.mode, self.goal = "navigation", goal
        if not goal:
            self.target = None

    def plan(self):
        if not self.reselect:
            row = self._plan_once()
            if self._takeover is not None:
                row["auto_selection"], self._takeover = self._takeover, None
            return row

        started = perf_counter()
        m = self.mission
        old = self.goal if self.target_locked else None
        row = self._plan_once()
        event = dict(enabled=True, old_goal=old, event="held" if old else "search")
        # Only a previously supported, still-locked exact stop can lose support.
        # An ingress, edge, direction or search failure alone cannot release it.
        supported = None
        if old is not None:
            body = geometry((0., 0.), (*old, 0), (0., 0.))[0]
            missing = body - m.layer.support
            supported = not missing
            if missing and self._supported_stop == (m.version-1, old):
                if row["ok"] or self.path or self.hubs or self.word:
                    raise RuntimeError("plan retained a route to an unsupported stop")
                event.update(event="released", reason="stop_support_lost",
                             old_status=row["status"], old_why=row["why"], old_stats=row["stats"],
                             missing_cells=len(missing), first_missing=min(missing))
                self.goal, self.target, self.target_locked = "auto", None, False
                row = self._plan_once()  # same mission version, no second ingest or publication
        self._supported_stop = None
        if self.target_locked:
            if event["event"] == "released":
                event["event"] = "reselected"
            elif old is None:
                event["event"] = "locked"
            if self.goal != old:
                body = geometry((0., 0.), (*self.goal, 0), (0., 0.))[0]
                supported = body <= m.layer.support
            if supported:
                self._supported_stop = m.version, self.goal
        row["auto_selection"] = dict(event, new_goal=self.target)
        row["planner_ms"] = round(1000*(perf_counter()-started), 2)
        return row

    def _plan_once(self):
        started = perf_counter()
        m, g = self.mission, self.graph
        conflict = self._goal_blocked()
        previous_evidence = self.terminal_evidence
        self.terminal_evidence = None
        if self.terminal_profile == "evidence" and conflict is None:
            from .terminal import evidence
            self.terminal_evidence = evidence(self)
        forced = self.recovery.begin(self) if self.recovery and conflict is None else None
        carry = self._remaining() if conflict is None and forced is None else None
        # A restored necessary score warrants a new goal query, even while
        # following a valid observation leg. A failed retry keeps that leg.
        now = self.terminal_evidence
        retry = None
        if (carry and carry[1] and self.intermediate and previous_evidence and now
                and previous_evidence["version"] < m.version
                and previous_evidence["goal"] == self.goal
                and previous_evidence["state"] == "no_score"
                and now["kind"] == "chart" and now["state"] == "no_common_missing_score"
                and m.scores.get(previous_evidence["missing"][:2]) is not None):
            retry = g.plan(now["grid"])
            now["retry"] = retry["status"]
            now["retry_stats"] = dict(retry["stats"])
            if retry["ok"]:
                carry = None
        points, hubs, word = [], [], ""
        if conflict is not None:
            if self.recovery:
                self.recovery.cancel(self,"goal_hard_obstacle")
            self.target = self.goal
            self.intermediate = self.prefix_source = None
            p = dict(ok=False, status="goal_hard_obstacle", why=["hard_obstacle", conflict])
        elif forced is not None:
            p = forced
        elif carry is not None and not (self.intermediate and not carry[1]):
            points, word, n_prior = carry
            hubs = [points[0]] + [q for q in self.hubs[1:] if q in points[1:]]
            p = dict(ok=True, version=m.version, status="revalidated", prior_checks=n_prior)
        else:
            carry = None
            self.intermediate = self.prefix_source = None
            if (self.sim_prior and self.path and self.mode == "exploration"
                    and self.decision and self.decision.get("plan")):
                self.feedback("invalidated")
            if retry is not None and retry["ok"]:
                # Retain the actual search work instead of querying the cache again.
                self.target = self.goal
                p = retry
            else:
                p = self.choose()
            if self.recovery:
                p = self.recovery.resolve(self,p)
        if carry is None:
            self.terminal_word = ""
        if p["ok"] and carry is None:
            if p["version"] != m.version or p["start"] != m.root:
                raise ValueError("stale route")
            if "measured_points" in p:
                points,word = p["measured_points"],p["word"]
                hubs = [points[0],points[-1]]
            elif p.get("stationary"):
                points = hubs = [self.measured[:3]]
            else:
                points, word = render_route(self.bridge, p)
                hubs = [world(s) for s in p["waypoints"]]
                if self.mode == "navigation" and self.intermediate is None:
                    extra, tail, reason = egress(m.layer, points[-1], self.goal)
                    if reason is not None:
                        p = dict(p, ok=False, status="unsafe_egress", why=reason)
                        points, hubs, word = [], [], ""
                    elif extra:
                        points += extra
                        word += tail
                        self.terminal_word = tail
                        hubs.append(extra[-1])
        self.path, self.hubs, self.word = points, hubs, word
        self.result = p
        stats = dict(astar_pops=0, hybrid_calls=0, connected=0, searches=0)
        stats.update(p.get("stats", {}))
        repairs = [edge for edge in g.edges.values() if "refinement" in edge]
        status = dict(**g.summary(), stamp_ns=m.ns, status=p["status"], ok=p["ok"],
                      search_profile=self.search_profile,
                      repair_attempts=len(repairs),
                      repair_connections=sum(edge["ok"] for edge in repairs),
                      repair_expansions=sum(edge["refinement"]["pops"] for edge in repairs),
                      measured_pose=self.measured, gear_source=self.gear_source, target=self.target, grid_root=m.root,
                      untraversed_cells=self.untraversed_cells,
                      untraversed_m2=round(self.untraversed_cells*T.S**2, 5),
                      measured_cells=len(m.measured_seen), measured_m2=round(len(m.measured_seen)*T.S**2, 5),
                      observed_cells=len(m.seen), observed_m2=round(len(m.seen)*T.S**2, 5),
                      scored=len(m.scores), veto=len(m.veto), prior_cells=len(m.prior),
                      prior_checks=p.get("prior_checks", 0), path_poses=len(points),
                      path_m=round(sum(dist(a[:2], b[:2]) for a,b in zip(points, points[1:])), 5),
                      word=word, ingress=self.bridge["word"] if self.bridge and carry is None and "measured_points" not in p else "",
                      revalidated=carry is not None or p["status"]=="revalidated", auto_locked=self.target_locked,
                      why=p.get("why"), stats=stats,
                      connectors=[s["method"] for s in p.get("segments", ())],
                      auto_failures=p.get("auto_failures", []), execution=self.last_exec,
                      map_ms=round(self.update_ms, 2),
                      planner_ms=round(1000*(perf_counter()-started), 2))
        if self.prefix_profile in ("probe","sensor"):
            status.update(probe_proof=p.get("probe_proof"))
        if self.prefix_profile == "sensor":
            status.update(scanner_profile=self.scanner_profile)
        if self.terminal_profile == "evidence":
            status.update(terminal_profile=self.terminal_profile, terminal_evidence=self.terminal_evidence)
        if self.recovery:
            status.update(recovery_profile="measured",recovery_proof=self.recovery.proof)
        if g.local_checks is not None:
            status.update(update_profile=self.update_profile, update_checks=dict(g.local_checks.stats))
        if g.port_index is not None:
            status.update(update_profile=self.update_profile, update_checks=dict(g.port_index.stats))
        if self.mode == "navigation" and isinstance(self.goal, tuple):
            distance = dist(self.measured[:2], self.goal[:2])
            yaw_error = abs(angle(self.measured[2]-self.goal[2]))
            lattice_goal = world(quantize(self.goal))
            status.update(requested_goal=self.goal, lattice_goal=lattice_goal,
                          prefix_profile=self.prefix_profile,
                          detour_proof=(self.detours.proof if self.detours and
                                        self.prefix_source=="observation_detour" else None),
                          quantization_m=dist(lattice_goal[:2], self.goal[:2]),
                          quantization_rad=abs(angle(lattice_goal[2]-self.goal[2])),
                          terminal_word=self.terminal_word,
                          planned_end=points[-1] if points else None,
                          final_goal=self.goal, intermediate=self.intermediate is not None,
                          intermediate_target=self.intermediate, prefix_source=self.prefix_source,
                          terminal_reason=p.get("terminal_reason"), prefix_trials=p.get("prefix_trials", []),
                          at_final_goal=bool(p["ok"] and self.intermediate is None and
                                             distance < 1.e-5 and yaw_error < 1.e-5 and not word),
                          remaining_goal_m=distance, remaining_goal_yaw=yaw_error)
        readers = set()
        sweep = swept_cells(points, word, readers) if points else set()
        # Verify the final serialized action sequence including both continuous
        # connectors and carried suffixes. No score is read from a previous map.
        for key in readers:
            if (key[:2] not in m.layer.support or centre(key) not in m.layer.support):
                raise ValueError("unsupported HT centre or front reader")
        reason, detail, margin = m.layer.gates(readers)
        if reason != "ok":
            raise ValueError(f"final route failed directional replay: {reason}, {detail}")
        prior_readers = sum(key[:2] not in m.scores for key in readers)
        status.update(directional_gates=len(readers), prior_gates=prior_readers,
                      scored_gates=len(readers)-prior_readers,
                      gate_margin=margin if readers else None)
        status.update(support_counts(m, sweep, "swept_"))
        if status["swept_unsupported_cells"]:
            raise ValueError("unsupported final body sweep")
        if self.sim_prior:
            # Actual Gazebo steps are pure translation, pure pivot, or stationary.
            # The nominal route metrics above must not be counted as actual motion.
            b = self.measured[:3]
            a = self.trajectory[-2] if len(self.trajectory) > 1 else b
            ds, da = dist(a[:2], b[:2]), angle(b[2]-a[2])
            if ds < 1.e-8:
                action = (0., da)
            else:
                forward = (b[0]-a[0])*cos(a[2])+(b[1]-a[1])*sin(a[2])
                action = (ds if forward >= 0 else -ds, 0.)
            end = advance((*a, 0), action)
            if dist(end[:2], b[:2]) < 1.e-7 and abs(angle(end[2]-b[2])) < 1.e-7:
                actual = geometry((0., 0.), (*a, 0), action)[0]
                status.update(support_counts(m, actual, "executed_"))
            else:
                status["executed_support_cells"] = None
        if self.mode == "exploration":
            status.update(goal_type="none", bootstrap=False, exploration_candidates=0,
                          exploration_choice=None, successor=None)
        if self.decision:
            choice = self.decision.get("choice")
            next_goal = choice.get("next_goal") if choice else None
            successor = (dict(target=world(next_goal), verified=choice["continuation"]=="verified",
                              gain_union=choice["predicted_union"], total_ns=choice["total_ns"])
                         if next_goal else None)
            status.update(goal_type=(("bootstrap" if self.decision.get("bootstrap") else "hub")
                                     if choice else "none"),
                          bootstrap_proof=self.decision.get("bootstrap_proof"),
                          decision_version=self.decision["version"],
                          decision_status=self.decision["status"], successor=successor,
                          decision_causes=self.decision.get("causes", []),
                          bootstrap=self.decision.get("bootstrap", False),
                          bootstrap_attempted=self.decision.get("bootstrap_attempted", False),
                          decision_id=self.decision.get("decision_id"),
                          verified_continuations=self.decision.get("verified_continuations", 0),
                          exploration_choice=self.decision.get("choice"),
                          last_feedback=self.decision.get("last_feedback"),
                          continuation_trials=self.decision.get("continuation_trials", 0),
                          exploration_candidates=len(self.decision.get("candidates", ())))
        status["planner_ms"] = round(1000*(perf_counter()-started), 2)
        return status
