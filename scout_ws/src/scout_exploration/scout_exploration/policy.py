"""Adapted from Codingsource 148492cf research/xytheta_prototype/explore.py.

The navigator owns all map evidence, execution, and route certification. This
module keeps only per-mission outcome and measurement bookkeeping. One call
works against a single, serially accessed version of the shared graph.
"""
from copy import copy
from dataclasses import dataclass, field
from math import atan2, hypot, pi, remainder
from time import perf_counter_ns
from uuid import uuid4

from scout_navigation import lattice as T
from scout_navigation.connect import lower
from scout_navigation.explore import frontier
from .path_value import views as _station_views


MIN_STEP_M = .32
TRADITIONAL = ("frontier_nearest_ticks","nearest_ticks","gain_ticks")


def _lookahead_graph(graph):
    """Discard speculative searches after ranking. Keep the real first-leg cache."""
    probe = copy(graph)
    for key in ("edges", "solution", "neighbors", "previous"):
        setattr(probe, key, getattr(graph, key).copy())
    probe.layer = copy(graph.layer)
    probe.layer.cache = graph.layer.cache.copy()
    probe.layer.map = probe.layer
    return probe


@dataclass
class _History:
    version: int = -1
    session: str = field(default_factory=lambda: uuid4().hex)
    counts: dict = field(default_factory=dict)
    cooldown: dict = field(default_factory=dict)
    retry: dict = field(default_factory=dict)
    last_feedback: dict = field(default_factory=dict)
    serial: int = 0
    reported: int = 0


def _history(m):
    if not hasattr(m, "_scout_exploration"):
        m._scout_exploration = _History()
    return m._scout_exploration


def coverage(mission):
    """Cumulative unique measured terrain, never the set of navigable cells.

    Mission.measured_seen accumulates the world cells in the admitted me masks.
    No duplicate terrain store is needed. Changes are relative to the previous
    sampled map version, including when several ingests occur between decisions.
    """
    m = mission
    h = _history(m)
    if h.version != m.version:
        previous = h.counts.get("measured_cells", 0)
        count = len(m.measured_seen)
        h.counts = dict(version=m.version, stamp_ns=m.ns, measured_cells=count,
                        new_cells=count-previous, measured_m2=round(count*T.S**2, 8),
                        new_m2=round((count-previous)*T.S**2, 8),
                        veto_cells=len(m.veto), hard_cells=len(m.hard),
                        prior_cells=len(m.prior))
        h.version = m.version
    return h.counts.copy()


def report(mission, decision, outcome):
    """Record one terminal execution event. Repeated/older reports are ignored."""
    if outcome not in ("failed", "stalled", "invalidated", "reached"):
        raise ValueError("unknown terminal outcome")
    if not decision or decision.get("plan") is None:
        return False
    h = _history(mission)
    serial = decision["decision_id"]
    if (decision["task"] != mission.task or decision["version"] > mission.version
            or serial > h.serial or decision["session"] != h.session):
        raise ValueError("decision does not belong to this mission")
    if serial <= h.reported:
        return False
    xy = tuple(decision["plan"]["end"][:2])
    h.reported = serial
    # Cool a physical target across heading aliases and small hub movements.
    # Only observed map revisions advance the timeout, never decision calls.
    ttl = {"invalidated": 1, "reached": 2, "failed": 3, "stalled": 4}[outcome]
    h.cooldown[xy] = mission.version + ttl
    h.last_feedback = dict(goal_xy=xy, outcome=outcome, version=mission.version,
                           decision_id=serial, retry_version=mission.version+ttl)
    return True


def _headings(heads, root, dx, dy, limit):
    bearing = atan2(dy, dx)
    options = []
    for yaw in (bearing, bearing+pi, T.TH[root[2]]):
        h = min(heads, key=lambda a: (abs(remainder(T.TH[a]-yaw, 2*pi)), a))
        if h not in options:
            options.append(h)
    return (options + sorted(set(heads)-set(options)))[:limit]


def _cause(m, reason, key):
    if reason in ("unknown", "no_score", "unpaid_score"):
        return "insufficient_evidence"
    if reason == "obstacle":
        return "hard_obstacle" if tuple(key) in m.hard else "temporary_veto"
    if reason in ("direction", "direction_veto", "latched_low"):
        return "direction_rejected"
    return "unverified"


def _diagnose(m, leg):
    """Separate missing support from explicit denials and incomplete search."""
    causes = set()
    if "why" in leg:
        causes.add(_cause(m, *leg["why"]))
    if leg["status"].endswith("_budget"):
        causes.add("search_budget")
    for edge in leg.get("failures", ()):
        if (edge.get("hybrid") or {}).get("status") == "budget":
            causes.add("search_budget")
        for check in edge["cluster"]["first_denials"]:
            causes.add(_cause(m, check["reason"], check["key"]))
    if leg["status"] == "no_candidate":
        # This is disconnection in the searched graph, not the physical world.
        causes.add("no_graph_route")
    return sorted(causes or {"unverified"})


def _menu(m, graph, history, shortlist, heading_options, out, *, bootstrap=False):
    history.cooldown = {p: v for p, v in history.cooldown.items() if m.version < v}
    history.retry = {p: v for p, v in history.retry.items() if m.version < v}
    sites, gains, eligible = [], {}, []
    pool = graph.bootstrap_sites() if bootstrap else graph.sites
    in_place = frontier(m, m.root[:2]) if bootstrap else frozenset()
    for xy, heads, _ in pool.values():
        if bootstrap and xy not in m.prior:
            continue
        dx, dy = xy[0]-m.root[0], xy[1]-m.root[1]
        distance = hypot(dx, dy)
        if not heads or distance*T.S <= MIN_STEP_M:
            continue
        if any(hypot(xy[0]-x, xy[1]-y)*T.S <= MIN_STEP_M for x, y in history.cooldown):
            out["cooling_sites"] += 1
            continue
        eligible.append((xy, heads, dx, dy, distance))
    # Same version and default 60-cell / 96-ray supercover as frontier().
    # Keep station order, raw views and bootstrap subtraction distinct.
    visible = _station_views(m, [row[0] for row in eligible]) if eligible else {}
    for xy, heads, dx, dy, distance in eligible:
        gain = visible[xy] - in_place
        if not gain:
            continue
        gains[xy] = gain
        heads = _headings(heads, m.root, dx, dy, heading_options)
        defer = history.retry.get(xy) == m.version+1
        if bootstrap:
            # Order by travel-time lower bound, so an arbitrary x/y tie cannot
            # eliminate both straight approaches before path verification.
            distance = min(lower(m.root, (*xy, h, None)) for h in heads)
        sites.append((defer, xy not in graph.unvisited, -len(gain), distance, xy, heads))
    if not bootstrap and out["policy"] == "frontier_nearest_ticks":
        from .traditional import nominate
        return nominate(m,sites,gains,shortlist,out), gains
    if not sites:
        return [], gains
    # Keep the closest view as well as high-gain unvisited views so that a
    # disconnected cluster cannot monopolize the entire shortlist.
    sites.sort()
    near = min(sites, key=lambda s: (s[0], s[3], s[4]))
    if shortlist > 1 and near not in sites[:shortlist]:
        sites[shortlist-1] = near
    return [(*xy, h, None) for *_, xy, heads in sites[:shortlist] for h in heads], gains


def _same_menu(out, gains):
    """Rank the certified first legs without planning again or mutating the graph."""
    rate, projected = [], []
    for row in out["candidates"]:
        u = row["end"]
        tie = (row["ns"], -row["margin"], u)
        single = (-row["gain"] * 1e9 / row["ns"], *tie, ())
        rate.append(single)
        projected.append(single)
        if out["bootstrap"]:
            continue
        for v in out["ports"]:
            if hypot(v[0]-u[0], v[1]-u[1])*T.S <= MIN_STEP_M:
                continue
            total = row["ns"] + lower(u, v) + out["sense_ns"]
            if total <= out["budget_ns"]:
                count = row["gain"] + len(gains[v[:2]] - gains[u[:2]])
                projected.append((-count * 1e9 / total, *tie, v))
    one, two = min(rate), min(projected)
    chosen = out["choice"]["end"]
    return dict(rate_end=one[3], rate_score=-one[0], approx_end=two[3],
                approx_next=two[4] or None, approx_score=-two[0],
                first_diff_rate=one[3] != chosen, first_diff_approx=two[3] != chosen)


def _continuations(out, ports, gains, query, max_trials, attempts=None):
    """Prioritize pairs by a rate upper bound, then check actual directed legs."""
    sense = out["sense_ns"]
    candidates = out["candidates"]
    pairs = []
    for i, row in enumerate(candidates):
        u = row["end"]
        for v in ports:
            # A follow-up should also be selectable once the first goal is
            # reached. Avoid valuing a near-duplicate that would be cooled.
            if hypot(v[0]-u[0], v[1]-u[1])*T.S <= MIN_STEP_M:
                continue
            extra = len(gains[v[:2]] - gains[u[:2]])
            if not extra:
                continue
            total = row["ns"] + lower(u, v) + sense
            count = row["gain"] + extra
            bound = count*1e9/total
            if total <= out["budget_ns"] and bound > row["score"]:
                pairs.append((-bound, i, v, count, total))
    out["promising_pairs"] = len(pairs)
    incumbent = max(row["score"] for row in candidates)
    for neg_bound, i, v, count, total in sorted(pairs):
        if -neg_bound < incumbent:
            # The remaining optimistic rates cannot change the selected leg.
            break
        row = candidates[i]
        if -neg_bound <= row["score"]:
            continue
        if out["policy"] == "approx":
            # Deliberately only a cost estimate for the comparison policy.
            row.update(score=-neg_bound, next_goal=v, total_ns=total,
                       predicted_union=count, continuation="lower_bound")
            incumbent = max(incumbent, row["score"])
            continue
        if out["continuation_trials"] >= max_trials:
            out["continuations_truncated"] = True
            break
        out["continuation_trials"] += 1
        follow = query(v, start=row["end"])
        if attempts is not None:
            attempts.append((i,v,follow))
        if not follow:
            continue
        lower_ns = total
        total = row["ns"] + follow["ns"] + sense
        out["continuation_checks"].append(dict(start=row["end"], goal=v, end=follow["end"],
                                                lower_total_ns=lower_ns, total_ns=total,
                                                within_budget=total <= out["budget_ns"]))
        if total > out["budget_ns"]:
            out["failures"].append(dict(start=row["end"], goal=v, status="time_budget"))
            continue
        out["verified_continuations"] += 1
        score = count*1e9/total
        if score > row["score"]:
            row.update(score=score, next_goal=v, predicted_union=count, total_ns=total,
                       next_word=follow["word"], next_end=follow["end"],
                       continuation="verified", next_margin=follow["margin"])
            incumbent = max(incumbent, score)


def decide(mission, graph, *, policy="pair", budget_ns=15_000_000_000,
           sense_ns=100_000_000, shortlist=4, heading_options=2,
           max_continuations=6, plan_limits=None, route_audit=False, bridge=None):
    """Choose only a verified first leg. All gains and times are predictions."""
    started = perf_counter_ns()
    m = mission
    if graph.m is not m:
        raise ValueError("roadmap and mission must be the same instance")
    traditional = policy in TRADITIONAL
    variant = not traditional and policy not in ("pair", "rate", "gain", "nearest", "approx", "escape")
    if traditional and sense_ns != 100_000_000:
        raise ValueError("traditional controls require one 100 ms arrival acknowledgement")
    if variant or route_audit:
        from .path_value import MODES, evaluate, requests
        if variant and policy not in MODES:
            raise ValueError("unknown route policy")
        if route_audit and policy not in ("pair","pair_fixed"):
            raise ValueError("use pair or pair_fixed for the common-menu route audit")
        if sense_ns != 100_000_000:
            raise ValueError("route evaluation expects one 100 ms arrival acknowledgement")
    if (not isinstance(policy,str)
            or any(type(n) is not int or n < low for n, low in
                   ((budget_ns, 1), (sense_ns, 0), (shortlist, 1),
                    (heading_options, 1), (max_continuations, 0)))):
        raise ValueError("invalid exploration policy or limits")
    limits = dict(max_edges=12, max_hybrid=1, hybrid_cap=120, astar_cap=600)
    if plan_limits is not None:
        if not set(plan_limits) <= set(limits) or any(type(n) is not int or n < 0
                                                      for n in plan_limits.values()):
            raise ValueError("invalid roadmap limits")
        limits.update(plan_limits)
    h = _history(m)
    counts = coverage(m)
    out = dict(task=m.task, version=m.version, root=m.root, policy=policy,
               observed=counts["measured_cells"], coverage=counts, budget_ns=budget_ns,
               sense_ns=sense_ns, candidates=[], failures=[], continuation_trials=0,
               continuation_checks=[], bootstrap=False, bootstrap_attempted=False,
               verified_continuations=0, continuations_truncated=False, cooling_sites=0,
               last_feedback=h.last_feedback.copy(), plan=None)

    def finish(status):
        if (m.version, m.root) != (out["version"], out["root"]):
            raise RuntimeError("mission changed while deciding")
        out.update(status=status, decision_ms=round((perf_counter_ns()-started)/1e6, 3))
        return out

    if m.layer is None:
        return finish("waiting_observation")
    graph.refresh()
    if not m.layer.ok(m.root):
        out["why"] = m.layer.why(m.root, "S")
        out["causes"] = [_cause(m, *out["why"])]
        return finish("unsafe_root")

    def query(goal, start, planner=graph):
        p = planner.plan(goal, start=start, **limits)
        if not p["ok"]:
            out["failures"].append(dict(start=start, goal=goal, status=p["status"],
                                        stats=p["stats"], causes=_diagnose(m, p)))
            return None
        if (p["task"] != m.task or p["version"] != m.version or p["start"] != start
                or p["end"][:3] != goal[:3] or p["ns"] <= 0):
            raise ValueError("inconsistent roadmap result")
        return p

    plans = []
    attempted = []
    for bootstrap in (False, True):
        if bootstrap:
            if not (m.prior and m.measured_seen and m.root[:2] in m.prior
                    and hasattr(graph, "bootstrap_sites")):
                break
            out["bootstrap_attempted"] = True
        ports, gains = _menu(m, graph, h, shortlist, heading_options, out, bootstrap=bootstrap)
        attempted.extend(ports)
        for goal in ports:
            if lower(m.root, goal) + sense_ns > budget_ns:
                out["failures"].append(dict(start=m.root, goal=goal, status="time_budget",
                                            stats={}, causes=["time_budget"]))
                continue
            leg = query(goal, start=m.root)
            if not leg:
                continue
            if bootstrap:
                proof = graph.bootstrap_proofs[goal[:3]]
                if (proof["version"] != m.version or proof["end"] != leg["end"]
                        or proof["approach"] != leg["word"]
                        or proof["return_end"][:3] != m.root[:3]):
                    out["failures"].append(dict(start=m.root, goal=goal,
                                                status="bootstrap_proof_mismatch"))
                    continue
            dt = leg["ns"] + sense_ns
            total = dt
            if bootstrap and policy == "escape":
                back = m.layer.replay(leg["end"], proof["return_word"], audit=True)
                if not back["ok"] or back["end"][:3] != m.root[:3]:
                    out["failures"].append(dict(start=leg["end"], goal=m.root,
                                                status="bootstrap_return_rejected"))
                    continue
                total += back["ns"]
            if total > budget_ns:
                out["failures"].append(dict(start=m.root, goal=goal, status="time_budget",
                                            stats=leg["stats"]))
                continue
            count = len(gains[goal[:2]])
            value = {"gain": count, "nearest": -dt}.get(policy, count*1e9/total)
            if not any(c in "FR" for c in leg["word"]):
                raise ValueError("exploration requires a translation")
            plans.append(leg)
            out["candidates"].append(dict(goal=goal, end=leg["end"], gain=count, ns=dt,
                                          predicted_union=count, total_ns=total, score=value,
                                          next_goal=None, continuation="none",
                                          bootstrap=bootstrap,
                                          unvisited=not bootstrap and goal[:2] in graph.unvisited,
                                          margin=leg["margin"]))
            if bootstrap:
                out["candidates"][-1]["bootstrap_proof"] = proof.copy()
                if policy == "escape":
                    out["candidates"][-1].update(return_verified=True, return_word=proof["return_word"],
                                                 escape="bootstrap_retreat", only_retreat_verified=True)
        if plans:
            out["bootstrap"] = bootstrap
            break
    out["ports"] = ports
    if not attempted:
        out["causes"] = ["cooldown" if out["cooling_sites"] else
                         "no_sites" if not graph.sites else "no_eligible_view"]
        return finish("cooldown" if out["cooling_sites"] else "no_predicted_frontier")
    if not plans:
        out["causes"] = sorted({cause for f in out["failures"]
                                for cause in f.get("causes", (f["status"],))})
        # Rotate an exhausted shortlist on the next observation, without
        # blacklisting a destination because a bounded search timed out.
        if all(f["status"] != "time_budget" for f in out["failures"]):
            h.retry.update((t[:2], m.version+2) for t in attempted)
        return finish("no_verified_service")
    attempts = [] if variant or route_audit else None
    family = MODES[policy][0] if variant else policy
    rows = out["candidates"]
    if variant:
        proposed = [] if out["bootstrap"] else requests(out,gains,max_continuations,MIN_STEP_M)
        out["proposals"] = proposed
        probe = _lookahead_graph(graph) if family == "pair" and proposed else None
        for i,v in proposed:
            if family == "rate":
                continue
            if family == "approx":
                attempts.append((i,v,None))
                continue
            out["continuation_trials"] += 1
            start = rows[i]["end"]
            follow = query(v,start=start,planner=probe)
            attempts.append((i,v,follow))
            if follow:
                out["verified_continuations"] += 1
                out["continuation_checks"].append(dict(start=start,goal=v,end=follow["end"]))
    elif not out["bootstrap"] and family in ("pair", "approx"):
        _continuations(out, ports, gains, query, max_continuations, attempts)
    best = None
    if traditional:
        from .traditional import rank
        from .path_value import requests
        out["proposals"] = ([] if out["bootstrap"] or policy == "frontier_nearest_ticks"
                            else requests(out,gains,max_continuations,MIN_STEP_M))
        best = rank(m,out,plans,gains,bridge)
        if best == -1:
            out["causes"] = ["no_positive_gain_within_budget"]
            return finish("no_verified_service")
    elif variant or route_audit:
        best = evaluate(m,out,plans,gains,attempts,bridge=bridge,compare=route_audit)
        if best == -1:
            out["causes"] = ["no_positive_gain_within_budget"]
            return finish("no_verified_service")
    if policy == "escape" and not out["bootstrap"]:
        from .escape import choose_escape
        best = choose_escape(m, out, plans, gains, query, max_continuations, MIN_STEP_M)
        if best is None:
            return finish("no_verified_return")
    elif best is None:
        best = min(range(len(rows)), key=lambda i: (-rows[i]["score"], rows[i]["ns"],
                                                    -rows[i]["margin"], rows[i]["end"]))
    h.serial += 1
    out.update(plan=plans[best], choice=rows[best], decision_id=h.serial, session=h.session)
    # The existing navigation log forwards the choice but not the whole menu.
    # Compute the two counterfactual rankings *after* the actual selection.
    out["choice"]["policy"] = policy
    if traditional:
        out["choice"]["traditional_audit"] = out["traditional_audit"]
    elif variant:
        out["choice"]["route_audit"] = out["route_audit"]
    else:
        out["choice"]["same_menu"] = _same_menu(out, gains)
    if out["bootstrap"]:
        out["bootstrap_proof"] = rows[best]["bootstrap_proof"]
    return finish("selected")
