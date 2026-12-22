"""Necessary final HT readers on the current page. Never a movement authorization."""
from functools import lru_cache
from math import dist, pi

from . import lattice as T
from .motion import advance, angle, direct, geometry, template
from .terrain import world


def _common(options):
    """Intersect reader locations and channels, retaining each maneuver's threshold."""
    if not options:
        return ()
    keys = set.intersection(*({q[:3] for q in readers} for _, readers in options))
    return tuple((key, tuple((name, min(q[3] for q in readers if q[:3] == key))
                             for name, readers in options)) for key in sorted(keys))


@lru_cache(maxsize=32)
def required(goal, address):
    """Only geometry is cached. Use exactly the connector family accepted by egress."""
    from .engine import short_turns
    start = world(address)
    aligned = dist(start[:2], goal[:2]) < 1.e-10
    target = (*start[:2], goal[2]) if aligned else goal
    initial = (*start, 0)
    options = []
    empty = False
    for i, actions in enumerate(direct(initial, (*target, None))):
        if any(abs(w) > pi for _, w in actions):
            continue
        p = initial
        last = None
        for action in short_turns(actions):
            if any(action):
                last = p, action
            p = advance(p, action)
        if dist(p[:2], target[:2]) >= 1.e-9 or abs(angle(p[2]-target[2])) >= 1.e-9:
            continue
        if last is None:
            empty = True
        else:
            options.append((f"tail_{i}", geometry((0., 0.), *last)[1]))
    if empty:
        # A zero-length tail has no HT readers. If the search still has to
        # enter this chart pose, every nonempty chart path ends with one atom.
        for cmd in T.CMDS:
            x, y, h = T.step(address, T.invert(cmd))
            keys = template(h, cmd)[1]
            options.append((cmd, {(x+dx, y+dy, k, z) for dx, dy, k, z in keys}))
    kind = "chart" if empty and len(options) == len(T.CMDS) else "continuous"
    return kind, _common(options)


def evidence(e):
    """Report only facts provable now, even if planning is carrying a different prefix."""
    from .engine import quantize, check_motion
    m = e.mission
    if not isinstance(e.goal, tuple) or e.mode != "navigation":
        return None
    goal = quantize(e.goal)
    kind, common = required(e.goal, goal)
    out = dict(version=m.version, stamp_ns=m.ns, goal=e.goal, grid=goal, kind=kind,
               state="no_common_reader", readers=[], search_skipped=False)
    if dist(e.measured[:2], e.goal[:2]) < 1.e-8 and abs(angle(e.measured[2]-e.goal[2])) < 1.e-8:
        stop = check_motion(m.layer, e.measured, (0., 0.))
        if stop[0] == "ok":
            out["state"] = "stationary"
        else:
            out.update(state="unsupported_stop", reason=stop[:2])
        return out
    if not e.bridge:
        out["state"] = "unsafe_ingress"
        return out
    if kind == "chart" and m.root[:3] == goal:
        out["state"] = "empty_chart_path"
        return out
    stop = check_motion(m.layer, (*e.goal, 0), (0., 0.))
    if stop[0] != "ok":
        out.update(state="unsupported_stop", reason=stop[:2])
        return out
    for key, thresholds in common:
        if key[:2] not in m.layer.support:
            out.update(state="unsupported_reader", reason=key)
            return out
        checks = {cmd: m.layer.gates(((*key, z),))[:2] for cmd, z in thresholds}
        out["readers"].append(dict(key=key, thresholds=thresholds, checks=checks))
        if all(v[0] == "no_score" for v in checks.values()):
            out.update(state="no_score", missing=key)
            break
    else:
        if common:
            out["state"] = "no_common_missing_score"
    return out


def skip_goal(e, goal):
    """Keep normal planning for continuous egress, near goals and all other failures."""
    q = e.terminal_evidence
    m = e.mission
    if not (q and q["version"] == m.version and q["goal"] == e.goal and q["grid"] == goal
            and q["kind"] == "chart" and q["state"] == "no_score"):
        return False
    if dist(m.root[:2], goal[:2])*T.S <= (1.6 if e.prefix_profile == "detour" else .32):
        return False
    if not m.layer.ok(m.root) or not m.layer.ok(goal):
        return False
    q["search_skipped"] = True
    return True
