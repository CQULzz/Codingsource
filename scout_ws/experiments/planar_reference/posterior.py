"""Acyclic optimization on a *frozen* XY sequence, followed by original safety checks."""
from collections import Counter
from math import atan2, cos, dist, pi, sin
from inputs import T, compact, enumerate_readers, next_motion, sha
from scout_navigation import motion, terrain
from scout_navigation.connect import hit, turns
from scout_navigation.engine import (check_motion, egress, render_route,
                                     support_counts, swept_cells)
from scout_navigation.motion import angle, centre
from scout_navigation.terrain import pose


def cold():
    for f in (terrain._spans, motion.template, T.template, T.ns, turns):
        f.cache_clear()


def fixed_dp(layer, root, target, xy, frozen_sha, audit):
    """The DP can only turn, then traverse exactly the next adjacent XY edge.

    Only a single cheapest prefix is needed per (index,heading,last gear).
    Checks on this fixed map do not depend on preceding motion.
    """
    assert sha(compact(xy)) == frozen_sha and isinstance(xy, tuple)
    assert root[:2] == xy[0] and target[:2] == xy[-1]
    pose(root)
    pose(target, goal=True)
    best = {root: (0, '')}
    audit.update(layers=[], denials=[], candidates=0, accepted=0)
    for i in range(1, len(xy)+1):
        last = i == len(xy)
        a, b = xy[i-1], xy[-1] if last else xy[i]
        if last:
            options = [(target[2], '')]
        else:
            dx, dy = b[0]-a[0], b[1]-a[1]
            assert max(abs(dx), abs(dy)) == 1
            forward = T.V.index((dx, dy))
            options = [(forward, 'F'), ((forward+8) % 16, 'R')]
        following = {}
        row = dict(step=i, source=a, to=b, terminal=last, previous=len(best),
                   first_denial=len(audit['denials']))
        audit['layers'].append(row)
        for u, (cost, prefix) in sorted(best.items()):
            assert u[:2] == a
            for heading, drive in options:
                for spin in turns(u[2], heading):
                    move = spin+drive
                    value, v = cost, u
                    audit['candidates'] += 1
                    for j, c in enumerate(move+('S' if last else '')):
                        reason, key, _ = layer.check(v, c)
                        if reason != 'ok':
                            audit['denials'].append(dict(step=i, start=u, move=move, at=v, atom=j,
                                                         cmd=c, reason=reason, key=key))
                            break
                        if c != 'S':
                            value += T.ns(v[2], c)
                            v = T.next_state(v, c)
                    else:
                        assert v[:2] == b and v[2] == heading
                        if last and not hit(v, target):
                            audit['denials'].append(dict(step=i, start=u, move=move, at=v, atom=len(move),
                                                         cmd='S', reason='terminal_gear', key=target[3]))
                            continue
                        audit['accepted'] += 1
                        label = value, prefix+move
                        if v not in following or label < following[v]:
                            following[v] = label
        row.update(labels=[(v, g) for v, (g, _) in sorted(following.items())],
                   denials=len(audit['denials'])-row['first_denial'])
        if not following:
            audit['exhausted'] = i
            break
        best = following
    audit['reasons'] = dict(Counter(f['reason'] for f in audit['denials']))
    assert audit['candidates'] == audit['accepted'] + len(audit['denials'])
    if 'exhausted' in audit:
        return None
    value, word, end = min((g, w, v) for v, (g, w) in best.items())
    v, trace = root, [root[:2]]
    for c in word:
        v = T.next_state(v, c)
        if c in 'FR':
            trace.append(v[:2])
    assert v == end and hit(end, target) and tuple(trace) == xy and sha(compact(trace)) == frozen_sha
    return dict(word=word, start=root, end=end, ns=value, reproduced_xy_sha256=sha(compact(trace)))


def connect_goal(layer, bridge, plan, goal, want):
    points, word = render_route(bridge, plan)
    extra, tail, why = egress(layer, points[-1], goal)
    if why:
        return dict(status='unsafe_egress', why=why)
    gear = plan['end'][3]
    for c in tail:
        if c in 'FR':
            gear = 1 if c == 'F' else -1
    if want is not None and gear != want:
        return dict(status='egress_gear', gear=gear, requested=want)
    points.extend(extra)
    word += tail
    assert dist(points[-1][:2], goal[:2]) < 1.e-9 and abs(angle(points[-1][2]-goal[2])) < 1.e-9
    metres = sum(dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
    yaw = sum(abs(angle(b[2]-a[2])) for a, b in zip(points, points[1:]))
    return dict(status='connected', points=points, word=word, tail=tail, gear=gear, metres=metres,
                abs_yaw_rad=yaw, nominal_with_connectors=metres+yaw*2/pi,
                pivots=word.count('+')+word.count('-'), forward=word.count('F'), reverse=word.count('R'))


def sweep_audit(layer, route):
    m = layer.m
    points, word = route['points'], route['word']
    readers, independent = set(), set()
    body = swept_cells(points, word, readers)
    for a, b, c in zip(points, points[1:], word):
        independent.update(enumerate_readers(a, b, c))
    lack = sorted(independent-readers)
    unsupported = sorted({q for k in readers for q in (centre(k), k[:2]) if q not in layer.support})
    missing = sorted(body-layer.support)
    why = layer.gates(sorted(readers))
    counts = support_counts(m, body, 'swept_')
    assert counts['swept_unsupported_cells'] == len(missing)
    prior = sum(k[:2] not in m.scores for k in readers)
    return dict(ok=not (lack or unsupported or missing) and why[0]=='ok',
                directional_gates=len(readers), independent_readers=len(independent),
                skipped_readers=lack, conservative_extras=sorted(readers-independent),
                prior_gates=prior, scored_gates=len(readers)-prior, verdict=why,
                unsupported_readers=unsupported, unsupported_body=missing,
                gates_sha256=sha(compact(sorted(readers))), body_sha256=sha(compact(sorted(body))), **counts)


def preview(layer, measured, route):
    """Match Path yaw encoding and first index. Never dispatch to a device or simulator."""
    points = [(x, y, angle(2*atan2(sin(yaw/2), cos(yaw/2)))) for x, y, yaw in route['points']]
    assert dist(measured[:2], points[0][:2]) < 1.e-5 and abs(angle(measured[2]-points[0][2])) < 1.e-5
    initial = 1 if len(points) > 1 else 0
    index, ds, yaw = next_motion(measured[:3], points, initial, .6, 1.2)
    why = check_motion(layer, measured, (ds, yaw))
    moving = bool(ds or yaw)
    aligned = (index < len(points) and index > 0 and motion.name((ds, yaw)) == route['word'][index-1]
               if moving else index == len(points) and not route['word'])
    return dict(ok=why[0]=='ok' and aligned, initial_index=initial, index=index, ds=ds, yaw=yaw,
                aligned=aligned, verdict=why, dispatched=False)
