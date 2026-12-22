"""Same posterior as first round, with the input displacement check extended to T.V."""
import hashlib
import json
from scout_navigation import lattice as T
from scout_navigation.connect import hit, turns
from scout_navigation.terrain import pose
from collections import Counter


def sha(b):
    return hashlib.sha256(b).hexdigest()


def compact(row):
    return json.dumps(row, separators=(',', ':'), sort_keys=True, allow_nan=False).encode()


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
            assert (dx, dy) in T.V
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


