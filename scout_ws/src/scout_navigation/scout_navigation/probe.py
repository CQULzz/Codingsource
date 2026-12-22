"""Short reversible observation legs on the reachable side of a missing HT reader."""
from heapq import heappop, heappush
from math import dist

from . import lattice as T
from .storage import SIZE


def probe(m, target, *, cap=160):
    """Explore from the current root only. Never pass an unscored transition.

    The observation site must be directly measured and not yet driven. It
    terminates a verified improving translation just before the first missing
    directional reader. Require that the inverse word can be executed from
    the actual arrival gear, and that it reaches the original grid pose.
    """
    start = m.root
    initial = dist(start[:2],target[:2])
    layer = m.layer
    if not layer.ok(start) or not layer.ok(target) or initial*T.S <= .32:
        return None
    q = [(initial,0,start,"")]
    costs = {start:0}
    chosen = None
    expanded = 0
    while q and expanded < cap:
        d,cost,u,word = heappop(q)
        if costs[u] != cost:
            continue
        expanded += 1
        progress = (initial-d)*T.S
        if word and word[-1] in "FR" and progress >= .20:
            c = word[-1]
            x,y = u[:2]
            v = T.next_state(u,c)
            reason, key, _ = layer.check(u,c)
            if (reason=="no_score" and dist(v[:2],target[:2])<d and
                    (x,y) in m.direct and m.tiles[x//SIZE,y//SIZE]["undriven"][y%SIZE,x%SIZE]
                    and layer.ok(u)):
                inverse = T.invert(word)
                back = layer.replay(u,inverse,audit=True)
                if back["ok"] and back["end"][:3]==start[:3]:
                    rank = d,cost,u
                    if chosen is None or rank<chosen[0]:
                        chosen = rank,word,inverse,key,back
        for c in T.CMDS:
            v = T.next_state(u,c)
            nc = cost+T.ns(u[2],c)
            if (nc >= costs.get(v,10**30) or nc>3000000000 or
                    dist(v[:2],start[:2])*T.S>1.60 or not layer.ok(u,c)):
                continue
            costs[v] = nc
            heappush(q,(dist(v[:2],target[:2]),nc,v,word+c))
    if chosen is None:
        return None
    (d,cost,u),word,inverse,missing,back = chosen
    proof = layer.replay(start,word,audit=True)
    assert proof["ok"] and proof["end"]==u and proof["ns"]==cost
    return dict(proof,version=m.version,start=start,word=word,waypoints=[start,u],segments=[],
                stats=dict(astar_pops=0,hybrid_calls=0,connected=0,searches=0,
                           probe_expansions=expanded,probe_cap=cap),
                probe_proof=dict(version=m.version,root=start,end=u,missing_reader=missing,
                                 progress_m=(initial-d)*T.S,return_word=inverse,return_end=back["end"],
                                 approach_margin=proof["margin"],return_margin=back["margin"],
                                 prior_checks=proof["prior_checks"]+back["prior_checks"]))
