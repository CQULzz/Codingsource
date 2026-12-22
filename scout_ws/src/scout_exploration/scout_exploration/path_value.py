"""Score frozen, verified routes without advancing the map or issuing commands."""
from collections import defaultdict
from functools import lru_cache
from hashlib import sha256
import json
from math import ceil, dist, hypot, pi, remainder, tau
from time import perf_counter_ns

import numpy as np

from scout_navigation import lattice as T
from scout_navigation.connect import cluster, lower, quote
from scout_navigation.explore import _rays
from scout_navigation.storage import SIZE


TICK = 100_000_000
SUFFIX = ("fixed", "ticks", "path", "path_ticks")
MODES = {f"{name}_{variant}": (name, variant) for name in ("pair","rate","approx") for variant in SUFFIX}


def samples(start, word):
    """XY cells of each translated control readback. Pivots do not add views."""
    p, ticks, points = start, 1, set()  # one acknowledgement after arrival
    for cmd in word:
        q = T.next_state(p, cmd)
        ds, da = T.signed(p[2], cmd)
        n = ceil(max(abs(ds)/.06, abs(da)/.12)-1.e-9)
        ticks += n
        if ds:
            for j in range(1,n):
                f = .06*j/abs(ds)
                points.add(tuple(round(p[k]+f*(q[k]-p[k])) for k in (0,1)))
            points.add(q[:2])
        p = q
    return p, ticks, frozenset(points)


def travel_ticks(start, word):
    """Moving ticks only, excluding the one acknowledgement per station."""
    return samples(start, word)[1]-1


def ingress(bridge, root):
    """The caller may supply the exact, already checked continuous entrance."""
    if bridge is None:
        return 0, frozenset(), 0
    if bridge["root"] != root:
        raise ValueError("misaligned ingress")
    points, ticks, nominal = set(), 0, 0
    for p,q in zip(bridge["points"], bridge["points"][1:]):
        ds = dist(p[:2], q[:2])
        da = abs(remainder(p[2]-q[2], tau))
        if min(ds,da) > 1.e-7:
            raise ValueError("expected pure pivot or translation")
        n = max(0,ceil(max((ds-1.e-5)/.06, (da-1.e-6)/.12)))
        ticks += n
        nominal += round((ds+da*2/pi)*1.e9)
        if ds > 1.e-7:
            for j in range(1,n+1):
                frac = min(1.,j*.06/ds)
                points.add(tuple(round((p[k]+frac*(q[k]-p[k]))/T.S) for k in (0,1)))
    return ticks, frozenset(points), nominal


def requests(out, gains, max_trials, min_step):
    """A common, bounded proposal list, independent of any verification result.

    Station rates order the search only. A zero marginal endpoint gain cannot
    exclude a path. No incumbent score from the old policy prunes this list.
    """
    priority = []
    for i,row in enumerate(out["candidates"]):
        u = row["end"]
        for v in out["ports"]:
            if hypot(u[0]-v[0],u[1]-v[1])*T.S <= min_step:
                continue
            least = row["ns"]+lower(u,v)+out["sense_ns"]
            if least > out["budget_ns"]:
                continue
            count = len(gains[u[:2]] | gains[v[:2]])
            priority.append((-count*1.e9/least,i,v))
    out["proposal_count"] = len(priority)
    out["continuations_truncated"] = len(priority)>max_trials
    return [(i,v) for _,i,v in sorted(priority)[:max_trials]]


@lru_cache(maxsize=1)
def _offsets():
    """Reuse the navigator's supercover groups, including simultaneous corner hits."""
    rays = _rays(60,96)
    width = 3*SIZE
    table = np.empty((len(rays), max(map(len,rays)),2), dtype=np.int32)
    for k, ray in enumerate(rays):
        for j, group in enumerate(ray):
            table[k,j] = [dy*width+dx for dx,dy in (group[0],group[-1])]
        table[k,len(ray):] = table[k,len(ray)-1]
    return table


def views(m, origins):
    """Vectorized equivalent of frontier(m, xy), limited to one tile plus a halo.

    The temporary bytes represent the existing direct, seen and veto planes.
    No new terrain, global map, reverse sensor model or HT output is created.
    """
    offsets = _offsets()
    by_tile, result = defaultdict(list), {}
    for x,y in set(origins):
        by_tile[x//SIZE,y//SIZE].append((x,y))
    for (i,j), group in by_tile.items():
        w = 3*SIZE
        buf = np.zeros((w,w), dtype=np.uint8)
        for a in range(3):
            for b in range(3):
                tile = m.tiles.get((i+a-1,j+b-1))
                if tile is not None:
                    part = buf[b*SIZE:(b+1)*SIZE,a*SIZE:(a+1)*SIZE]
                    part[tile["seen"]] = 2
                    part[tile["direct"]] = 1
                    part[tile["veto"]] = 3
        ox, oy = (i-1)*SIZE, (j-1)*SIZE
        flat = buf.ravel()
        for pos in range(0,len(group),16):
            batch = group[pos:pos+16]
            origin = np.array([(y-oy)*w+x-ox for x,y in batch], dtype=np.int32)
            address = origin[:,None,None,None]+offsets
            flags = flat[address]
            first = ((flags[...,0] != 1) | (flags[...,1] != 1)).argmax(axis=2)
            index = (np.arange(len(batch))[:,None], np.arange(96)[None,:], first)
            at = flags[index]
            missing = (at == 0) & ~(at == 3).any(axis=2,keepdims=True)
            cells = address[index]
            for xy, flags_at_xy, ids in zip(batch,missing,cells):
                result[xy] = frozenset((ox+n%w,oy+n//w) for n in ids[flags_at_xy].tolist())
    return result


def union(view, origins):
    return frozenset().union(*(view[p] for p in origins))


def _approximate(start, goal):
    # Geometric comparator only. Its word is never eligible for dispatch.
    options = cluster(start,goal)
    if not options:
        return None
    ns,word = min((quote(start,w),w) for w in options)
    return dict(start=start, end=goal, word=word, ns=ns)


def digest(obj):
    return sha256(json.dumps(obj, sort_keys=True, allow_nan=False,
                             separators=(",", ":")).encode()).hexdigest()


def evidence_digest(m):
    """Hash admitted task evidence only, never bytes of uninitialized score cells."""
    h = sha256()
    for key,tile in sorted(m.tiles.items()):
        h.update(str(key).encode())
        for label in ("direct", "measured_seen", "seen", "hard", "veto", "scored"):
            h.update(np.packbits(tile[label]).tobytes())
        valid = tile["scores"][tile["scored"]]
        h.update(valid.dtype.str.encode())
        h.update(valid.tobytes())
    h.update(digest([m.version, m.ns, m.root, m.prior_center, len(m.prior),
                     sorted(m.visited), sorted(m.low.items()), sorted(m.pending),
                     sorted(m.risk_keys)]).encode())
    return h.hexdigest()


def evaluate(m, out, plans, gains, attempts, *, bridge=None, compare=False):
    """Rerank a single menu. All arms keep the original bounded query shortlist."""
    clock = perf_counter_ns()
    name, variant = MODES.get(out["policy"], ("pair","fixed"))
    use_path = compare or "path" in variant
    enter_ticks, enter_positions, enter_ns = ingress(bridge,m.root)
    rows = out["candidates"]
    options, positions, excluded = [], set(), 0
    first = []
    for i, plan in enumerate(plans):
        end,ticks,pts = samples(m.root,plan["word"])
        if end != plan["end"]:
            raise ValueError("broken verified first leg")
        first.append((ticks+enter_ticks, (pts | enter_positions) - {m.root[:2]}))
        options.append((i, None, None, False))
        positions.update(first[-1][1])
    for i,v,follow in attempts:
        if follow:
            options.append((i,v,follow,False))
        if compare or name == "approx":
            candidate = _approximate(plans[i]["end"], v)
            if candidate:
                options.append((i,v,candidate,True))
            else:
                excluded += 1
    values = []
    for i,v,follow,optimistic in options:
        row = rows[i]
        ticks,pts = first[i]
        station = gains[row["end"][:2]]
        nominal = row["ns"] + enter_ns
        if follow:
            end,more,leg = samples(row["end"],follow["word"])
            if end[:3] != v[:3] or (not optimistic and end != follow["end"]):
                raise ValueError("broken second leg")
            ticks += more
            pts |= leg
            station |= gains[v[:2]]
            nominal += follow["ns"]+out["sense_ns"]
        # Do not award another view for a pivot or returning to the root.
        pts = pts - {m.root[:2]}
        positions.update(pts)
        values.append((i,v,follow,optimistic,ticks,pts,len(station),nominal))
    if out["bootstrap"]:
        positions.add(m.root[:2])
    table = views(m,positions) if use_path else {}
    remove = table.get(m.root[:2],frozenset()) if out["bootstrap"] else frozenset()
    path_counts = [len(union(table,pts)-remove) for *_,pts,station,nominal in values] if use_path else []
    scores, order = {}, []
    names = ("pair","rate","approx") if compare else tuple(dict.fromkeys((name,"rate")))
    variants = SUFFIX if compare else (variant,)
    for family in names:
        for mode in variants:
            label = family+"_"+mode
            ranked = []
            for k,(i,v,follow,optimistic,ticks,pts,station,nominal) in enumerate(values):
                if v and (family == "rate" or (family == "approx") != optimistic):
                    continue
                row = rows[i]
                path = "path" in mode
                timed = "ticks" in mode
                ns = ticks*TICK if timed else nominal
                if ns > out["budget_ns"]:
                    continue
                count = path_counts[k] if path else station
                if not count:
                    continue
                one_ns = first[i][0]*TICK if timed else row["ns"]+enter_ns
                score = count*1.e9/ns
                key = (-score,one_ns,-row["margin"],row["end"],bool(v))
                ranked.append((key,dict(index=i,end=row["end"],next_goal=v,
                                        score=score,total_ns=ns,ns=one_ns,
                                        gain=path_counts[i] if path else row["gain"],
                                        predicted_union=count,control_ticks=ticks,
                                        nominal_ns=nominal,positions=len(pts),
                                        continuation=("approximate_word" if optimistic else
                                                      "verified" if v else "none")),follow))
            if ranked:
                _,choice,second = min(ranked,key=lambda pair: pair[0])
                scores[label] = choice
                if label == out["policy"]:
                    selected = (choice,second)
                    preferred = {}
                    for _,score,leg in sorted(ranked,key=lambda pair: pair[0]):
                        preferred.setdefault(score["index"],(score,leg))
                        order.append([score["index"],score["next_goal"],score["control_ticks"],
                                      score["predicted_union"],leg["word"] if leg else None])
            else:
                scores[label] = None
    out["route_audit"] = dict(
        scope="with_ingress" if bridge is not None else "lattice_only",
        proposal_scope="common_fixed" if out["policy"] in MODES else "frozen_pair_queries",
        ingress_nominal_ns=enter_ns, ingress_ticks=enter_ticks,
        budget_ns=out["budget_ns"], routes=len(values), ray_origins=len(table),
        attempted_pairs=len(attempts), approximate_missing=excluded,
        scoring_ms=round((perf_counter_ns()-clock)/1e6,3), ranking=scores)
    if variant == "path_ticks":
        # Freeze the same offered menu even for rate, which never queries a second leg.
        menu = dict(root=m.root, ports=out["ports"], proposed=out["proposals"],
                    proposal_count=out.get("proposal_count",0), bootstrap=out["bootstrap"],
                    ingress=bridge["points"] if bridge else None, budget_ns=out["budget_ns"],
                    first=[[p["end"],p["word"],p["margin"],first[i][0],path_counts[i]]
                           for i,p in enumerate(plans)])
        failures = [{k:f[k] for k in ("start","goal","status","causes") if k in f}
                    for f in out["failures"]]
        out["route_audit"].update(
            evidence_sha256=evidence_digest(m), menu_sha256=digest(menu), menu=menu,
            ordered=order, failures=failures,
            verified_in_budget=sum(bool(v) and not optimistic and ticks*TICK <= out["budget_ns"]
                                   for i,v,leg,optimistic,ticks,*_ in values))
    if compare:
        out["route_audit"]["routes_scored"] = [
            dict(first=plans[i]["end"], first_word=plans[i]["word"], next_goal=v,
                 next_word=follow["word"] if follow else None, approximate=optimistic,
                 nominal_ns=ns, ticks=ticks, station_gain=station,
                 path_gain=path_counts[k], positions=len(pts))
            for k,(i,v,follow,optimistic,ticks,pts,station,ns) in enumerate(values)]
    if out["policy"] not in MODES:
        return None
    if scores[out["policy"]] is None:
        return -1
    best = selected[0]["index"]
    for i,row in enumerate(rows):
        row["eligible"] = i in preferred
        if not row["eligible"]:
            row["score"] = None
            continue
        choice,second = preferred[i]
        for key in ("next_end","next_word","next_margin"):
            row.pop(key,None)
        row.update(choice)
        if second and name == "pair":
            row.update(next_end=second["end"],next_word=second["word"],next_margin=second["margin"])
        row["timing_scope"] = out["route_audit"]["scope"]
    return best
