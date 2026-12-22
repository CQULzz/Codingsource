"""Classical frontier-region and single-view controls over the shared Scout map."""
from collections import defaultdict
from math import ceil

import numpy as np

from scout_navigation import lattice as T
from scout_navigation.storage import SIZE
from .path_value import TICK, evaluate


CARDINAL = ((1,0),(-1,0),(0,1),(0,-1))
ADJACENT = tuple((i,j) for i in (-1,0,1) for j in (-1,0,1) if i or j)
MIN_EDGE_CELLS = ceil(2*T.B/T.S)


def boundary(m):
    """Direct terrain touching at least one unobserved, non-vetoed 4-neighbour."""
    result = set()
    for (tx,ty),tile in m.tiles.items():
        if not tile["direct"].any():
            continue
        # One-cell halo across world tiles. A missing tile is unknown.
        known = np.zeros((SIZE+2,SIZE+2),dtype=bool)
        known[1:-1,1:-1] = tile["seen"] | tile["veto"]
        for dx,dy in CARDINAL:
            other = m.tiles.get((tx+dx,ty+dy))
            if other is None:
                continue
            # Right/top neighbours contribute their first row or column.
            src = (slice(None),0 if dx>0 else -1) if dx else (0 if dy>0 else -1,slice(None))
            dst = (slice(1,-1),-1 if dx>0 else 0) if dx else (-1 if dy>0 else 0,slice(1,-1))
            known[dst] = other["seen"][src] | other["veto"][src]
        interior = (known[1:-1,:-2] & known[1:-1,2:] & known[:-2,1:-1] & known[2:,1:-1])
        y,x = np.nonzero(tile["direct"] & ~interior)
        result.update(zip((x+tx*SIZE).tolist(),(y+ty*SIZE).tolist()))
    return result


def regions(m):
    """8-connected frontier components on the open side, independent of site gains."""
    pending = boundary(m)
    for seed in sorted(pending):
        if seed not in pending:
            continue
        pending.remove(seed)
        component = [seed]
        for x,y in component:
            for dx,dy in ADJACENT:
                p = x+dx,y+dy
                if p in pending:
                    pending.remove(p)
                    component.append(p)
        yield frozenset(component)


def _dist2(a,b):
    return (a[0]-b[0])**2+(a[1]-b[1])**2


def nominate(m, sites, gains, limit, out):
    """Associate an actual 360-degree ray hit with a measured edge of each region.

    Project distinct nearby regions onto visible stops before filling remaining
    slots with alternative stops. Never submit an unknown cell or a centroid.
    """
    components = list(regions(m))
    labels = {cell:i for i,region in enumerate(components) for cell in region}
    associations = defaultdict(list)
    for deferred,visited,_,_,xy,heads in sites:
        hits = defaultdict(dict)
        for q in gains[xy]:
            for dx,dy in CARDINAL:
                p = q[0]+dx,q[1]+dy
                i = labels.get(p)
                if i is not None:
                    hits[i][q] = min(p,hits[i].get(q,p))
        for i,edges in hits.items():
            q = min(edges,key=lambda u:(_dist2(xy,edges[u]),u))
            associations[i].append((deferred,visited,_dist2(xy,edges[q]),-len(edges),
                                    _dist2(m.root,xy),xy,heads,edges[q],q))
    minimum = MIN_EDGE_CELLS
    stats = dict(edge_cells=len(labels),regions=len(components),min_edge_cells=minimum,
                 large_regions=sum(len(r)>=minimum for r in components),
                 visible_regions=len(associations),site_count=len(sites),nominated=[])
    out["frontiers"] = stats
    offers = []
    for i,options in associations.items():
        group = components[i]
        nearest = min(_dist2(p,m.root) for p in group)
        for rank,(defer,visited,gap,neg_visible,distance,xy,heads,cell,hit) in enumerate(sorted(options)):
            # Service new regions first. Smaller fragments remain eligible if
            # larger regions do not provide enough distinct observable stops.
            key = (defer,visited,len(group)<minimum,rank,nearest,-len(group),gap,distance,xy,i)
            info = dict(xy=xy,region=i,edge_count=len(group),visible_unknown=-neg_visible,
                        edge=cell,ray_hit=hit,alternate=rank,small=len(group)<minimum)
            offers.append((key,xy,heads,info))
    chosen,selected = set(),[]
    for _,xy,heads,info in sorted(offers):
        if xy in chosen:
            continue
        chosen.add(xy)
        selected.append((xy,heads,info))
        if len(chosen) == limit:
            break
    # Match Scout's reserved nearest-view slot even if distant region
    # representatives occupy the rest of the shortlist.
    stats["reserved_near"] = None
    if limit > 1 and offers:
        _,xy,heads,info = min(offers,key=lambda r:(r[0][0],_dist2(m.root,r[1]),r[1],r[0]))
        stats["reserved_near"] = xy
        if xy not in chosen:
            selected[-1] = xy,heads,info
    stats["nominated"] = [info for xy,heads,info in selected]
    return [(*xy,h,None) for xy,heads,info in selected for h in heads]


def rank(m,out,plans,gains,bridge):
    """Use the unchanged tick model, horizon and bootstrap of rate_path_ticks."""
    policy = out["policy"]
    # A common pass gives arrival ticks and a path-rate counterfactual. It only
    # sees verified first legs. No geometric or speculative successor is created.
    shadow = dict(out,policy="rate_path_ticks")
    if evaluate(m,shadow,plans,gains,[],bridge=bridge) == -1:
        return -1
    audit = shadow["route_audit"]
    frontier = {x["xy"]:x for x in out.get("frontiers",{}).get("nominated",())}
    ranked = []
    for i,row in enumerate(out["candidates"]):
        if not row["eligible"]:
            continue
        xy = row["end"][:2]
        ticks = row["ns"]//TICK
        row.update(endpoint_gain=len(gains[xy]),path_gain=row["gain"])
        if out["bootstrap"]:
            criterion = "shared_bootstrap_path_rate"
            priority = (False,-row["score"])
        elif policy == "gain_ticks":
            criterion = "largest_station_view"
            row.update(score=row["endpoint_gain"],gain=row["endpoint_gain"],
                       predicted_union=row["endpoint_gain"])
            priority = (False,-row["score"])
        else:
            prefer_new = policy == "frontier_nearest_ticks"
            criterion = "nearest_unvisited_frontier_stop" if prefer_new else "nearest_stop"
            if prefer_new:
                row["frontier"] = frontier[xy]
            row["score"] = -ticks
            priority = (prefer_new and not row["unvisited"],
                        prefer_new and row["frontier"]["small"],ticks)
        key = (*priority,ticks,-row["margin"],row["end"])
        ranked.append((key,i))
    ordered = [i for _,i in sorted(ranked)]
    winner = ordered[0]
    path_rate = audit["ranking"]["rate_path_ticks"]
    # The common menu and path-rate shadow are diagnostics, never a second dispatch.
    out["traditional_audit"] = dict(
        criterion=criterion,ordered_indices=ordered,scope=audit["scope"],
        menu_sha256=audit["menu_sha256"],evidence_sha256=audit["evidence_sha256"],
        menu=audit["menu"],frontiers=out.get("frontiers"),failures=audit["failures"],
        ingress_ticks=audit["ingress_ticks"],same_menu_path_rate=path_rate,
        endpoint_gains=[len(gains[p["end"][:2]]) for p in plans],
        unvisited=[r["unvisited"] for r in out["candidates"]])
    return winner
