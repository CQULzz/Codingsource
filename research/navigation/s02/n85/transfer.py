"""Local directed replacement. A column is a physical next write or an allowed stop."""
from collections import defaultdict
from .masks import T,need,tile
from ..n70.board import next_state

def accepts(u,t):
    return u[:2]==t[:2] and all(b is None or a==b for a,b in zip(u[2:],t[2:]))

def tight(rows):
    """rows[arrival][event]=(total_price, executable_tail). Missing means infinity."""
    by=defaultdict(dict)
    for a,cols in rows.items():
        for k,(d,w) in cols.items():
            need(type(d) is int and d>=0 and isinstance(w,str),'invalid certificate')
            by[k][a]=d
    return {k:frozenset(a for a,d in col.items() if d==min(col.values())) for k,col in by.items()}

def cover(winners):
    """Finitely supported column minima. Inclusion-minimal; no minimum-cardinality claim."""
    if not winners:return ()
    need(all(winners.values()),'uncovered obligation')
    todo=set(winners);chosen=[]
    while todo:
        labels=set().union(*(winners[k] for k in todo))
        a=min(labels,key=lambda r:(-sum(r in winners[k] for k in todo),r))
        chosen.append(a)
        todo={k for k in todo if a not in winners[k]}
    for a in tuple(reversed(chosen)):
        if all((set(chosen)-{a})&s for s in winners.values()):chosen.remove(a)
    return tuple(sorted(chosen))

def spin(grid,u,level):
    """Cheapest feasible in-place transfers, including the longer sense if necessary."""
    via={u[2]:(0,'')}
    for c in '+-':
        v=u;price=0
        for n in range(1,16):
            if not grid.ok(v,c,level):break
            price+=T.ns(v[2],c);v=next_state(v,c)
            cand=(price,c*n)
            if v[2] not in via or cand<via[v[2]]:via[v[2]]=cand
    return via

def profile(grid,arrivals,goals,level):
    """Only compare arrivals at a single XY from one given departure state."""
    need(len({u[:2] for u in arrivals})==1,'cross-location substitution')
    out={}
    for u,(prefix,_) in arrivals.items():
        cells=out[u]={}
        for h,(t,w) in spin(grid,u,level).items():
            v=(*u[:2],h,u[3])
            for c in 'FR':
                if grid.ok(v,c,level):
                    # Same XY, heading and sign write the identical complete state.
                    cells['write',h,c]=(prefix+t+T.ns(h,c),w+c)
            for j,g in enumerate(goals):
                if accepts(v,g):
                    k=('stop',j);val=(prefix+t,w)
                    if k not in cells or val<cells[k]:cells[k]=val
    return out

def head_sources(arrivals,angles):
    """Ordinary cheapest rotation dominance, before another real gear write only."""
    best={}
    for u,(d,w) in arrivals.items():
        h=u[2];best[h]=min(best.get(h,(10**30,'',())),(d,w,u))
    keep=[]
    for h,(price,_,u) in sorted(best.items()):
        if not any(j!=h and h in angles[j] and base+angles[j][h][0]<=price
                   for j,(base,_,_) in best.items()):
            keep.append(u)
    return tuple(keep)

def ordinary(grid,arrivals,goals,level):
    xy=next(iter(arrivals))[:2]
    if any(g[:2]==xy for g in goals):return tuple(sorted(arrivals))
    headings={u[2]:u for u in arrivals}
    return head_sources(arrivals,{h:spin(grid,u,level) for h,u in headings.items()})

def select(grid,arrivals,goals,level,detail=False):
    rows=profile(grid,arrivals,goals,level)
    win=tight(rows);keep=cover(win)
    if not detail:return keep
    fastest=min(arrivals,key=lambda u:(arrivals[u],u))
    report=[];bad_first=[];bad_first_finite=[]
    for k,group in sorted(win.items()):
        a=min(group.intersection(keep));d,tail=rows[a][k]
        if k not in rows[fastest]:bad_first.append(k)
        elif fastest not in group:bad_first_finite.append(k)
        report.append(dict(event=k,cost_ns=d,tight=sorted(group),forced=len(group)==1,
                           kept=a,tail=tail,word=arrivals[a][1]+tail,
                           fastest_price_ns=rows[fastest].get(k,(None,))[0]))
    common=sorted(set(arrivals).intersection(*win.values())) if win else []
    simple=ordinary(grid,arrivals,goals,level)
    need(all(set(simple)&v for v in win.values()),'lost a local minimum under simple rotation')
    nonterminal=not any(g[:2]==next(iter(arrivals))[:2] for g in goals)
    minimum_heads=nonterminal and all(any(grid.ok(u,c,level) for c in 'FR') for u in arrivals)
    substitutes=[]
    if nonterminal:
        via={u:spin(grid,u,level) for u in simple}
        for v in sorted(set(arrivals)-set(simple)):
            price,w,u=min((arrivals[u][0]+via[u][v[2]][0],via[u][v[2]][1],u)
                          for u in simple if v[2] in via[u])
            need(price<=arrivals[v][0],'no cheaper legal rotation witness')
            substitutes.append(dict(dropped=v,from_state=u,alignment=w,
                  resulting_state=(*v[:3],u[3]),cost_ns=price,old_cost_ns=arrivals[v][0],
                  until_next_write_only=True))
    return dict(keep=keep,all_rows=sorted(arrivals),fastest=fastest,common=common,
                fastest_missing=bad_first,fastest_slower=bad_first_finite,
                ordinary_replacements=substitutes,
                ordinary=simple,minimum_local_head_count=len(simple) if minimum_heads else None,
                events=report,empty=not win,issued=False,authorized=False)

def bias(origin,groups,goals):
    """Ordinary endpoint and mid-offset baseline. Retain all heads and gears at those sites.
    Each landing depth and tile neighbour is separate. Corner crossings are all kept.
    """
    bands=defaultdict(list);a,b=tile(origin);keep=set()
    for x,y in groups:
        i,j=tile((x,y))
        if i!=a and j!=b:keep.add((x,y))
        elif i!=a:bands['x',x,j].append((y,(x,y)))
        else:bands['y',y,i].append((x,(x,y)))
        if any((x,y)==t[:2] for t in goals):keep.add((x,y))
    for values in bands.values():
        values.sort();i=0
        for j in range(1,len(values)+1):
            if j==len(values) or values[j][0]>values[j-1][0]+1:
                for k in (i,j-1,(i+j-1)//2,(i+j)//2):keep.add(values[k][1])
                i=j
    return keep

def choose(grid,origin,groups,goals,level,method):
    sites=bias(origin,groups,goals) if method=='offset' else groups
    for xy in sorted(sites):
        sub=groups[xy]
        if method=='first':
            chosen=(min(sub,key=lambda u:(sub[u],u)),)
        elif method=='one' and len(sub)>1:
            win=tight(profile(grid,sub,goals,level))
            chosen=(min(sub,key=lambda u:(-sum(u in s for s in win.values()),sub[u],u)),)
        elif method=='spin' and len(sub)>1:
            chosen=ordinary(grid,sub,goals,level)
        elif method=='cover' and len(sub)>1:
            chosen=select(grid,sub,goals,level)
        else:chosen=sorted(sub)
        for u in chosen:yield u,sub[u]

