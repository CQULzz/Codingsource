"""N94/2 fixed finite long macros, geometry only. No data acquisition or score read."""
from math import atan2, hypot, pi, sqrt
from .port94 import require,clock,digest,T,SCHEMA
from .catalog94 import (_current, Book, _books, checked, targets, HORIZON, terrain as M,
                        metric, hits, next_state, time_ns, angle, tile, trace, freeze78, segments)
from ..n85.masks import SIDE
from ..n84.motion import direct

LIB='long94/2'
RADIUS=hypot(M.A,M.B)+M.S/sqrt(2)+.100001

def short_bound(k,centered=False):
    require(type(k) is int and k>=0,'nonnegative step bound')
    return M.S*(sqrt(5)*k+(0 if centered else sqrt(2)))

def _heads(root,xy):
    # Bracketing rays by integer-grid bearing. Exact equality collapses the bracket.
    a=atan2(xy[1]*M.S-root[1],xy[0]*M.S-root[0])
    return tuple(sorted({min(range(16),key=lambda h: (s*(M.TH[h]-a))%(2*pi))
                         for s in (1,-1)}))

def _backward(xy,heads):
    # Reverse indexing is geometric only; the actual gate is always the forward reader.
    for h in heads:
        v=(*xy,h)
        for n in range(1,SIDE+1):
            v=M.step(v,'R')
            if tile(v)!=tile(xy):
                yield h,v[:2],n
                break
        else:raise ValueError('ray did not leave tile')

def _forward(xy,heads):
    # Independent forward construction from all first landing cells in the tile.
    # At least one step component is nonzero; the landing determines one outside predecessor.
    a,b=tile(xy)
    for h in heads:
        dx,dy=M.V[h]
        for x in range(a*SIDE,(a+1)*SIDE):
            for y in range(b*SIDE,(b+1)*SIDE):
                u=(x-dx,y-dy)
                if tile(u)==(a,b):continue
                ex,ey=xy[0]-x,xy[1]-y
                if (ex*dy!=ey*dx):continue
                m=ex//dx if dx else ey//dy
                if m>=0 and (dx*m,dy*m)==(ex,ey):
                    yield h,u,m+1

def _shots(root,goal):
    # N84.direct has both pivot senses. This declared sublibrary uses the short sense
    # at each pivot, retaining BOTH signs of an exact half turn.
    for seq in direct(root,goal):
        if all(abs(w)<=pi for _,w in seq):yield seq

def _tails(h,target):
    if target is None or h==target:
        yield ''
        return
    words=('+'*((target-h)%16),'-'*((h-target)%16))
    prices=[]
    for w in words:
        u=h;cost=0
        for c in w:
            cost+=M.ns(u,c);u=(u+(1 if c=='+' else -1))%16
        require(u==target,'terminal rotation')
        prices.append(cost)
    for w,d in zip(words,prices):
        if d==min(prices):yield w

def _grammar(scope,ports):
    root=scope['root']
    for index,(x,y,terminal,want) in enumerate(scope['goals']):
        # Terminal freedoms are literal: no imposed final angle when free.
        dst=(x*M.S,y*M.S,None if terminal is None else M.TH[terminal],want)
        for shot in _shots(root,dst):
            yield (index,'direct',None,shot,'')
        for h,where,n in ports:
            for sign in (1,-1):
                if want is not None and want!=sign:continue
                direction=h if sign==1 else (h+8)%16
                for g in (-1,1,0):
                    if g==0 and root[3]!=0:continue
                    entry=(*where,direction,g)
                    for shot in _shots(root,metric(entry)):
                        for tail in _tails(direction,terminal):
                            yield (index,'portal',entry,shot,('F' if sign==1 else 'R')*n+tail)

def _expand(spec):
    _,_,entry,shot,word=spec
    if entry is None:return shot,{},None
    pieces,last=segments(entry,word)
    u=entry;seq=list(shot)
    for c in word:
        seq.append(M.signed(u[2],c));u=next_state(u,c)
    require(u==last and tile(entry)!=tile(last),'missing crossing')
    return tuple(seq),dict(entry=entry,lead=shot,words=pieces),last

def _route(scope,spec,uid,controls,chart,end,dt):
    idx,kind,entry,lead,word=spec
    x,y,h,g=scope['goals'][idx]
    t=trace(scope['material_token'],uid,scope['level'],scope['root'],controls,**chart)
    require(t['cost_ns']==dt and t['end_state']==end and
            hits(t['end'],(x*M.S,y*M.S,None if h is None else M.TH[h],g)), 'wrong terminal')
    packs=t['packets']
    require(packs and t['paid_ns']==len(packs)*T,'empty or incomplete')
    return dict(uid=uid,goal_index=idx,family=kind,entry=entry,lead=lead,word=word,
                controls=controls,chart=chart,segments=t['segments'],primitives=t['primitives'],
                end=t['end'],end_state=end,packets=packs,first=packs[0],
                stop_id=uid+'.stop' if len(packs)>1 else None,keys=t['t78'][3],
                uses=t['demand']['uses'],word_sha=digest([p['effective'] for p in packs]),
                reader_sha=digest(t['t78']),**clock(scope['now_ns'],scope['deadline_ns'],dt))

def generate(material,*,token,service_id,goals,level='strict',limit=64):
    d=material
    _current(d,token)
    goals=targets(goals);xy=goals[0][:2]
    require(type(service_id) is str and service_id.strip() and level in ('strict','paid')
            and 1<=len(goals)<=16 and len(set(goals))==len(goals)
            and all(t[:2]==xy for t in goals) and type(limit) is int and 0<=limit<=64,
            'one bounded service')
    require(xy in d.unvisited and d.source(xy)=='direct' and
            hypot(xy[0]*M.S-d.root[0],xy[1]*M.S-d.root[1])>RADIUS,'not measured unvisited')
    scope=dict(material_token=token,root=d.root,low=d.low,stream=d.ref['stream'],run=d.run_id,
               source=d.kind,parent=d.parent,previous_stream=d.ref['prior_stream'],
               prefix=d.ref['prefix_sha256'],version=d.ref['version'],i=d.i,
               source_sha=d.ref['source_digest'],hit_sha=d.hit_sha256,service_id=service_id,
               service_sha=digest([service_id,goals]),goals=goals,level=level,limit=limit,
               now_ns=d.end_ns,deadline_ns=HORIZON,library=LIB,history_sha=digest(sorted(d.risk)))
    heads=_heads(d.root,xy)
    ports=tuple(_backward(xy,heads));cold=tuple(_forward(xy,heads))
    planned=tuple(_grammar(scope,ports))
    reverse=tuple(_grammar(scope,cold))
    require(sorted(ports)==sorted(cold) and len(ports)==len(heads)
            and sorted(map(digest,planned))==sorted(map(digest,reverse)),'directed port closure')
    ids=set();rows=[];errors=[];excluded=[];overflow=[];manifest=[]
    for spec in planned:
        _current(d,token)
        uid=digest([LIB,token,scope['service_sha'],level,d.root,spec])
        require(uid not in ids,'duplicate literal source')
        ids.add(uid);manifest.append((uid,spec))
        controls,chart,end=_expand(spec)
        try:dt=sum(map(time_ns,controls))
        except ValueError as e:
            errors.append((uid,'not_representable',str(e)));continue
        if len(controls)>128 or dt>128*T or any(abs(x)>16 for x,w in controls):
            excluded.append((uid,'outside_N92_domain',len(controls),dt));continue
        if len(rows)>=limit:
            overflow.append(uid);continue
        try:rows.append(_route(scope,spec,uid,controls,chart,end,dt))
        except ValueError as e:errors.append((uid,'literal',str(e)))
    require(len(planned)==len(rows)+len(errors)+len(excluded)+len(overflow),'catalogue mass')
    ledger=dict(heads=heads,ports=ports,forward_ports=cold,manifest=tuple(manifest),
                count=len(planned),eligible=len(rows),errors=errors,excluded=excluded,
                overflow=overflow,stop='route_cap' if overflow else 'unresolved' if errors else None)
    complete=not errors and not overflow
    frozen=None
    if complete:
        _current(d,token)
        frozen=freeze78(token,d.root,[(r['uid'],level,r['controls'],r['chart']) for r in rows],
                        cut_ids={r['uid']:r['stop_id'] for r in rows if r['stop_id']})
        lookup={r[0]:r for r in frozen['routes']}
        require(all(digest(lookup[r['uid']])==r['reader_sha'] for r in rows),'freeze loss')
    enum=digest([scope,ledger,[(r['uid'],r['word_sha'],r['reader_sha']) for r in rows],
                 frozen['fingerprint'] if frozen else None])
    out=dict(schema=SCHEMA,scope=scope,complete=complete,ledger=ledger,routes=tuple(rows),
             frozen=frozen,enumeration_sha=enum,issued=False,authorized=False)
    stamp=digest(out)
    _current(d,token)
    book=Book();_books[book]=(stamp,out)
    return book
