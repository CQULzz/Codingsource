"""Pre-score finite-language generator. No navigation session, I/O or authorizations."""
from collections import Counter
from heapq import heappop, heappush
from math import atan2, ceil, floor, pi, isqrt
from weakref import WeakKeyDictionary
from .port94 import SCHEMA, clock, digest, require, T
from ..n84.access import Page, HORIZON, sha
from ..n84.motion import T as terrain, direct, angle, time_ns, next_state, hits
from ..n84.graph import seeds
from ..n85.masks import tile
from ..n85.proof import metric
from ..n85.network import targets
from ..n85.transfer import accepts
from ..n92.contract92 import trace, freeze78

# Do not promote imported JSON or a caller's complete flag to a generated book.
class Book:
    __slots__=('__weakref__',)
_books=WeakKeyDictionary()

def checked(book):
    require(type(book) is Book and book in _books,'original generated book required')
    ref,record=_books[book]
    require(digest(record)==ref,'modified enumeration')
    return record

def bounds(depth,visits,limit):
    require(all(type(x) is int for x in (depth,visits,limit))
            and 0<=depth<=8 and 0<=visits<=20000 and 0<=limit<=64,'finite bounds')

def _current(d,token):
    require(type(d) is Page and sha(token) and d.token==token==d.ref['material_token']
            and d.phase=='material' and d.i in (0,1) and d.end_ns==(d.i+1)*T
            and d.valid(token,d.end_ns) and not d.evaluated,'current pre-score N84 material only')

def _leads(root):
    # N85 entry geometry, before feasibility tests and WITHOUT cheapest-by-state reduction.
    x,y=root[:2]
    for i in sorted({floor(x/terrain.S),ceil(x/terrain.S)}):
        for j in sorted({floor(y/terrain.S),ceil(y/terrain.S)}):
            a,b=i*terrain.S,j*terrain.S
            if (a,b)==(x,y):
                for h,seq in seeds(root):
                    yield (i,j,h,root[3]),seq
                continue
            for sign in (-1,1):
                yaw=angle(atan2(b-y,a-x)+(pi if sign<0 else 0.))
                for h,_ in seeds((a,b,yaw,sign)):
                    u=(i,j,h,sign)
                    for seq in direct(root,metric(u)):
                        yield u,seq

def _inside(u,low):
    return all(0<=u[j]-low[j]<241 for j in (0,1))

def _may(u,goals,k):
    # Minimum numbers of shifts and adjacent rotations are additive.
    for x,y,h,_ in goals:
        dx,dy=abs(u[0]-x),abs(u[1]-y)
        moves=max((max(dx,dy)+1)//2,(dx+dy+2)//3)
        turns=min((h-u[2])%16,(u[2]-h)%16) if h is not None else 0
        if moves+turns<=k:return True
    return False

def _at(u,goals):
    return any(accepts(u,g) for g in goals)

def _lower(u,goals):
    return isqrt(min((x-u[0])**2+(y-u[1])**2 for x,y,_,_ in goals)*39_999_999**2)

def _cold(entries,low,goals,K,budget):
    # Independent unpruned layer propagation. Multiplicity, not a shortest label.
    layer=Counter(u for u,_ in entries if _inside(u,low))
    n=0;found=[]
    for k in range(K+1):
        q=Counter();nt=0
        for u,m in layer.items():
            if n>=budget:return None,n
            n+=1
            if _at(u,goals):
                nt+=m
            elif k<K:
                for c in terrain.CMDS:
                    v=next_state(u,c)
                    if _inside(v,low):q[v]+=m
        found.append(nt);layer=q
    return tuple(found),n

def segments(entry,word):
    # Directed macro cuts at a pivot, gear reversal or actual first crossing.
    out=[];u=entry;block=''
    for c in word:
        if block and block[-1]!=c:
            out.append(block);block=''
        block+=c;v=next_state(u,c)
        if tile(v)!=tile(u):
            out.append(block);block=''
        u=v
    if block:out.append(block)
    return tuple(out),u

def _walk(entries,low,goals,K,budget,limit):
    # Do not close on (XY,h,g): equal-cost distinct arrivals are distinct sources.
    # Weighted cylinders account for EVERY length-K extension of a terminated prefix.
    heap=[];bins=Counter();found=[];fail=[];pops=0
    for j,(u,lead) in enumerate(entries):
        try: cost=sum(map(time_ns,lead))
        except ValueError as e:
            fail.append((j,'lead',str(e)));bins['invalid']+=4**K;continue
        heappush(heap,(cost+_lower(u,goals),cost,j,'',u))
    stop=None
    while heap:
        if pops>=budget:
            stop='visit_cap';break
        _,dt,j,w,u=heappop(heap);pops+=1
        k=K-len(w)
        if not _inside(u,low):bins['outside']+=4**k;continue
        if _at(u,goals):
            if len(found)>=limit:
                bins['not_retained']+=4**k;stop='route_cap';break
            found.append((j,w,u,dt));bins['hit']+=4**k;continue
        if not k or not _may(u,goals,k):
            bins['unreachable_by_length']+=4**k;continue
        for c in terrain.CMDS:
            v=next_state(u,c);price=dt+terrain.ns(u[2],c)
            heappush(heap,(price+_lower(v,goals),price,j,w+c,v))
    bins['open']=sum(4**(K-len(w)) for _,_,_,w,_ in heap)
    require(sum(bins.values())==len(entries)*4**K,'prefix mass')
    return found,dict(pops=pops,mass=dict(bins),stop=stop,errors=fail,
                      frontier=len(heap),next_lower_ns=heap[0][0] if heap and not bins['not_retained'] else None)

def _literal(scope,entry,lead,hit):
    j,w,end,price=hit
    words,terminal=segments(entry,w)
    require(end==terminal and _at(end,scope['goals']),'end mismatch')
    chart=dict(entry=entry,lead=lead,words=words)
    u=entry;controls=list(lead)
    for c in w:
        controls.append(terrain.signed(u[2],c));u=next_state(u,c)
    controls=tuple(controls)
    rid=digest([scope['material_token'],scope['service_sha'],scope['level'],j,entry,lead,w])
    t=trace(scope['material_token'],rid,scope['level'],scope['root'],controls,**chart)
    require(t['cost_ns']==price and t['end_state']==end and hits(t['end'],metric(end)),'trace loss')
    clocks=clock(scope['now_ns'],scope['deadline_ns'],price)
    require(t['paid_ns']==clocks['whole_ns'],'paid disagreement')
    packets=t['packets']
    return dict(uid=rid,entry_index=j,word=w,controls=controls,chart=chart,segments=t['segments'],
                primitives=t['primitives'],end_state=end,end=t['end'],packets=packets,
                first=packets[0] if packets else None,stop_id=rid+'.stop' if len(packets)>1 else None,
                word_sha=digest([p['effective'] for p in packets]),uses=t['demand']['uses'],
                reader_sha=digest(t['t78']),keys=t['t78'][3],**clocks)

def generate(material,*,token,service_id,goals,level='strict',depth=4,visits=4096,limit=24):
    """One predeclared terminal set. Requires the real current material Page, not a map copy."""
    d=material
    _current(d,token)
    bounds(depth,visits,limit)
    goals=targets(goals)
    require(type(service_id) is str and service_id.strip() and level in ('strict','paid')
            and len(set(goals))==len(goals),'service')
    require(all(t[:2] in d.unvisited and d.source(t[:2])=='direct' for t in goals),
            'not a current effective unvisited service')
    scope=dict(material_token=token,root=d.root,low=d.low,stream=d.ref['stream'],run=d.run_id,
               source=d.kind,parent=d.parent,previous_stream=d.ref['prior_stream'],
               prefix=d.ref['prefix_sha256'],version=d.ref['version'],i=d.i,
               source_sha=d.ref['source_digest'],hit_sha=d.hit_sha256,service_id=service_id,
               service_sha=digest([service_id,goals]),goals=goals,level=level,depth=depth,
               visits=visits,limit=limit,now_ns=d.end_ns,deadline_ns=HORIZON,
               library='N85.entry.premin/FR+-/first-hit/v1')
    entries=tuple(_leads(d.root))
    require(terrain.CMDS=='FR+-' and entries and all(_inside(u,d.low) for u,_ in entries),
            'no in-crop entry definition')
    found,ledger=_walk(entries,d.low,goals,depth,visits,limit)
    counts=tuple(sum(len(w)==k for j,w,u,price in found) for k in range(depth+1))
    cold,n=(None,0) if ledger['stop'] else _cold(entries,d.low,goals,depth,visits)
    ledger.update(entries=entries,entry_count=len(entries),hits=found,by_depth=counts,
                  cold_by_depth=cold,cold_states=n,raw_denominator=len(entries)*4**depth)
    if cold is not None and cold!=counts:
        ledger['errors'].append(('cold_count_mismatch',cold,counts))
    if cold is None and not ledger['stop']:ledger['stop']='cold_cap'
    routes=[]
    for hit in found:
        _current(d,token)
        j,w,u,price=hit
        try: row=_literal(scope,*entries[j],hit)
        except ValueError as exc:
            ledger['errors'].append((j,w,str(exc)));continue
        if row['first'] is None:ledger['errors'].append((j,w,'empty_no_first'))
        routes.append(row)
    complete=(not ledger['errors'] and not ledger['stop'] and cold==counts
              and len(routes)==len(found) and len({r['uid'] for r in routes})==len(found))
    frozen=None
    if complete:
        proposals=[(r['uid'],level,r['controls'],r['chart']) for r in routes]
        cuts={r['uid']:r['stop_id'] for r in routes if r['stop_id']}
        frozen=freeze78(token,d.root,proposals,cut_ids=cuts)
        idx={q[0]:q for q in frozen['routes']}
        require(all(digest(idx[r['uid']])==r['reader_sha'] for r in routes),'freeze mismatch')
    _current(d,token)
    evidence=digest([scope,ledger,[(r['uid'],r['word_sha'],r['reader_sha']) for r in routes],
                     frozen['fingerprint'] if frozen else None])
    out=dict(schema=SCHEMA,scope=scope,complete=complete,ledger=ledger,routes=tuple(routes),
             frozen=frozen,enumeration_sha=evidence,issued=False,authorized=False)
    stamp=digest(out)
    _current(d,token)
    book=Book()
    _books[book]=(stamp,out)
    return book
