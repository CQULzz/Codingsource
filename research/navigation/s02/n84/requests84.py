"""Three literal atomic layers, independent of scores and policies. No rolling prior."""
from collections import deque
from collections.abc import Mapping
from heapq import nsmallest
from .motion import need,geometry,advance,VALID,TICK,T,S,evidence
from .access import Page,centre,sha
from .graph import initial

def can_request(d,body,keys):
    """Before publication. Eligibility does not depend on an anticipated score."""
    return all(d.source(q) in VALID for q in body) and all(
        d.source(k[:2]) in VALID and d.source(centre(k)) in VALID for k in keys)

def gather(d,*,steps=3):
    need(type(steps) is int and steps==3 and d.i in (0,1),'three layers on decision pages only')
    # No rounded aliasing between endpoints. Distinct histories sharing exactly the
    # same position/yaw always have the same next physical readers in this library.
    todo=deque([(d.root,0)]);seen=set();keys={};attempted=0;local=[]
    while todo:
        s,depth=todo.popleft()
        if depth>=steps or s in seen:continue
        seen.add(s)
        for c,a in initial(s):
            body,read=geometry(d.origin,s,a);attempted+=1
            allowed=can_request(d,body,read)
            if depth==0:
                local.append(dict(cmd=c,action=a,preflight=allowed,body=sorted(body),
                                  missing=[(q,d.source(q)) for q in sorted(body) if d.source(q) not in VALID],
                                  readers=[dict(key=k,centre=centre(k),front_status=d.source(k[:2]),
                                      centre_status=d.source(centre(k)),scorable=k[:2] in d.scorable)
                                      for k in sorted(read)],issued=False,authorized=False))
            if allowed:
                for k in sorted(read):keys[k]=None
                todo.append((advance(s,a),depth+1))
    xy=tuple(dict.fromkeys(k[:2] for k in keys if k[:2] in d.scorable))
    x,y=d.root[:2]
    def dist(q):return ((q[0]*S-x)**2+(q[1]*S-y)**2,*q)
    extra=[]
    if d.i==0:
        for q in nsmallest(8,d.scorable,key=dist):
            extra.append(dict(xy=q,execution_overlap=q in xy,for_execution=False,distance2_m=dist(q)[0],
                centres=[(k,centre((*q,k,50)),d.source(centre((*q,k,50)))) for k in range(8)]))
    return dict(keys=tuple(keys),windows=xy,attempted=attempted,steps=steps,
              root_box=d.box,root_box_direct=d.direct_box,local=local,diagnostic=extra,
              reason='root_unsupported' if not d.box['supported'] else 'no_supported_step' if not keys
                    else 'requested' if xy else 'no_scorable_window',
              start=d.root,now_ns=d.end_ns,token=d.token,i=d.i,source_kind=d.kind,
              mode=d.ref['mode'],issued=False,authorized=False)

def requests(m,*,token,now_ns,steps=3):
    need(isinstance(m,Mapping) and m.get('phase')=='material' and m.get('i') in (0,1)
         and sha(token) and m['token']==token and m['end_ns']==now_ns,'current material only')
    from research.terrain.s02.t72 import native72
    owner=native72.owner(m)
    d=Page(m,owner,tuple(m['center']),'material')
    answer=gather(d,steps=steps)
    need(d.valid(token,now_ns),'expired material')
    return answer

def verify_set(requested,expected,scorable,evaluated):
    frozen=tuple(tuple(k) for k in requested)
    need(frozen==tuple(expected) and len(frozen)==len(set(frozen)),'missing/reordered execution key')
    for key in frozen:centre(key)
    need({k[:2] for k in frozen if k[:2] in scorable}==set(evaluated),
         'missing or extra scored window')
    return len(frozen)

def explain(d):
    rows=[]
    for c,a in initial(d.root):
        proof=evidence(d,*geometry(d.origin,d.root,a))
        rows.append(dict(cmd=c,action=a,end=advance(d.root,a),evidence=proof))
    return dict(ok=True,token=d.token,root=d.root,root_box=d.box,root_box_direct=d.direct_box,
                records=rows,issued=False,authorized=False)

