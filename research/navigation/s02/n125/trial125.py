"""N125, single synthetic geometry and three declared material histories. No authority."""
from collections import Counter,defaultdict
from math import hypot,cos,sin,remainder,tau
import json
import service125 as S
from service125 import (need,G,V,P,B,A,M,T,DT,LEVEL,key,parts,proof,RADIUS,ARMS)

ROOT=(.20,.40,0.,1)
DEADLINE=10*DT
LOW=(-120,-120)
DIRECT=frozenset((x,y) for x in range(5,29) for y in range(8,13))
HARD=frozenset({(5,32)})
VARIANTS=('steady','low','missing')
CELL=(round(ROOT[0]/T.S)+6,round(ROOT[1]/T.S))
Q=(CELL[0]+T.OFF[0][0],CELL[1]+T.OFF[0][1])
READ=(*Q,0,50)


def emit(tag,**info):
    print('N125 '+json.dumps([tag,info],ensure_ascii=True,allow_nan=False,
                             separators=(',',':')),flush=True)


def build(root,prev,change):
    seen={q for q in DIRECT if hypot(q[0]*T.S-root[0],q[1]*T.S-root[1])<=RADIUS}
    if prev is not None:seen.update(prev.visited)
    scores={q:(.85,)*8 for q in DIRECT}
    if change=='low':scores[Q]=(.49,)+(.85,)*7
    if change=='missing':del scores[Q]
    d=S.material('N125-D',root,0 if prev is None else prev.end_ns+DT,LOW,
        DIRECT,DIRECT-seen,seen,HARD,(),DIRECT,scores,previous=prev)
    need(d.center==ROOT[:2] and d.source((5,32))=='veto'
         and d.source((5,16))=='prior_only' and d.source((-80,10))=='unknown'
         and all(d.source(q)=='direct' for q in d.unvisited)
         and all(q in d.zone for q in d.direct),'layer separation')
    return d


def reader_checks(page,change):
    d=page.d
    tag={'steady':'input_pass','low':'input_low','missing':'unresolved'}[change]
    flags=[]
    for threshold in (50,65):
        k=(*Q,0,threshold)
        need(d.read(k)[0]==tag,'evidence attribution')
    for i,j,h,c in ((CELL[0]-1,CELL[1],0,'F'),(*CELL,0,'R'),(*CELL,0,'+'),
                    (*CELL,0,'-'),(*CELL,0,'F'),(CELL[0]+1,CELL[1],0,'R')):
        for g in (1,-1):
            u=(i,j,h,g)
            ks=G.key_readers(u,c)
            gate=65 if c in '+-' else 50
            need((*Q,0,gate) in ks,'not an actual shared reader')
            ok=page.grid.ok(u,c,LEVEL)
            need(ok==(change=='steady'),'forward/reverse leak')
            flags.append((u,c,G.next_state(u,c),page.grid.category(u,c),ok))
    return flags


def check_row(d,r):
    out=dict(id=r['id'],goal=r['goal'],price=r['price'],m=r['m'],state=r['status'],
        reason=r['reason'],eligible=r['eligible'],chart=r['chart'],controls=r['controls'],
        template_failure=r.get('template_failure'))
    if 't' not in r:return out
    t=r['t'];e=r['audit'];z=e['first']
    need(t['root']==d.root and t['token']==d.token and t['level']=='paid' and
         t['route_id']==r['id'] and not t['issued'] and not t['authorized'],'binding')
    out.update(cells=dict(Counter(tag for _,tag in e['cells'])),keys=e['keys'],
        readers=dict(Counter(tag for _,tag in e['keys'])),first=z,failed=len(e['failures']),
        cases=len(t['checks']),check_sha=key(t['checks']),end=t['end'],gear=t['end'][3],
        prior=len(e['prior']),effective=key(tuple(parts(p['effective']) for p in t['packets'])))
    if r['status']!='verified':
        need(not r['eligible'],'rejected paid');return out
    need(e['passed'] and not e['failures'] and z['stop_verified'] and
         t['cost_ns']==sum(P.time_ns(a) for a in r['controls'])==r['price'] and
         len(t['packets'])==r['m'] and t['paid_ns']==r['m']*DT and
         r['eligible']==(d.end_ns+r['m']*DT<=DEADLINE),'price/stop')
    pos=d.root
    times=[]
    for n,p in enumerate(t['packets']):
        need(pos==p['nav_start'] and p['end_ns']==(n+1)*DT,'packet seam')
        sd=sa=0.;until0=0
        for (until,s,a),(stamp,dx,dh) in zip(p['parts'],p['effective']):
            ns,na=sd+s,sa+a
            need(until0<until==stamp<=DT and (ns-sd,na-sa)==(dx,dh),'paid wire')
            x,y,h,g=pos
            pos=(x+dx*cos(h),y+dx*sin(h),remainder(h+dh,tau),1 if dx>0 else -1 if dx<0 else g)
            sd,sa,until0=ns,na,until
            times.append(n*DT+until)
        need(until0==DT and pos==p['nav_cut'] and P.hits(pos,p['cut']),'paid pose')
    need(times==[a[3] for a in t['checks'] if a[0]=='wire_stop']
         and len([a for a in t['checks'] if a[0]=='atom_stop'])==len(t['controls'])
         and P.hits(pos,V.physical(r['goal'])) and pos[3]==t['end'][3],'terminal')
    return out


def signed_cut(page,proposal):
    """A direction-independent lower bound, then no-pivot reachability on each actual axis."""
    if proposal.frame is None or proposal.arm=='residual':return None
    f=proposal.frame
    rows,_,diag=f.menu(True)
    floor_turn=min(T.ns(h,c) for h in range(16) for c in '+-')
    cert=[]
    for src,u,lead in rows:
        fee=sum(P.time_ns(c) for c in lead)
        bound=fee+S.limit_bound(u,f.target)
        entry=dict(src=src,u=u,fee=fee,lb=bound)
        if bound>f.budget*DT:entry['reason']='distance'
        elif bound+floor_turn<=f.budget*DT:entry['reason']='turn_unresolved'
        else:
            a,b=T.V[u[2]];dx=f.target[0]-u[0];dy=f.target[1]-u[1]
            k,r=divmod(dx,a) if a else divmod(dy,b)
            if r or (k*a,k*b)!=(dx,dy):
                entry['reason']='different_line'
            else:
                word=('F' if k>0 else 'R')*abs(k)
                bad=G.inspect(f.grid,u,word,LEVEL)
                entry['word']=word;entry['failure']=bad
                entry['reason']='reader_cut' if bad else 'possible'
        cert.append(entry)
    closed=bool(cert) and all(v['reason'] not in ('turn_unresolved','possible') for v in cert)
    return dict(lower_turn_ns=floor_turn,entry_bound=cert,closed=closed,
                skipped=diag['notes'],extras=diag['extra'],corner_fail=diag['original']['failures'])


def run(pulse):
    need(READ[:2] in DIRECT,'unmeasured veto')
    emit('scope',root=ROOT,deadline=DEADLINE,low=LOW,xy=Q,reader=READ,arms=ARMS,
        versions=VARIANTS,cap=3000,synthetic=True,simulation=False,radius=RADIUS)
    waiting=[(v,m,ROOT,None,None) for v in VARIANTS for m in ARMS]
    finished={};first_target=None
    for i in range(DEADLINE//DT+1):
        if not waiting:break
        groups=defaultdict(list)
        for version,arm,pose,old,memo in waiting:
            change=version if i>=2 else 'steady'
            groups[old.token if old else None,pose,change].append((version,arm,old,memo))
        waiting=[]
        for (parent,pose,change),members in groups.items():
            pulse()
            d=build(pose,members[0][2],change)
            need(d.parent==parent and d.i==i,'history')
            page=S.Round(d,pulse=pulse)
            flags=reader_checks(page,change)
            emit('frame',i=i,token=d.token,parent=parent,root=d.root,change=change,
                 clock=d.end_ns,claim=[(v,m) for v,m,_,_ in members],
                 n_direct=len(d.direct),n_visited=len(d.visited),n_unvisited=len(d.unvisited),
                 hard=len(d.latched),prior=len(d.zone-d.direct-d.latched),
                 unknown=M.N**2-len(d.zone|d.direct|d.latched),
                 menu=page.probes,heads=tuple(page.heads.items()),stop=page.stop['ok'],
                 k50=d.read(READ),k65=d.read((*Q,0,65)),linked=flags)
            if i==0:
                if not page.probes:
                    emit('stop',reason='no eligible original probe',affected=15);return
                first_target=page.probes[0]
                need(first_target in d.unvisited and d.source(first_target)=='direct'
                     and first_target not in d.visited,'bad probe')
                root_raw=A.root_box(d,raw=True)
                emit('strict_geometry',root_supported=root_raw['supported'],root_holes=root_raw['missing'],
                    representatives=tuple(G.vertices(page.grid,'strict').items()),target=first_target)
            published={}
            for v,arm,prev,memo in members:
                r=page.offer(arm,DEADLINE,memo)
                b=r.book;row=r.selected
                if i==0 and arm=='v1' and v==VARIANTS[0]:
                    if row is None:
                        emit('stop',reason='no primary V1',status=b['status'],
                             why=[check_row(d,a) for a in b['rows']],affected=15);return
                    raw=row['t']
                    strict=B.trace(d.token,'strict_diagnostic','strict',d.root,
                         raw['controls'],**raw['chart'])
                    es=B.assess(strict,d.source,d.read)
                    use=[(kind,s,k,until) for kind,s,k,until,_,ks in raw['checks'] if READ in ks]
                    emit('initial',target=first_target,selected=row['id'],key_uses=use,
                         strict_passed=es['passed'],strict_stop=es['first']['stop_verified'],
                         strict_bad=len(es['failures']),strict_first=es['failures'][0][:5] if es['failures'] else None)
                    if not any(t is not None and t>2*DT and a=='effective' for a,s,j,t in use):
                        emit('stop',reason='predeclared reader not in unpaid suffix',affected=15);return
                bid=r.note.get('cached_key')
                if bid is not None and bid not in published:
                    published[bid]=True
                    emit('quote',token=d.token,bid=bid,method=r.note['method'],
                         state=b['status'],ties=b['ties'],selected=row['id'] if row else None,
                         info=b['info'],entry_proof=signed_cut(page,r),
                         rows=[check_row(d,a) for a in b['rows']])
                basic=dict(version=v,arm=arm,i=i,token=d.token,bid=bid,
                     state=r.status,primary=r.note.get('primary'),target=r.note.get('target'),
                     listed=r.note.get('listed'),excluded=r.note.get('excluded'),
                     distance=r.note.get('distance'),identity=r.note.get('accepted'),
                     previous_target=r.note.get('previous_target'),
                     other_arrived=r.note.get('other_arrived'),other_source=r.note.get('other_source'),
                     old_edges=len(r.note.get('old_edges',())),
                     old_denied=[z for z in r.note.get('old_edges',()) if not z[3]])
                if row is None:
                    need((v,arm) not in finished,'duplicate outcome')
                    finished[v,arm]=(r.status,i,pose)
                    emit('finish',**basic,advanced=False)
                    continue
                need(row['eligible'] and row['audit']['first']['stop_verified'],'invalid advancement')
                pose2,ns2,memo2=r.cut()
                need(ns2==d.end_ns+DT and ns2<=DEADLINE,'deadline')
                oldrow=memo.previous if memo is not None else None
                drift={}
                if oldrow is not None:
                    ref=oldrow['t']['packets'][1:]
                    drift=dict(old_m=oldrow['m'],drops=row['m']<oldrow['m'],
                        delta_ns=row['price']-(oldrow['price']-DT),
                        same_primary=memo.active==memo2.active,
                        same_effective=bool(ref) and parts(row['t']['packets'][0]['effective'])==
                        parts(ref[0]['effective']))
                emit('step',**basic,**drift,route=row['id'],price=row['price'],m=row['m'],
                    first_stop=True,end_ns=ns2,cut=pose2)
                waiting.append((v,arm,pose2,d,memo2))
    need(not waiting and set(finished)=={(v,m) for v in VARIANTS for m in ARMS},
         'denominator')
    emit('complete',outcomes=[(v,m,*finished[v,m]) for v in VARIANTS for m in ARMS],
         issued=False,authorized=False,static=True)
