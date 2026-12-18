"""I135/1 -- closed-form horizontal development only. No sensor/host or entity API."""
from pathlib import Path
from time import process_time, monotonic_ns
from hashlib import sha256
from collections import Counter
from struct import Struct
import gzip, json, math as m, resource
from research.integration.s02.i133 import road133 as R
from research.sim.s02.p101 import geometry101 as geom, seam101 as seam
from research.sim.s02.p102 import join102 as J, slots102 as S
from research.sim.s02.p100 import optics100
from research.sim.s02.p57 import rolling57 as rolling
from research.sim.s02.p56 import port56 as wire
from research.terrain.s02.t116 import receive116 as L
from research.sim.s02.p103 import raw103 as judge
import menu135 as menu
T=R.T
need=R.need
CAL=Struct('<II6d')
HERE=Path(__file__).resolve().parent
CAP=4500
HORIZON=25
FLOOR=geom.Scene101((-4.8,4.8,-4.8,4.8,0.),())
def sha(x):return sha256(x).hexdigest()
def write(path,data):
    with path.open('xb') as f:f.write(data)
def literal(path,row):
    # All fields in insertion order. Decompress and read as literals, no pickle.
    with gzip.open(str(path)+'.txt.gz','xt',compresslevel=1,encoding='ascii') as f:
        f.write(repr(row)+'\n')
def dump(path,row):
    write(path,(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n').encode())
def read(path):return json.loads(path.read_bytes())

# Only the nominal table definition of T116. No test scenes or data imports.
def table116(blob):
    need(type(blob) is bytes and sha256(blob).hexdigest()==wire.RIG_CONFIG,'P24 byte identity')
    doc=json.loads(blob)
    dec,spec=doc['decoder'],doc['spec']
    packed=bytes.fromhex(doc['active_mask_le_hex'])
    need(len(packed)==7200 and doc['rig']==wire.RIG and
         spec['rays_after_mask']==seam.N and spec['rays_before_mask']==57600 and
         spec['period_ns']==wire.T==geom.T==100000000 and
         (dec['channels'],dec['rows'],dec['rotating_offset_m'],dec['fire_increment_us'],
          dec['block_phase_deg'],dec['block_us'],dec['nominal_hz'])==(32,1800,.03498,1.73,.13,55.56,10.) and
         doc['mount_m']==[.1725,0.,.84849],'P91 definition')
    blocked=bytearray()
    raw=bytearray()
    for b in range(57600):
        active=(packed[b//8]>>(b%8))&1
        blocked.append(1-active)
        if active:
            r,c=divmod(b,32)
            offset=c*1.73/55.56
            yaw=m.radians(r*(360./1800)+m.floor(offset*(36000./1800))*.01+.13)
            elev=m.radians(dec['vertical_deg'][c])
            az=yaw+m.radians(dec['horizontal_clockwise_deg'][c])
            ns=round(((r+offset)/1800/10)*1e9)
            raw.extend(CAL.pack(b,ns,.1725+.03498*m.cos(yaw),-.03498*m.sin(yaw),.84849,
                                m.cos(elev)*m.cos(az),-m.cos(elev)*m.sin(az),m.sin(elev)))
    need(sha256(blocked).hexdigest()==spec['effective_mask'],'expanded masked slots')
    table=bytes(raw)
    parsed=rolling.table(table)
    need(tuple(parsed)==tuple(k for k,flag in enumerate(blocked) if not flag) and
         len(parsed)==48845 and next(iter(parsed))==0 and parsed[0][0]==0 and
         parsed[57599][0]==99998070 and parsed[28816][0]==50027678,'P57 slot order')
    return table


def acquire(b,model,table,c,rev,pkt,d,book,offer,path):
    """Commit the chosen occurrence before deriving the next observations."""
    i=c.count
    need(c==rev and J.same(pkt['start'],c.cut) and
         b.R._trace(c.cut,(pkt,))==pkt['cut'],'cursor or integrated motion')
    page=None if d is None else (d.run_id,d.i,d.parent,d.token,d.end_ns,d.root)
    # No crossing a screen in this model. The complete conservative envelope
    # of both requested and effective motion must lie inside the floor.
    sweep=R._sweep(b,pkt)
    need(sweep and all(max(abs(x),abs(y))<=119 for x,y in sweep),'outside floor')
    a=J.Frame102(model.arm,i,i*T,(i+1)*T,c.chain,dict(pkt))
    v=J.Frame102(model.arm,rev.count,rev.count*T,(rev.count+1)*T,rev.chain,dict(pkt))
    kw=dict(C=b.C,wire=wire,page=page,book=book,offer=offer)
    args=dict(**kw,rolling=rolling,optics=optics100)
    # The audit cursor is separate from the producing one. Freeze its input
    # tag and both original segments before folding the same occurrence.
    check=J.join102(model,rev,v,**kw)
    def tag(cur,frame,basis):
        return judge.Tag103('P102/1',frame.arm,cur.domain,frame.index,frame.begin_ns,
                            frame.end_ns,cur.chain,basis,'exploration',frame.index==0)
    vt=tag(rev,v,check.basis)
    literal(path/'input',(tuple(a),page,len(sweep),R.digest(tuple(sorted(sweep))),tuple(check)))
    nxt,num=S.advance102(model,c,a,table,**args)
    orig=tag(c,a,num.joined.basis)
    for k in ('slots','hits','objects'):write(path/k,getattr(num,k))
    slots_sha,hits_sha=sha(num.slots),sha(num.hits)
    checked=S.audit102(model,rev,v,table,num,**args)
    need(J.same(tuple(nxt),tuple(checked)) and orig==vt and
         checked.count==i+1 and J.same(checked.cut,pkt['cut']),'independent chain')
    saved=judge.Checked103(vt,checked.chain,v.end_ns,num.counts,slots_sha,hits_sha)
    dump(path/'checked.json',dict(tag=orig,checked=saved,tail=num.tail_counts,
                                 objects_sha=sha(num.objects),cursor=checked))
    return nxt,checked,num,orig,saved


def ingest(b,arm,i,old,state,p,num,poses,chain):
    fresh=L.fold116(state,index=i,begin_ns=i*T,end_ns=(i+1)*T,hits=num.hits)
    delta=L.transition116(state,fresh)
    ground,veto,other=L.keysets(fresh)
    need(not veto and not other,'non-planar return or blocking veto -- reject')
    basis={}; static=0;first_tail=None
    for n,(x,y,z,beam,t,ox,oy,oz,dist) in enumerate(L.ROW.iter_unpack(num.hits)):
        q=L.xy116(x,y)
        need(z<oz and q in ground and L.band116(z)==0 and max(map(abs,q))<=120,
             'unsupported horizontal premise')
        if t>T-num.joined.pad_ns:
            static+=1
            if first_tail is None:first_tail=(n,beam,t,q)
        if q not in basis:
            basis[q]=(t,beam,q,b.F.at(p['start'],p['effective'],t),(ox,oy),(x,y))
    need(static==num.tail_counts[2],'residual returns')
    obs=(tuple(basis.values()),(),num.counts[1],0)
    d=R._Geometry(b,arm,i,old,p,obs,poses)
    d.token=R.digest(('I135/D',chain,d.token,fresh.digest))
    need(d.direct==ground and len(d.new)==delta['gained'] and not d.latched
         and all(L.inside116(q) for q in d.zone),'ground history mismatch')
    return d,fresh,dict(delta=delta,model_ground=len(ground),in_prior=len(d.zone&ground),
                        anchors=len(basis),unvisited=len(d.unvisited),first_tail=first_tail,
                        terrain_parent=state.digest if state else None,terrain=fresh.digest)


def shadows(b,d,grid,path):
    out={}
    for nav in ('layered','full'):
        graph=b.G.Graph()
        g=graph.refresh(d,grid,'paid')
        opts,book,_=menu.options(b,d,graph,grid,nav,2,CAP,HORIZON-1,None)
        pick=menu.admission(b,opts,book)
        menu.rank(b,d,opts,book,HORIZON-1)
        rows=[(r['goal'],r['source'],r['status'],r.get('wire_ns'),r.get('fits'),
               r.get('service_pose')) for r in book['terms'] if r.get('kind') in (None,'route')]
        out[nav]=dict(queries=[(r['goal'],r['status'],r['work']) for r in book['queries']],
                      routes=rows,accepted=pick,entries=len(opts),
                      best=book['ordinary']['B4'],targets=book['targets'][:2])
        literal(path/nav,(g,book))
        del graph,opts,book
    return out


def ticket(d,off):
    t=off['t']
    return dict(issue_ns=d.end_ns,root=d.root,page=d.token,request=off['meta']['goal'],
                service=t['end_state'],nominal=t['end'],wire_end=t['packets'][-1]['cut'],
                route=t['route_id'],price_ns=t['cost_ns'],paid_ns=t['paid_ns'],
                due_ns=d.end_ns+t['paid_ns'],deadline_ns=HORIZON*T,
                terminal_pad_ns=t['packets'][-1]['pad_ns'])


def close(out,model,scope,c,rev,reason,checked,raw):
    need(J.same(tuple(c),tuple(rev)) and len(checked)==len(raw)==c.count,'terminal evidence')
    a=J.stop102(model=model,c=rev,reason=reason)
    end=judge.End103(scope.arm,rev.domain,rev.chain,len(checked),rev.count,'none',
          dict(deadline='complete',veto='veto',no_selection='no_action')[reason],a['elapsed_ns'])
    dump(out/'end.json',dict(scope=scope,stop=a,end=end))
    def packets():
        for i,tag in enumerate(raw):
            sub=out/f'{i:02d}'
            yield judge.Packet103(tag,(sub/'slots').read_bytes(),(sub/'hits').read_bytes())
    report=judge.summarize103(scope,end,iter(checked),packets())
    dump(out/'curves.json',report)
    return report


def restore(file):
    s,e,h,root,curves=read(file)
    def curve(c):
        c[1]=tuple(judge.Point103(*p) for p in c[1])
        c[6]=tuple(map(tuple,c[6]))
        return judge.Curve103(*c)
    return judge.Arm103(judge.Scope103(*s),judge.End103(*e),h,tuple(root),
                        tuple(curve(c) for c in curves))


def work(b,rule,check,deadline):
    need(rule in ('hold','B4'),'arm')
    table=table116(Path('research/sim/s02/p24/rig.json').read_bytes())
    label='A' if rule=='hold' else 'B'
    arm='I135/1.'+label
    out=HERE/label;out.mkdir()
    model=seam.Model101(arm,HORIZON,FLOOR,wire.RIG,wire.RIG_CONFIG,sha(table))
    c=J.begin102(model);rev=J.begin102(model)
    scope=judge.Scope103('P102/1',arm,c.domain,c.chain,
         R.digest(('I135/1',tuple(model[1:]),R.BASE,3.,CAP,2,1,T,
                   sha((HERE/'PRE.sha256').read_bytes()))),
         R.digest((rule,'V1/paid','E91.B4',sha((HERE/'menu135.py').read_bytes()))),
         HORIZON,'model_end')
    dump(out/'scope.json',dict(model=model,scope=scope))
    print('START',arm,scope,'calibration',sha(table),flush=True)
    graph=b.G.Graph();state=None;poses=[];checked=[];raw=[];rows=[]
    old=carry=book=offers=chosen=grid=None
    sent=arrived=job=None
    reason=None; expected=set()
    rawrest=((T,0.,0.),)
    pkt=dict(start=R.BASE,cut=R.BASE,parts=rawrest,effective=b.wire(rawrest),end_ns=T,pad_ns=0)
    for i in range(HORIZON):
        check()
        need(c.count==i and ((chosen is None)==(i==0)),'source chronology')
        path=out/f'{i:02d}';path.mkdir()
        t0=process_time()
        c,rev,num,tag,stamp=acquire(b,model,table,c,rev,pkt,old,book,chosen,path)
        raw.append(tag);checked.append(stamp)
        # P102 and independent projection have both consumed the actual selected
        # occurrence. Do not clear the book or any offers before this line.
        offers=book=chosen=None
        t1=process_time()
        poses.append(c.cut)
        d,state,evidence=ingest(b,arm,i,old,state,pkt,num,poses,c.chain)
        actual={b.F.identity(q) for q in d.new}
        row=dict(i=i,at=d.end_ns,parent=d.parent,version=d.token,chain=c.chain,
                 packet=pkt,origin=sent,pose=d.root,raw_counts=num.counts,pad=pkt['pad_ns'],
                 pad_counts=num.tail_counts,model=evidence,
                 prediction=(len(expected),len(actual),len(expected&actual)) if i else None,
                 slot_cpu_s=t1-t0,issued=False,authorized=False)
        if job:
            hit=b.P.hits(d.root,b.V.physical(job['service']))
            exact=J.same(d.root,job['wire_end'])
            row.update(service_hit=hit,exact_end=exact,original_due=d.end_ns==job['due_ns'])
            if hit and arrived is None:
                arrived=dict(i=i,at=d.end_ns,pose=d.root,exact=exact,
                             on_time=d.end_ns<=job['due_ns'],pad=pkt['pad_ns'],
                             pad_counts=num.tail_counts,
                             accepted_route=(sent['rid']==job['route'] and sent['terminal_step']))
        box=b.A.root_box(d)
        row['standing']=box['counts'];row['root_ok']=box['supported']
        literal(path/'received',(row,tuple(d.basis),tuple(sorted(d.new))))
        print('RECEIVED',label,i,'pose',d.root,'counts',num.counts,'pad',pkt['pad_ns'],
              'new',len(actual),'arrival',arrived and arrived['i'],'cpu',round(process_time(),3),
              'peak',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)
        check()
        del num
        if process_time()>810 or monotonic_ns()+100_000_000_000>=deadline or resource.getrusage(resource.RUSAGE_SELF).ru_maxrss>=260000:
            raise RuntimeError('I135 conservative resource stop')
        t2=process_time()
        if c.count==HORIZON:
            reason='deadline'
        elif not box['supported']:
            reason='veto'
        else:
            fresh=b.M.Masks(d)
            update=graph.refresh(d,fresh,'paid')
            if grid is not None:update['delta']=b.V.reconcile(grid,fresh)
            grid=fresh
            if i==0 and rule=='hold':
                row['shadow']=shadows(b,d,grid,path)
                check()
            graph.launch(grid,'paid')
            row['vertices']=len(graph.probes)
            t3=process_time()
            remaining=HORIZON-c.count
            offers,book,ix=menu.options(b,d,graph,grid,'v1',2 if i==0 else 1,
                                        CAP,remaining,carry)
            t4=process_time()
            next_packet,nxt=menu.decide(b,d,offers,book,ix,rule,remaining)
            t5=process_time()
            book.update(page=(d.run_id,i,d.parent,d.token,d.end_ns,d.root),
                        vertices=tuple(graph.probes.items()),refresh=update)
            k=book['selected']; results=book['ordinary']
            row.update(elig=len(offers),terms=len(book['terms']),selected=k,
                  queries=[(q['goal'],q['status'],q['work']) for q in book['queries']],
                  targets=book['targets'][:2 if not i else 1],
                  old=ix,held=book['hold'],ordinary=results,price_cpu_s=(t3-t2,t4-t3,t5-t4),
                  whole=sum(o['meta']['terminal'] for o in offers),
                  status=dict(Counter(r['status'] for r in book['terms'])))
            if not i and 'shadow' in row:
                need(all(h['targets']==row['targets'] for h in row['shadow'].values()),
                     'different initial sites')
            if next_packet is None:
                row['block']=book['stop'];reason='no_selection'
            else:
                chosen=offers[k]; r=chosen['meta']
                if i==0:
                    need(r['terminal'] and r['fits'] and r['kind']=='route','root contract')
                    job=ticket(d,chosen)
                    dump(out/'accepted.json',job)
                original=job if job else None
                head=book['word_heads'][k]
                sent=dict(rid=r['route_id'],start=r['start'],end=r['end'],term=r['id'],
                    terminal_step=r['start']+1==len(chosen['t']['packets']),
                    nominal_ns=r['nominal_full_ns'],interval_ns=r['wire_ns'],cost_ns=T,
                    index=k,head=head,kind=r['kind'],goal=r['goal'],target=r['service_pose'],
                    prior=r['prior'],source=r['source'],material=r['parent'],
                    held=book['hold'],b4_head=head in results['B4']['heads'],
                    b4_term=k in results['B4']['ties'],
                    old_head=book['word_heads'][ix] if ix is not None else None)
                row['next']=sent
                if ix is not None:
                    row['must_change']=bool(results['B4']['heads']) and sent['old_head'] not in results['B4']['heads']
                expected=set(book['predicted_first'])
                pkt=dict(next_packet)
                carry=nxt
                old=d
            # Original charts, literal priced packets, forecast onset per source,
            # failure rows and every alias retained before advancing.
            literal(path/'decision',book)
            print('DECISION',label,i,'queries',row['queries'],'N',len(offers),
                  'ix',ix,'k',k,'B4',results['B4']['rep'],'job',job and job['service'],
                  'cpu',round(process_time(),3),'peak',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  flush=True)
        if reason:row['end']=reason
        rows.append(row)
        dump(path/'row.json',row)
        if reason:break
    need(reason and c.count==len(rows),'no close')
    check()
    report=close(out,model,scope,c,rev,reason,checked,raw)
    summary=dict(arm=arm,reason=reason,packets=len(rows),active=len(rows)-1,
        elapsed_ns=c.count*T,cut=c.cut,job=job,arrival=arrived,
        next_after_arrival=(rows[arrived['i']].get('next') if arrived else None),
        final=[(z.phase,z.initial_raw,z.last_raw,z.observed_area_key_ns) for z in report.curves],
        rows=rows)
    dump(out/'summary.json',summary)
    print('CLOSED',label,reason,'rows',len(rows),'arrival',arrived,'raw',summary['final'],flush=True)
    check()
    if rule=='B4':
        paired(report,summary)


def paired(report,right):
    # Only after the final deadline/stop has been folded. No optimizer runs here.
    left=read(HERE/'A/summary.json')
    leftcurve=restore(HERE/'A/curves.json')
    comparison=judge.compare103(leftcurve,report)
    need(comparison['phases'] is not None,'first packet not comparable')
    a=left['job'];b=right['job']
    common=('request','service','wire_end','issue_ns','price_ns','paid_ns','deadline_ns')
    if a and b:need(all(a[k]==json.loads(json.dumps(b[k])) for k in common),'different contracts')
    else:need(a is b is None,'inconsistent first block')
    l,r=left['rows'],right['rows']
    la=[x['next'] for x in l if 'next' in x]
    ra=[x['next'] for x in r if 'next' in x]
    fork=next((i+1 for i,(x,y) in enumerate(zip(la,ra)) if x['head']!=y['head']),None)
    first_forced=next((x['i']+1 for x in l if x['i'] and x.get('must_change')
                       and x['next']['held']),None)
    exact_shared=0
    for x,y in zip(l,r):
        if json.dumps(x['packet'],separators=(',',':'))!=json.dumps(y['packet'],separators=(',',':')):break
        exact_shared+=1
    comp=dict(status=comparison['status'],through=comparison['phases'],first_fork=fork,
        same_literal_packets_including_root=exact_shared,
        first_forced_on_hold_history=first_forced,
        arrivals=[left['arrival'],right['arrival']],same_contract=bool(a and b),
        b4_all_held_heads=all(z['b4_head'] for z in la if z['held']),
        b4_all_held_intervals=all(z['b4_term'] for z in la if z['held']))
    dump(HERE/'pair.json',comp)
    print('PAIR',comp['status'],'first_fork',fork,'forced',first_forced,
          'all_held_heads',comp['b4_all_held_heads'],flush=True)
