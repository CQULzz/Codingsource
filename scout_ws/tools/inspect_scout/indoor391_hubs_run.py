"""Indoor391 Scout. Replay archived evidence and stored motion words only.

No planning, no trial of another control, and no substitution from other arms.
The dispatch map is frozen before using any later readback for fulfilment.
"""
from hashlib import sha256
from math import dist, fsum, sqrt, cos, sin
from zipfile import ZipFile
import csv, json
import numpy as np
from draw import WS, OUT, require
from indoor391_heading_run import DATA, Mission, geometry, route, assess, pin, read, SOURCES
from indoor391_v31b_run import Ledger, TICK
from indoor391_map import read_wire
from tunnel120_run import grid, read_cdr
from tunnel193_run import within, write
from door_run import aligned, canonical_sha
from sensor_run import command

NAME='indoor391_hubs'
BASE=WS/'evidence/garage/planar_reference_01/exploration_queries_01'
REG='a6d910c84f6549bf3549c3ed70211d2d414e3e111f656c27cbc56d9cd2fe4e62'
RESULT='33b41fb2d1fb5f58b00924d3937129ea2fe6bd712a832aeacf05864c5b1871c3'
VERSIONS=(22,85,196,314)
WINDOWS={85:196,196:314}
METHODS=('roadmap','driven_only','full_grid','direct_hybrid')
S=.04


def inputs():
    require(pin(BASE/'REGISTERED.md')==REG and pin(BASE/'RESULTS.sha256')==RESULT,'protocol and results')
    roadmap=WS/'src/scout_navigation/scout_navigation/roadmap.py'
    require(pin(roadmap)=='3ce15e3edf161594220679d9e2df78faa256ecd60d572c16fb8948c235afc960' and
        'LINK = 40' in roadmap.read_text() and 'if hypot(t[0]-u[0], t[1]-u[1]) <= LINK:' in roadmap.read_text(),
        'frozen target admission rule')
    manifest={k:h for h,k in [line.split() for line in (BASE/'RESULTS.sha256').read_text().splitlines()]}
    for name,h in manifest.items():
        if name in ('queries.csv','RESULTS.md','cold_01/indoor391/frames.jsonl') or any(
                name in (f'four_01/indoor391_v{v}.json',f'cold_01/indoor391/map_{v}.npz',
                      f'cold_01/indoor391/v{v}.json') for v in VERSIONS):
            require(pin(BASE/name)==h,name)
    require(sum(k.startswith(str(BASE.relative_to(WS))) for k in SOURCES)>=17,'required reference files')
    with (BASE/'queries.csv').open() as f:
        rows=[z for z in csv.DictReader(f) if z['page'] in {f'indoor391_v{s}' for s in VERSIONS}]
    lookup={(int(z['page'].split('_v')[1]),int(z['index']),z['method']):z for z in rows}
    require(len(rows)==len(lookup)==112,'same 28 candidates per method')
    return lookup,read(BASE/'cold_01/indoor391/frames.jsonl')


def snapshot(v,world,driven,cold):
    path=BASE/f'cold_01/indoor391/map_{v}.npz'
    require(pin(path)==cold['map']['sha256'],'archived map')
    with np.load(path,allow_pickle=False) as a:
        spec=json.loads(a['spec'].tobytes())
        require(spec['version']==v and spec['ns']==v*TICK and not spec['bootstrap'] and
            spec['prior_center']==[0.,0.] and not spec['expired'] and not spec['bridge']['actions'] and
            spec['root']==cold['root'] and spec['ordered']==cold['batches'][0]['ports'],'same map and query order')
        # Independent dense mission indexed by world [x,y], archive tiles by row then column.
        tx,ty=np.array(spec['addresses']).T
        def indices(key):
            k,y,x=np.nonzero(a[key])
            return tx[k]*128+x,ty[k]*128+y
        for key,actual in [('direct',world.direct),('veto',world.veto),('hard',world.hard),
                           ('seen',world.seen),('measured_seen',world.me),('scored',np.isfinite(world.scores[0]))]:
            x,y=indices(key)
            require(actual.sum()==len(x) and actual[world.o+x,world.o+y].all(),f'{key} v{v}')
        require(np.array_equal(world.scores[:,world.o+x,world.o+y].T,a['scores']),'raw 8-way scores')
        tx,ty=np.array(spec['driven']).T
        x,y=indices('driven')
        require(set(zip(x.tolist(),y.tolist()))==driven,'independent measured_sweep v'+str(v))
    return spec


def page(v,world,driven,lookup,n,frame):
    cold=read(BASE/f'cold_01/indoor391/v{v}.json')
    raw=read(BASE/f'four_01/indoor391_v{v}.json')
    spec=snapshot(v,world,driven,cold)
    ports=spec['ordered'];root=spec['root'];arms=raw['arms']
    require(frame.keys()-cold.keys()=={'first_charge','follow_charge'} and
        all(cold[k]==frame[k] for k in frame if k in cold) and cold['original_issued_word']==n['word'] and
        n['exploration_choice']==cold['original_choice'] and n['grid_root']==root==frame['root'] and
        raw['checks']['complete_original_match'] and raw['checks']['historical_caches_empty'] and
        raw['checks']['nominations']==len(ports)==raw['checks']['reference_queries'] and
        all(a['root']==root and a['version']==v and not a['bootstrap'] and len(a['rows'])==len(ports)
            and a['evidence']==spec['evidence'] for a in arms.values()),'original source and four queries')
    choices=[];i0=ports.index(n['exploration_choice']['goal'])
    for i,g in enumerate(ports):
        dest=g[:2]
        near=min(driven|{tuple(root[:2])},key=lambda q:((q[0]-dest[0])**2+(q[1]-dest[1])**2,q))
        d2=sum((x-y)**2 for x,y in zip(dest,near))
        methods={}
        for method in METHODS:
            r=arms[method]['rows'][i];a=r['answer'];z=lookup[v,i,method]
            require(r['index']==i and r['queried'] and r['goal']==a['goal']==g==json.loads(z['goal']) and
                a['start']==root==json.loads(z['root']) and z['queried']=='True' and z['raw_status']==a['status']
                and int(z['nearest_driven_or_root_d2_cells'])==d2 and
                (z['same_target_as_original_choice']=='True')==(i==i0),'common goal and final jump')
            if method=='roadmap':require(a==cold['first'][i]['answer'],'original route')
            eligible=False;ticks=None;gain=None
            if a['ok']:
                s=r['service'];ticks=s['ticks_with_ack'];gain=s['path_count']
                eligible=bool(s['nominal_pass'] and ticks<=150 and gain>0)
                require(not s['ingress_ticks'] and s['single_eligible']==eligible and r['audit']['supported']
                    and ticks==int(z['ticks_ack']) and gain==int(z['views'])
                    and sha256(a['word'].encode()).hexdigest()==z['word_sha256'],'qualified word')
                for h in r['audit']['intermediate']:
                    q=tuple(h['pose'][:2])
                    require(h['direct']==bool(world.direct[world.ix(q)]) and h['driven']==(q in driven) and
                           (method!='driven_only' or h['driven']),'intermediate filter')
            require(eligible==(z['eligible']=='True'),'candidate status')
            methods[method]=dict(eligible=eligible,status=a['status'],ticks=ticks,proxy_cells=gain)
        lost=methods['roadmap']['eligible'] and not methods['driven_only']['eligible']
        if lost:
            require(methods['driven_only']['status']=='no_candidate' and any(
                h['direct'] and not h['driven'] for h in arms['roadmap']['rows'][i]['audit']['intermediate']),
                'lost candidates had undriven direct hubs')
        choices.append(dict(index=i,goal=g,selected=i==i0,methods=methods,nearest_root_or_driven=near,
            d2_cells=d2,d_min_m=sqrt(d2)*S,ablation_lost=lost,necessary_jump_fails=d2>40**2))
    result=dict(v=v,root=root,driven_cells=len(driven),direct_cells=int(world.direct.sum()),choices=choices,
        issued_index_in_ordered_ports=i0,issued_index_in_eligible_menu=n['exploration_choice']['index'])
    return result,arms


def check_word(m,world,driven,r):
    a=r['answer'];s=r['service'];audit=r['audit']
    rec=route(m,a['start'],a['word']);support=assess(world,rec)
    u=tuple(a['start']);body=set();states=[u]
    for c in a['word']+'S':
        body.update((u[0]+x,u[1]+y) for x,y in m.template(u[2],c)[0])
        if c!='S':u=m.T.next_state(u,c);states.append(u)
    direct={q for q in body if world.direct[world.ix(q)]}
    pre=direct-driven
    require(support['ok'] and not a['prior_checks'] and rec['end']==a['end']==list(u) and
          rec['ticks']==s['ticks_with_ack'] and len(rec['gates'])==audit['directional'] and
          len(body)==audit['body']==len(direct) and len(pre)==audit['direct_undriven'] and
          not audit['unscored_readers'] and not audit['prior_only'],'dispatch word, support and readers')
    require(canonical_sha(sorted(body))==audit['body_sha'] and canonical_sha(rec['gates'])==audit['gates_sha'],
          'closed body and directional reader sets')
    return dict(word=a['word'],poses=rec['points'],states=states,end=list(u),ticks=rec['ticks'],
        proxy_cells=s['path_count'],body_cells=len(body),body_sha256=audit['body_sha'],
        direct_undriven=len(pre),prior_only=len(body-direct),direct_in_prior=sum(within(*q) for q in direct),
        readers=audit['directional'],reader_sha256=audit['gates_sha'],prior_checks=0,
        controls=rec['controls']),body,pre


def dispatch(m,v,world,driven,p,arms,n,path):
    i=p['issued_index_in_ordered_ports'];row=arms['roadmap']['rows'][i]
    orig,body,pre=check_word(m,world,driven,row)
    gridline,_,_=check_word(m,world,driven,arms['full_grid']['rows'][i])
    require(orig['end']==gridline['end'] and orig['ticks']==WINDOWS[v]-v and orig['word']==n['word']
          and len(path)==len(orig['poses'])==n['path_poses'] and all(aligned(a,b) for a,b in zip(path,orig['poses']))
          and orig['body_cells']==n['swept_support_cells']==n['swept_measured_cells']
          and orig['readers']==n['directional_gates'] and not n['swept_prior_cells']
          and p['choices'][i]['necessary_jump_fails'] and p['choices'][i]['ablation_lost'],'original dispatch')
    nodes=row['answer']['waypoints']
    require(nodes[1:-1]==[w['pose'] for w in row['audit']['intermediate']] and
        all(w['direct'] and not w['driven'] for w in row['audit']['intermediate']) and
        len(nodes)==5 and all(dist(q[:2],r[:2])<=40 for q,r in zip(nodes,nodes[1:])),'three untraversed hubs')
    hubs=[]
    for q in nodes[1:-1]:
        j=orig['states'].index(tuple(q))
        require(aligned(path[j],orig['poses'][j]),'original Path contains exact station pose')
        hubs.append(dict(pose=q,path_index=j,xyyaw_m_rad=path[j]))
    # Crop only the background. Original stored paths, complete body and later receipts are checked in-frame.
    bounds={85:(42,197,-35,60),196:(138,293,-72,23)}[v]
    l,r,b,t=bounds
    def value(q):
        j=world.ix(q)
        if world.veto[j]:return '2'
        if world.direct[j]:return '4' if q in driven else '1'
        return '3' if within(*q) else '0'
    bg=[''.join(value((x,y)) for x in range(l,r+1)) for y in range(t,b-1,-1)]
    return dict(v=v,end_v=WINDOWS[v],nomination=i,root=p['root'],ht_bounds_cells=bounds,ht_rows=bg,
        original=orig,original_path=path,full_grid=gridline,hubs=hubs,body=sorted(body),new_to_body=sorted(pre),
        final_hop_m=S*dist(nodes[-2][:2],nodes[-1][:2]),nearest_m=p['choices'][i]['d_min_m'],
        nearest_cell=p['choices'][i]['nearest_root_or_driven'])


def fulfil(m,q,poses,receipts,motion,steps):
    v,end=q['v'],q['end_v'];orig=q['original'];pre=set(q['new_to_body']);body=set(q['body'])
    segment=poses[v-1:end];sw=set();records=[];first={}
    for j,k in enumerate(range(v,end)):
        ack=receipts[k];cmd=motion[k]
        require(ack['decision_version']==v and ack['ok'] and dist(cmd,orig['controls'][j])<1e-7 and
                not ack['executed_prior_cells'] and not ack['executed_hard_cells'] and
                not ack['executed_unsupported_cells'],'read-back of every approved motion')
        subset=steps[k+1];sw.update(subset)
        for pt in pre&subset:first.setdefault(pt,k+1)
        records.append(dict(source=k,readback=k+1,ds=cmd[0],da=cmd[1],new_swept_cumulative=len(first)))
    exact=[]
    for actual in q['original_path']:
        lo=exact[-1]-v if exact else 0
        exact.append(v+next(i for i,z in enumerate(segment) if i>=lo and aligned(actual,z)))
    for hub in q['hubs']:
        hub['first_pose_version']=exact[hub['path_index']]
        hub['first_measured_sweep_version']=first[tuple(hub['pose'][:2])]
    require(exact[0]==v and exact[-1]==end-1 and max(abs(x) for x in motion[end-1])<1e-8 and
            all(a<b for a,b in zip(exact,exact[1:])) and len(records)==orig['ticks'],'exact poses, final confirmation')
    # Same physical readbacks with multi-tick pivots grouped into their archived Path intervals.
    grouped_turn=set();grouped_straight=set()
    for a,b,c in zip(exact,exact[1:],orig['word']):
        g=grouped_turn if c in '+-' else grouped_straight
        g.update(m.measured_sweep(segment[a-v],segment[b-v]))
    difference=body-sw
    require(sw<=body and grouped_turn|grouped_straight==body and difference<=grouped_turn and
        not difference&grouped_straight and all(any((x+i,y+j) in sw for i in (-1,0,1)
          for j in (-1,0,1)) for x,y in difference),'grouping of the actual rotations')
    q['actual']=dict(poses=segment,exact_path_versions=exact,readbacks=records,
        length_m=fsum(abs(a['ds']) for a in records),reverse_m=fsum(max(-a['ds'],0) for a in records),
        first_endpoint=end-1,confirmed=end,body_cells=len(sw),swept_in_plan=len(sw&body),
        swept_previously_undriven=len(pre&sw),not_swept_previously_undriven=sorted(pre-sw),
        plan_only=sorted(body-sw),actual_only=sorted(sw-body),prior_only_checks=0,
        grouped_by_original_path=dict(sweep_cells=len(grouped_turn|grouped_straight),
             matches_entire_plan=True,all_plan_only_in_turns=True,all_plan_only_neighbor_actual=True,
             previously_traversed_discrepancy=len(difference-pre)))


def counts(pages):
    items=[(p['v'],q) for p in pages for q in p['choices']]
    def positions(rows):return len({(v,*q['goal'][:2]) for v,q in rows})
    qualified={k:[(v,q) for v,q in items if q['methods'][k]['eligible']] for k in METHODS}
    methods={k:dict(poses=len(rows),positions=positions(rows)) for k,rows in qualified.items()}
    lost=[(v,q) for v,q in items if q['ablation_lost']]
    fails=sum(q['necessary_jump_fails'] for v,q in lost)
    extra=[(v,q['index']) for v,q in qualified['full_grid'] if not q['methods']['roadmap']['eligible']]
    require(all(q['methods']['full_grid']['eligible'] for v,q in qualified['roadmap']) and
        all(q['methods']['roadmap']['eligible'] for v,q in qualified['driven_only']) and
        len(items)==28 and positions(items)==16 and len(lost)==15 and fails==11 and
        extra==[(22,2),(196,4)] and [t['poses'] for t in methods.values()]==[19,4,21,16],
        'non-bootstrap sample only')
    return dict(poses=len(items),page_positions=positions(items),qualified=methods,lost=len(lost),
                necessary_jump_fails=fails,grid_additional=extra)


def run():
    lookup,cold=inputs();m=geometry();L=Ledger('pair_path_ticks')
    require(L.p==DATA and len(cold)==314,'identity')
    world=Mission();poses=[];steps={};driven=set();receipts={};motion={};pages=[];cases=[];packets=[]
    active=None;wp=0
    with ZipFile(DATA/'wire.zip') as w, ZipFile(DATA/'rejection_cdr.zip') as z, ZipFile(DATA/'consumer_cdr.zip') as c:
        for v,frame in enumerate(cold,1):
            ns=TICK*v;t=L.tr[v-1];pose=t['odom_xyyaw'];pair=L.cdr['frames'][str(ns)]
            require(frame['v']==v and frame['join']=={name:pair['/scout/'+name]['sha256'] for name in ('ht','odom')},
                    'same HT and odometry as the four archived methods')
            data={};shas={}
            for name in ('ht','odom','navigation_status','actions','path'):
                (fn,item),=L.index[v][name]
                raw=read_cdr(w if fn=='wire.zip' else z,item,ns);shas[name]=item['sha256']
                if name in ('ht','odom'):require(read_cdr(c,pair['/scout/'+name],ns)==raw,'same consumed bytes')
                if name=='ht':
                    ht,center=grid(raw,ns,pose);world.ingest(ht,center)
                else:data[name]=read_wire(raw,name,ns)[0]
            od=data['odom'];n=data['navigation_status'];path=[[x,y,a] for x,y,_,a in data['path']]
            require(t['stamp_ns']==n['stamp_ns']==n['map_ns']==n['plan_ns']==ns and n==L.primary['navigation_status'][ns]
                 and n['version']==v and aligned(pose,n['measured_pose']) and aligned(pose,[*od['xyz'][:2],od['yaw']])
                 and aligned(pose,[t['x'],t['y'],t['yaw']]) and ('original_issued_word' not in frame or n['word']==frame['original_issued_word']) and
                 n['path_poses']==len(path) and path and aligned(path[0],pose) and aligned(path[-1],n['target']) and
                 data['actions']=={k:n[k] for k in ('stamp_ns','plan_ns','version','ok','word')},'same-stamp chain')
            steps[v]=m.measured_sweep(poses[-1] if poses else None,pose);driven.update(steps[v]);poses.append(pose)
            receipts[v]=n;packets.append(dict(v=v,stamp_ns=ns,sha256=shas))
            if v in VERSIONS:
                require(n['status']=='verified' and n['decision_version']==v and t['state']=='reached','dispatch')
                p,arms=page(v,world,driven,lookup,n,frame);pages.append(p)
                if v in WINDOWS:cases.append(dispatch(m,v,world,driven,p,arms,n,path))
            if v==314:break
            b=L.tr[v];d,a=b['signed_m'],b['turn_rad']
            if path!=active or t['state']!='tracking':wp=int(len(path)>1)
            active=path;wp,c0,c1=command(pose,path,wp)
            require(n==b['source_status'] and n['ok'] and b['source_version']==v and b['source_plan_ns']==b['nav_ack_ns']==ns
                and dist((d,a),(c0,c1))<1e-7 and aligned(b['odom_xyyaw'],[pose[0]+d*cos(pose[2]),
                pose[1]+d*sin(pose[2]),pose[2]+a]),'authorized readback')
            motion[v]=[d,a]
    for q in cases:
        require(q['nearest_cell']!=tuple(q['root'][:2]),'nearest measured envelope cell')
        fulfil(m,q,poses,receipts,motion,steps)
    report=dict(source=str(DATA),version='Indoor391 v31b pair_path_ticks',scope='Closed-loop simulation. Only Scout recorded. Other queries offline, budgets heterogeneous. Frozen prefix ends at v314.',
        scale_m=S,map_codes=['unknown or unsupported','direct','veto','prior-only','direct and previously traversed'],
        map_order='x increases right, y increases up. Row 0 at max y, cell-centered, inclusive bounds.',
        sweep='template[0] on stored motion word incl. S, measured_sweep on successive recorded poses. Closed-cell conservative envelopes, not physical contact.',
        counts=counts(pages),pages=pages,segments=cases,packet_hashes=packets,hashes={**L.hashes,**SOURCES})
    write(OUT/(NAME+'.json'),report)
    for q in cases:
        print(q['v'],[h['first_pose_version'] for h in q['hubs']],q['original']['direct_in_prior'],
            {k:v for k,v in q['actual'].items() if k not in ('poses','readbacks','exact_path_versions')})
    print(report['counts'])
    return report


if __name__=='__main__':run()
