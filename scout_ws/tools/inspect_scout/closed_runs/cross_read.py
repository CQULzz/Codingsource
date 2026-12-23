#!/usr/bin/env python3
"""Signed Indoor391 cross01 single-arm files only. CPU-only offline raw-CDR and entity reader.
Run with taskset -c 8 ionice -c 3 nice -n 19 python3 -B cross_read.py
No navigation code, alternate commands, extrapolation, or live topics.
"""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key] = '1'
import hashlib,json,math,struct,zipfile
from datetime import datetime
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
if HERE.name=='closed_runs': HERE=HERE.parents[2]/'evidence/visual/cross391_prep'
S = HERE.parents[1]/'sim/cross_grid_01'
E = HERE.parents[1]/'exploration/cross_results_01'
R = Path('/mnt/data/scout_research_20261219/sim77/indoor391_cross01')
from itertools import combinations
N,NS = 391,100000000
ARM = ('frontier_sparse','frontier_grid','rate_grid','rate_sparse')
PIN = dict(zip(ARM,(
    '5be6b5ed8bc7c1981093bfe8f8ca17132b0bd8edea40e845ce9ce97068f25825',
    'c470f0da9f5910fb2162ff8ad92e56d41f8bfe5f3a731646a540acb451743c28',
    '9553d9b55b90afb8b65e7dad1d4a05babc416789e2896cf945c91ae963951d76',
    'a30fa6912be70db9f614e5dd782ce1abbf5c834ee4fa59640095a9dea1815ef0')))
KEYS={1,21,22,25,26,27,28,41,42,43,78,79,80,84,85,86,87,196,390,391}
def read(p):
    return json.loads(p.read_bytes())
def filehash(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):
            h.update(b)
    return h.hexdigest()
def rows(p):
    with p.open() as f: return [json.loads(s) for s in f]
def digest(x): return hashlib.sha256(x).hexdigest()
def near(a,b,tol=1e-8): return abs(a-b)<tol
def samepose(p,q): return near(p[0],q[0]) and near(p[1],q[1]) and near(math.remainder(p[2]-q[2],2*math.pi),0)
def signed(k):
    x=S/(k+'_review.json'); y=E/(k+'.json')
    assert filehash(x)==filehash(y)==PIN[k]
    a=read(x);assert a['scored'] and a['arm']==k
    assert a['comparison'] is None and list(a['arms'])==[k]
    return a['arms'][k]
def stamp(b):
    s,n=struct.unpack_from('<iI',b,4)
    assert b[:4]==b'\x00\x01\x00\x00' and b[16:20]==b'map\x00'
    return s*10**9+n
def packet(z,m):
    b=z.read(m['name'])
    assert len(b)==m['bytes'] and digest(b)==m['sha256']
    return b
def txt(b):
    n=struct.unpack_from('<I',b,4)[0]
    assert not any(b[7+n:])
    return json.loads(b[8:7+n])
def path_info(b,save):
    n=struct.unpack_from('<I',b,20)[0]
    assert len(b)==(28+72*n if n else 24)
    def pose(i):
        x,y,z,qx,qy,qz,qw=struct.unpack_from('<7d',b,44+i*72)
        assert near(qx,0) and near(qy,0)
        return [x,y,2*math.atan2(qz,qw)]
    if not n:return 0,None,None,[]
    return n,pose(0),pose(n-1),([pose(i) for i in range(n)] if save else None)
def wire(d):
    w=read(d/'wire.json')
    assert w['complete'] and not w['loss'] and not w['invalid'] and w['count']==N
    msgs={q:{} for q in ('actions','navigation_status','path')}
    feedback=[]
    with zipfile.ZipFile(d/'wire.zip') as z:
        for m in w['messages']:
            t=m['topic'].rsplit('/',1)[-1]
            b=packet(z,m); sn=m['stamp_ns']; v,r=divmod(sn,NS);assert not r
            if t=='execution_status':
                feedback.append(txt(b)); continue
            assert v not in msgs[t] and 1<=v<=N
            if t=='path':
                assert stamp(b)==sn
                msgs[t][v]=path_info(b,True)
            else:
                q=txt(b); assert q['version']==v and q['stamp_ns']==q['plan_ns']==sn
                msgs[t][v]=q
    assert feedback==rows(d/'feedback/published_feedback.jsonl')
    assert all(len(z)==N for z in msgs.values())
    return msgs,len(feedback)
def base(k):
    print(k,'originals and wire',flush=True)
    d=R/k;record=signed(k);f=record['summary'];m=record['metrics']
    assert m['complete'] and not m['problems'] and f['terminal_only']==N and f['checks']['issued_intervals']==N-1
    after=S/('relay_'+k+'_after.json'); returned=S/(k+'_returned.json')
    h=read(after);ret=read(returned)
    assert h['host_empty'] and h['lock_free'] and not h['issues'] and not h['live_or_reused'] and len(h['started'])==7 and ret['rc']==0
    assert h['result']['terminal_verified'] and h['result']['entity_frames_at_stop']==N
    seal=read(d/'feedback/seal.json')
    assert seal['complete'] and seal['consumer']['files']==f['consumer_archive']['files']
    expected={**f['file_sha256'],**h['files'],**seal['files'],**seal['consumer']['files']}
    assert expected['feedback/trajectory.jsonl']==seal['trajectory_sha256']==f['closure']['trajectory_sha256']
    assert expected['feedback/seal.json']==f['closure']['seal_sha256']
    assert expected['planning_order.jsonl']==seal['journal_sha256']
    assert expected['wire.zip']==f['wire']['archive_sha256'] and expected['rejection_cdr.zip']==f['observations']['archive_sha256']
    for name,sha in expected.items():
        assert filehash(d/name)==sha,(k,name)
    w,feedback=wire(d)
    tr=rows(d/'feedback/trajectory.jsonl')
    history=rows(d/'planning_order.jsonl')
    journal=[x for x in history if x['kind']=='issued']
    joins=[x for x in history if x['kind']=='join']
    assert len(tr)==len(journal)==len(joins)==N
    assert feedback==f['wire']['execution_count']
    c,r=[read(d/(s+'_cdr.json'))['frames'] for s in ('consumer','rejection')]
    assert len(c)==len(r)==N

    term=read(d/'feedback/terminal.json')
    assert not term['motion_issued'] and not seal['controller']['terminal_motion_issued']
    assert term['source_version']==N and term['stamp_ns']==term['nav_ack_ns']==term['source_plan_ns']==N*NS
    assert term['source_status']==w['navigation_status'][N] and term['source_status_sha256']==f['wire']['last_nav_text_sha256']
    assert term['trajectory_sha256']==expected['feedback/trajectory.jsonl']
    assert term['published_feedback_sha256']==expected['feedback/published_feedback.jsonl']
    assert samepose(term['entity_xyyaw'],[tr[-1][x] for x in ('x','y','yaw')])
    assert all(expected[name]==sha for name,sha in f['file_sha256'].items())
    assert f['journal_sha256']==expected['planning_order.jsonl']
    assert expected['wire.json']==f['wire']['index_sha256'] and expected['rejection_cdr.json']==f['observations']['index_sha256']
    assert expected['feedback/terminal.json']==f['closure']['terminal_sha256'] and expected['feedback/closed.json']==f['closure']['closed_sha256']
    frames=[];events={};audit=[];sources={name:[] for name in ('forward','reverse','pivot','arrival','refusal')}
    for v,(e,p,j) in enumerate(zip(tr,journal,joins),1):
        ns=v*NS; t=str(ns); n=w['navigation_status'][v]; a=w['actions'][v]; q=p['study']
        assert p['ns']==j['ns']==e['stamp_ns']==q['stamp_ns']==ns and p['version']==q['version']==v
        assert a['ok']==n['ok']==q['ok'] and a['word']==n['word'] and n['status']==q['status']
        pose=[e['x'],e['y'],e['yaw']]
        assert samepose(pose,e['odom_xyyaw']) and samepose(pose,n['measured_pose'])
        count,start,goal,path=w['path'][v]
        assert count==n['path_poses'] and bool(count)==n['ok'],(k,v,'path')
        if count:
            assert samepose(start,pose) and samepose(goal,n['target']),(k,v,'endpoints',start,pose,goal,n['target'])
        assert q['experiment_arm']==p['cross']['experiment_arm']==k and p['cross']['version']==v
        assert p['cross']['policy']==q['policy']==f['policy'] and samepose(p['cross']['measured'],pose)
        assert p['cross']['solver']==k.split('_')[-1]
        assert not n['ingress'] and count==len(n['word'])+1
        assert abs(sum(math.dist(s[:2],t[:2]) for s,t in zip(path,path[1:]))-n['path_m'])<=.000006
        for topic in ('ht','odom'):
            key='/scout/'+topic; m1=c[t][key]; m2=r[t][key]
            assert m1['stamp_ns']==m2['stamp_ns']==ns and m1['name']==m2['name']
            assert m1['sha256']==m2['sha256']==j['hashes'][topic] and m1['bytes']==m2['bytes']
        control=None
        if v<N:
            nxt=tr[v]
            assert nxt['source_version']==v and nxt['source_plan_ns']==nxt['nav_ack_ns']==ns and nxt['source_status']==n
            dx,dy=nxt['x']-e['x'],nxt['y']-e['y']; ds=nxt['signed_m']; turn=nxt['turn_rad']
            assert near(math.hypot(dx,dy),abs(ds)) and near(math.remainder(nxt['yaw']-e['yaw']-turn,2*math.pi),0)
            assert near(dx*math.cos(e['yaw'])+dy*math.sin(e['yaw']),ds),(k,v,'signed displacement')
            if not n['ok']: assert ds==turn==0 and nxt['state']=='stopped'
            control=[ds,turn]

            # Reconcile every actual interval with the then-issued first Path leg.
            # The recorded controller clips turns to 0.12 rad and translation to 0.06 m.
            source=('forward' if ds>1e-8 else 'reverse' if ds< -1e-8 else
                    'pivot' if abs(turn)>1e-8 else 'arrival' if nxt['state']=='reached' else 'refusal')
            expected_word={'forward':'F','reverse':'R','pivot':'+' if turn>0 else '-','arrival':'','refusal':''}
            assert a['word'][:1]==expected_word[source],(k,v,'first command')
            sources[source].append(v)
            if count==1:
                assert near(ds,0) and near(turn,0) and source=='arrival'
            elif count>1:
                da=math.remainder(path[1][2]-start[2],2*math.pi)
                length=math.dist(path[1][:2],start[:2])
                assert near(turn,max(-.12,min(.12,da))) and near(abs(ds),min(.06,length)),(k,v,da,turn,ds,length)
        else:source=None
        arrival=e['state']=='reached'
        assert arrival==(n['execution']=='reached')
        fresh=bool(p['fresh'] and n['ok'])
        row=dict(v=v,t_s=(v-1)/10,pose=pose,cells=n['measured_cells'],area_m2=n['measured_m2'],control=control,
                 ok=n['ok'],status=n['status'],new_dispatch=fresh,target=n['target'],arrival=arrival,decision_id=n['decision_id'])
        assert near(row['area_m2'],row['cells']*.0016)
        frames.append(row)

        row.update(source_kind=source,word=n['word'],path_poses=count,path_m=n['path_m'],goal_type=n['goal_type'])
        # Raw numerical Path coordinates for evidence of first divergence; no future plan shown as travel.
        audit.append(dict(cloud_sha256=e['cloud_sha256'],ht_cdr=j['hashes']['ht'],odom_cdr=j['hashes']['odom'],
                         word=n['word'],path=path,dispatch=[fresh,n['decision_id'],n['target']]))
        if fresh or arrival or v in KEYS:
            events[str(v)]={**row,'entity_state':e['state'],'path_xyyaw':path,'cloud_sha256':e['cloud_sha256'],
                    'consumer_sha256':j['hashes'],'execution':n['execution'],'prior_checks':n['prior_checks'],
                    'swept_prior_cells':n['swept_prior_cells'],'executed_prior_cells':n['executed_prior_cells'],
                    'raw_target':n['target'],'source_to_readback_v':v+1 if v<N else None}
    assert sources==f['source_versions']
    cells=[i['cells'] for i in frames];assert cells==f['observations']['cell_counts']
    growth=max(v for v in range(2,N+1) if cells[v-1]>cells[v-2])
    assert all(a<=b for a,b in zip(cells,cells[1:]))
    cnt=sum(a+b for a,b in zip(cells,cells[1:]))
    controls=[i['control'] for i in frames[:-1]]
    refusals=[i['v'] for i in frames[:-1] if not i['ok']]
    arrivals=[i['v'] for i in frames if i['arrival']]
    launches=[i['v'] for i in frames if i['new_dispatch']]

    assert cnt==m['twice_cell_sum'] and not refusals and not f['checks']['denials']
    assert arrivals==m['arrival_versions']==f['wire']['arrivals'] and launches==m['new_dispatch_versions']
    assert [r+1 for r in sources['arrival']]==arrivals
    assert launches==[1]+arrivals
    metrics=dict(distance_m=math.fsum(abs(i[0]) for i in controls),reverse_m=math.fsum(max(-i[0],0) for i in controls),
            rotation_rad=math.fsum(abs(i[1]) for i in controls),refusals=len(refusals),arrival_versions=arrivals,last_growth_v=growth,
            integral_m2_s=cnt/12500,initial_m2=cells[0]/625,last_m2=cells[-1]/625,new_dispatch_versions=launches,
            first_crossing_report=m['first_crossing'],terminal_pose=frames[-1]['pose'],terminal_target=frames[-1]['target'],
            source_counts={key:len(ls) for key,ls in sources.items()},terminal_motion_issued=term['motion_issued'],
            uncompleted_dispatch_v=launches[-1],terminal_remaining_path_m=frames[-1]['path_m'],dispatches=[])
    for field in ('distance_m','reverse_m','rotation_rad','integral_m2_s','initial_m2','last_m2'):
        assert near(metrics[field],m[field])
    assert m['outcomes']=={'reached':len(arrivals),'censored':1}
    for v,end in zip(launches,arrivals+[N]):
        first=frames[v-1];segment=frames[v-1:end-1];arrived=frames[end-1]['arrival']
        assert all(i['decision_id']==first['decision_id'] and i['target']==first['target'] for i in segment)
        if arrived:assert samepose(first['target'],frames[end-1]['pose'])
        metrics['dispatches'].append(dict(source_v=v,arrival_v=end if arrived else None,through_v=end,target=first['target'],
            plan_m=first['path_m'],actual_distance_m=math.fsum(abs(i['control'][0]) for i in segment),
            actual_reverse_m=math.fsum(max(-i['control'][0],0) for i in segment),new_cells=frames[end-1]['cells']-first['cells']))
    host=dict(checked_at=h['checked_at'],supervisor_return_record_ns=ret['wall_ns'],delay_s=round(datetime.fromisoformat(h['checked_at']).timestamp()-ret['wall_ns']/1e9,3),
              checked_empty=True,lock_free_at_check=True,exact_unlock_time=None)
    return dict(frames=frames,metrics=metrics,events=events,source_versions=sources,host=host,
                hashes={**expected,'host_after':filehash(after),'returned':filehash(returned)},feedback_count=feedback),audit,c

def crosscheck_payload(z,other,name):
    # ZIP order and timestamps can differ. Compare the exact compressed member
    # bytes, falling back to comparison of both original payloads when needed.
    def member(f,info):
        f.fp.seek(info.header_offset)
        head=f.fp.read(30)
        assert head[:4]==b'PK\x03\x04'
        l,r=struct.unpack_from('<HH',head,26)
        assert f.fp.read(l).decode('ascii')==name
        f.fp.read(r)
        return f.fp.read(info.compress_size)
    a,b=z.getinfo(name),other.getinfo(name)
    assert a.file_size==b.file_size and a.CRC==b.CRC
    if a.compress_type!=b.compress_type or member(z,a)!=member(other,b):
        assert z.read(name)==other.read(name)
def raw_evidence(k,arm,idx):
    """Read every original consumer packet. Official receiver ZIP checked by SHA, both indexes joined above."""
    print(k,'checking all HT and odometry packets',flush=True)
    names=('h','ph','me','v','ob','hard','fresh','expired',*(f's{i}' for i in range(8)))
    stride=232388
    # World indices in this array decrease along each axis, like the HT message.
    seen=np.zeros((1024,1024),bool)

    cell_count=0
    with zipfile.ZipFile(R/k/'consumer_cdr.zip') as z, zipfile.ZipFile(R/k/'rejection_cdr.zip') as other:
        assert len(z.infolist())==len(other.infolist())==N*2 and set(z.namelist())==set(other.namelist())
        for row in arm['frames']:
            v=row['v']; ns=v*NS
            a=idx[str(ns)]; od=packet(z,a['/scout/odom']); b=packet(z,a['/scout/ht'])
            for topic in ('/scout/ht','/scout/odom'):crosscheck_payload(z,other,a[topic]['name'])
            assert stamp(b)==stamp(od)==ns and len(od)==724 and len(b)==3718472
            x,y,z0,qx,qy,qz,qw=struct.unpack_from('<7d',od,44)
            assert samepose(row['pose'],[x,y,2*math.atan2(qz,qw)])
            resolution,lx,ly,hx,hy=struct.unpack_from('<5d',b,20)
            assert near(resolution,.04) and near(lx,9.64) and near(ly,9.64)
            ax,ay=round(hx/.04),round(hy/.04)
            assert abs(ax*.04-x)<=.020001 and abs(ay*.04-y)<=.020001
            assert b[-4:]==bytes(4)
            p=100
            assert struct.unpack_from('<I',b,p)[0]==16
            p+=4
            for lab in names:
                n=struct.unpack_from('<I',b,p)[0];p+=4
                assert b[p:p+n]==lab.encode()+b'\x00'
                p=(p+n+3)//4*4
            def layer(i):
                pos=324+i*stride
                assert struct.unpack_from('<I',b,pos-4)[0]==241**2
                return np.frombuffer(b,dtype='<f4',count=241**2,offset=pos).reshape(241,241).T
            me=layer(2)>.5
            i=512-ax-120;j=512-ay-120
            win=seen[i:i+241,j:j+241]
            assert win.shape==(241,241)
            cell_count+=int(np.count_nonzero(me & ~win));win|=me
            assert cell_count==row['cells'],(k,v,'world union of me',cell_count,row['cells'])

    arm['raw']=dict(consumer_messages_hashed_and_decoded=2*N,rejection_payloads_compared=2*N,rejection_index_joined=2*N,cumulative_me_union_verified_versions=N)
    print(k,'raw HT/odom and cumulative me verified',flush=True)

def first_seq(x,y):
    return next((i for i,(u,v) in enumerate(zip(x,y),1) if u!=v),None)
def compare(arms,audits,a,b):
    x,y=arms[a]['frames'],arms[b]['frames']
    left,right=audits[a],audits[b]
    first={}
    for field in ('control','pose','cells','target','arrival','new_dispatch','ok','status'):
        first[field]=first_seq([i[field] for i in x],[i[field] for i in y])
    for field in ('cloud_sha256','ht_cdr','odom_cdr','word','path','dispatch'):
        first[field]=first_seq([i[field] for i in left],[i[field] for i in right])
    v=first['control']
    assert v and first['pose']==first['ht_cdr']==first['odom_cdr']==first['cloud_sha256']==v+1
    assert first['cells']>=v+1 and first['word']==first['path']<=v
    first['same_input_through_v']=v
    first['evidence']={}
    for j in sorted({first[f] for f in ('word','path','target','control','pose','cells')}):
        page={}
        for name,row,t in ((a,x[j-1],left[j-1]),(b,y[j-1],right[j-1])):
            page[name]={'pose':row['pose'],'control':row['control'],'target':row['target'],'cells':row['cells'],
                        'word':row['word'],'path_start':t['path'][:2],'path_end':t['path'][-1],
                        **{key:t[key] for key in ('ht_cdr','odom_cdr','cloud_sha256')}}
        first['evidence'][str(j)]=page
    return first
def main():
    assert __debug__ and len(os.listdir('/proc/self/task'))==1
    arms={};audits={};idx={}
    for name in ARM:
        arms[name],audits[name],idx[name]=base(name)
    pairs={a+'_vs_'+b:compare(arms,audits,a,b) for a,b in combinations(ARM,2)}
    print({k:{name:q[name] for name in ('word','path','control','pose','target','cells')} for k,q in pairs.items()},flush=True)
    for name in ARM: raw_evidence(name,arms[name],idx[name])
    out=dict(schema='indoor391_cross01_visual_v1',source_root=str(R),signed_pairs_sha256=PIN,
             single_arm_sources=['evidence/sim/cross_grid_01/{name}_review.json','evidence/exploration/cross_results_01/{name}.json'],
             scope=['Independent single-arm inputs only. No four-arm report or earlier Indoor run loaded.',
                 'Simulation t_s=(v-1)/10, original stamp v*100000000 ns. v391 terminal receipt, with a remaining published Path but no motion.',
                 'Arrival is the entity readback at v. Control [signed travel m, turn rad] is source v to receipt v+1. Arrival confirmation is charged at v-1.',
                 'All raw navigation statuses, actions and numerical Path endpoints checked on wire; first Path leg checked against actual travel and turn.',
                 'Cumulative world union of raw me, not current support. One 4 cm square contributes 0.0016 m². Area integral uses 0.1 s trapezoids.',
                 'Per-arm HT and odometry decoded at consumer, checked against independent receiver payloads and join hashes. Cloud comparison uses recorded digests only.',
                 'first_differences.path compares serialized Path coordinates decoded as x, y, yaw. target is the live target including yaw, even while in transit.',
                 'First crossing values are quoted from signed single-arm reports. No inference of physical safety or statistical replication.'],
             first_differences=pairs,arms=arms)
    target=HERE/'cross_data.json'
    target.write_text(json.dumps(out,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n',encoding='utf-8')
    print('Verified',target,target.stat().st_size,filehash(target),flush=True)
if __name__=='__main__':main()
