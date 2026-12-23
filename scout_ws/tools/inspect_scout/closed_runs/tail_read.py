#!/usr/bin/env python3
"""Signed Tunnel tail01 only. CPU-only offline raw-CDR and entity reader.
Run with taskset -c 8 ionice -c 3 nice -n 19 python3 -B tail_read.py
No navigation code, alternate commands, extrapolation, or live topics.
"""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key] = '1'
import hashlib,json,math,struct,zipfile
from datetime import datetime
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parents[3]/'evidence/visual/tail_three_prep'
HERE.mkdir(parents=True,exist_ok=True)
S = HERE.parents[1]/'sim/tail_01'
E = HERE.parents[1]/'exploration/tail_results_01'
R = Path('/mnt/data/scout_research_20261219/sim77/tunnel120_tail01')
N,NS = 1201,100000000
ARM = ('strict','guarded','local_only')
PIN = dict(zip((*ARM,'three'),(
    '498c209248ae84c9c4346623b910b383dea4572c8b54ecb5abad2a56dc901f86',
    '71bb55671b33f4c38667c5a68933a108e59dfa89dc3c91f5245e95a33eeda590',
    '8c33950a705597153866ffb4018de2be880f8a5da7007dfa9ce785b296f09c5a',
    'c4974dd3c760f6bcb0ce843c4662a38693bb27379d715c5cb069d3d25765e43d')))
KEYS = (1,198,199,307,475,489,490,501,502,503,504,505,506,507,514,515,516,517,1200,1201)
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
def joint(k):
    x=S/(k+'_review.json'); y=E/(k+'.json')
    assert filehash(x)==filehash(y)==PIN[k]
    a=read(x);assert a['scored'] and a['arm']==k
    return a['frozen_report']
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
                msgs[t][v]=path_info(b,v in (475,502,506,515,516))
            else:
                q=txt(b); assert q['version']==v and q['stamp_ns']==q['plan_ns']==sn
                msgs[t][v]=q
    assert feedback==rows(d/'feedback/published_feedback.jsonl')
    assert all(len(z)==N for z in msgs.values())
    return msgs,len(feedback)
def base(k,report):
    print(k,'originals and wire',flush=True)
    d=R/k;f=joint(k);assert f==report and f['primary_eligible'] and not f['problems']
    after=S/('relay_'+k+'_after.json'); returned=S/(k+'_returned.json')
    h=read(after);ret=read(returned)
    assert h['host_empty'] and h['lock_free'] and not h['issues'] and not h['live_or_reused'] and len(h['started'])==7 and ret['rc']==0
    assert h['result']['terminal_verified'] and h['result']['entity_frames_at_stop']==N
    seal=read(d/'feedback/seal.json')
    assert seal['complete'] and seal['consumer']['files']==f['consumer_archive']['files']
    expected={**h['files'],**seal['files'],**seal['consumer']['files']}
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
    frames=[]; events={}; checks={}; reviews={i['source']:i for i in f['relay']['in_flight']['reviews']}
    audit=[];cutv=[];raw={}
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
        for topic in ('ht','odom'):
            key='/scout/'+topic; m=c[t][key]; m2=r[t][key]
            assert m['stamp_ns']==m2['stamp_ns']==ns
            assert m['sha256']==m2['sha256']==j['hashes'][topic] and m['bytes']==m2['bytes']
        control=None
        if v<N:
            nxt=tr[v]
            assert nxt['source_version']==v and nxt['source_plan_ns']==nxt['nav_ack_ns']==ns and nxt['source_status']==n
            dx,dy=nxt['x']-e['x'],nxt['y']-e['y']; ds=nxt['signed_m']; turn=nxt['turn_rad']
            assert near(math.hypot(dx,dy),abs(ds)) and near(math.remainder(nxt['yaw']-e['yaw']-turn,2*math.pi),0)
            assert near(dx*math.cos(e['yaw'])+dy*math.sin(e['yaw']),ds),(k,v,'signed displacement')
            if not n['ok']: assert ds==turn==0 and nxt['state']=='stopped'
            control=[ds,turn]
        arrival=e['state']=='reached'
        assert arrival==(n['execution']=='reached')
        fresh=bool(p['fresh'] and n['ok'])
        row=dict(v=v,t_s=(v-1)/10,pose=pose,cells=n['measured_cells'],area_m2=n['measured_m2'],control=control,
                 ok=n['ok'],status=n['status'],new_dispatch=fresh,target=n['target'],arrival=arrival,decision_id=n['decision_id'])
        assert near(row['area_m2'],row['cells']*.0016)
        frames.append(row)
        audit.append((e['cloud_sha256'],j['hashes']['ht'],j['hashes']['odom'],a['word'],(fresh,n['decision_id'],n['target'])))
        info=q['tail_review']
        if info:
            rev=reviews[v]
            assert info['head_reason']==rev['head_reason'] and info['tail_reason']==rev['tail_reason']
            assert info['direct_stop_return']==rev['direct_stop_return'] and info['hold_decision']==rev['same_state_keep']
            assert control==rev['actual_control'] and rev['actual_readback']==v+1
            checks[v]={s:info.get(s) for s in ('start_version','head_reason','tail_reason','hold_decision','holding_after','direct_stop_return','withdrawn')}
            checks[v]['missing_keys']=info.get('pure_missing_keys')
        if v in KEYS:
            events[str(v)]={**row,'source_to_readback_v':v+1 if v<N else None,'entity_state':e['state'],'execution':n['execution'],
                            'revoked':n.get('relay_revoked'),'gate_events':n.get('relay_gate_events'),'path_poses':count,'path_m':n['path_m'],
                            'word':a['word'],'path_xyyaw':path,'study':checks.get(v),'cloud_sha256':e['cloud_sha256'],'consumer_sha256':j['hashes']}
    assert len(checks)==len(reviews)
    cells=[i['cells'] for i in frames];assert cells==f['observations']['cell_counts']
    growth=max(v for v in range(2,N+1) if cells[v-1]>cells[v-2])
    assert all(a<=b for a,b in zip(cells,cells[1:]))
    cnt=sum(a+b for a,b in zip(cells,cells[1:]))
    controls=[i['control'] for i in frames[:-1]]
    refusals=[i['v'] for i in frames[:-1] if not i['ok']]
    arrivals=[i['v'] for i in frames if i['arrival']]
    launches=[i['v'] for i in frames if i['new_dispatch']]
    m=f['metrics']
    assert cnt==m['twice_cell_sum'] and [i['version'] for i in f['denials']]==refusals
    assert arrivals==m['arrival_versions']==f['wire']['arrivals'] and launches==m['new_dispatch_versions']
    assert refusals==list(range(refusals[0],N)) and not f['relay']['cuts']
    metrics=dict(distance_m=math.fsum(abs(i[0]) for i in controls),reverse_m=math.fsum(max(-i[0],0) for i in controls),
                 rotation_rad=math.fsum(abs(i[1]) for i in controls),refusals=len(refusals),arrival_versions=arrivals,last_growth_v=growth,
                 integral_m2_s=cnt/12500,last_m2=cells[-1]/625,new_dispatch_versions=launches,first_refusal_v=refusals[0],
                 first_stationary_after_refusal_v=refusals[0]+1,refusal_end_v=N-1,plateau_s=(N-growth)/10,first_crossing_report=m['first_crossing'],
                 relay_cuts_reached=len(f['relay']['cuts']),reviews=len(checks),strong_checks=sum(i['direct_stop_return'] is not None for i in checks.values()),
                 strong_pass=sum(i['direct_stop_return'] is True for i in checks.values()),relay_segments=[])
    for name in ('distance_m','reverse_m','rotation_rad','integral_m2_s','last_m2'):assert near(metrics[name],m[name])
    assert metrics['strong_checks']==f['relay']['in_flight']['strong_checked'] and metrics['strong_pass']==f['relay']['in_flight']['strong_passed']
    for s in f['relay']['selections']:
        v=s['version']; i=frames[v-1]; vv=next(t for t in range(v+1,N) if frames[t-1]['decision_id']!=i['decision_id'])
        block=frames[v-1:vv-1]; length=math.fsum(abs(r['control'][0]) for r in block)
        assert len(block)==s['actual_intervals'] and near(length,s['actual_distance_m']) and not s['reached']
        metrics['relay_segments'].append(dict(source=v,target=i['target'],withdrawn_v=vv,actual_intervals=len(block),distance_m=length,termination=s['termination']))
    host=dict(checked_at=h['checked_at'],supervisor_return_record_ns=ret['wall_ns'],delay_s=round(datetime.fromisoformat(h['checked_at']).timestamp()-ret['wall_ns']/1e9,3),
              checked_empty=True,lock_free_at_check=True,exact_unlock_time=None)
    return dict(frames=frames,metrics=metrics,events=events,reviews=checks,host=host,
                hashes={**expected,'host_after':filehash(after),'returned':filehash(returned)},feedback_count=feedback),audit,c

def raw_evidence(k,arm,idx):
    """Read every original consumer packet. Official receiver ZIP checked by SHA, both indexes joined above."""
    print(k,'checking all HT and odometry packets',flush=True)
    names=('h','ph','me','v','ob','hard','fresh','expired',*(f's{i}' for i in range(8)))
    stride=232388
    # World indices in this array decrease along each axis, like the HT message.
    seen=np.zeros((1024,1024),bool)
    cell_count=0; key_windows={}; last_row_before=[None]*19
    row_hist=[]; key_no_score=[]; sampled=[]
    with zipfile.ZipFile(R/k/'consumer_cdr.zip') as z:
        assert len(z.infolist())==N*2
        for row in arm['frames']:
            v=row['v']; ns=v*NS
            a=idx[str(ns)]; od=packet(z,a['/scout/odom']); b=packet(z,a['/scout/ht'])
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
            if v>=501 or v==330:
                def probe(xx,yy):
                    ii=ax+120-xx;jj=ay+120-yy
                    if not (0<=ii<241 and 0<=jj<241):return None
                    return {names[s]:bool(layer(s)[ii,jj]>.5) for s in range(1,8)}
                read=probe(-107,-24)
                xrow=[probe(-93,y) for y in range(-33,-14)]
                if v==330:
                    assert all(c and c['me'] for c in xrow)
                if v>=502 and read and not (read['v'] and read['ph'] and not read['ob']):key_no_score.append(v)
                if v>=516 and k!='strict':
                    assert all(c and not c['me'] for c in xrow)
                    row_hist.append(v)
                if v in (330,501,502,504,506,507,514,515,516,517,1201):
                    key_windows[str(v)]=dict(ht_center_grid_xy=[ax,ay],read_x_minus107_y_minus24=read,
                        x_minus93_y_minus33_to_minus15={mask:sum(bool(a and a[mask]) for a in xrow) for mask in names[1:8]},
                        x_minus93_in_window=sum(a is not None for a in xrow),first_cell=xrow[0])
    assert key_windows['501']['read_x_minus107_y_minus24'] is None
    first=key_windows['502']['read_x_minus107_y_minus24']
    assert first['me'] and first['ph'] and not first['v'] and not first['ob']
    assert key_windows['504']['read_x_minus107_y_minus24']['fresh']
    if k!='strict':
        assert key_windows['515']['x_minus93_in_window']==0 and key_windows['516']['x_minus93_in_window']==19
        assert not any(key_windows['516']['x_minus93_y_minus33_to_minus15'].values())
        assert key_no_score==list(range(502,N+1))
    arm['raw']={'samples':key_windows,'consumer_messages_hashed_and_decoded':2*N,'rejection_index_joined':2*N,
                'cumulative_me_union_verified_versions':N,'v502_onward_no_score_frames_at_first_key':len(key_no_score),
                'v516_onward_frames_x_minus93_in_window_without_me_for_all_19':len(row_hist)}
    print(k,'all clocks, poses and counts matched',flush=True)

def compare(arms,audits,k1,k2):
    aa=arms[k1]['frames'];bb=arms[k2]['frames'];a=audits[k1];b=audits[k2]
    def first(x,y):return next((i for i,(p,q) in enumerate(zip(x,y),1) if p!=q),None)
    result={}
    for f in ('control','pose','cells','target','ok','new_dispatch','status'):
        result[f]=first([x[f] for x in aa],[x[f] for x in bb])
    for i,f in enumerate(('cloud_sha256','ht_cdr','odom_cdr','word','dispatch')):
        result[f]=first([x[i] for x in a],[x[i] for x in b])
    result['different_control_intervals']=[i+1 for i,(x,y) in enumerate(zip(aa,bb)) if x['control']!=y['control']]
    assert result['cells'] is None
    if k1=='strict':
        assert result['dispatch']==result['target']==result['word']==502
        assert result['control']==506 and result['different_control_intervals']==list(range(506,516))
        assert all(result[f]==507 for f in ('pose','cloud_sha256','ht_cdr','odom_cdr'))
    else:assert all(t is None or t==[] for t in result.values()),result
    return result

def main():
    assert __debug__ and len(os.listdir('/proc/self/task'))==1
    q=joint('three')
    assert q['primary_complete'] and q['primary_order_confirmed'] and q['primary_order']==list(ARM) and not q['missing']
    arms={}; audits={};indices={}
    for k in ARM: arms[k],audits[k],indices[k]=base(k,q['arms'][k])
    pairs={a+'_vs_'+b:compare(arms,audits,a,b) for a,b in [('strict','guarded'),('strict','local_only'),('guarded','local_only')]}
    for k in ARM:
        a=arms[k]
        assert a['metrics']['arrival_versions']==[22,63,86,150,254,368,475]
        assert a['metrics']['last_growth_v']==307
        assert a['events']['502']['study']['tail_reason']=='tail_no_score'
        if k=='strict':
            assert a['events']['506']['study']['tail_reason']=='tail_no_score'
        else:
            assert a['events']['516']['study']['head_reason']=='remaining_route_invalid'
            assert a['events']['516']['study']['tail_reason']=='tail_unknown'
            assert a['events']['516']['study']['direct_stop_return'] is None
            assert all(a['reviews'][v]['direct_stop_return'] is True for v in range(502,516))
    detail=E/'guarded_detail_01.json'
    assert filehash(detail)=='8db40cb712b0f08f5331861f507439039028f4050a5abf256354f853e58c5c5c'
    ref=read(detail);assert ref['approval']==PIN['guarded']
    issue=ref['withdrawals'][0]
    assert issue['source']==516
    head=issue['head']; tail=issue['tail']
    support=[e['xy'] for e in head['support_exceptions']]
    assert support==[[-93,y] for y in range(-33,-14)] and tail['first']['key']==support[0]
    narrow=dict(source='evidence/exploration/tail_results_01/guarded_detail_01.json',sha256=filehash(detail),
            scope='Postflight guarded path geometry, not an execution or alternative plan. Original HT masks independently checked for both newer arms.',
            head={k:head[k] for k in ('body','direct','not_direct','unique_gate_keys','gate_reasons','support_exceptions')},
            tail={k:tail[k] for k in ('first','unique_gate_keys','gate_reasons')})
    for k in ARM:raw_evidence(k,arms[k],indices[k])
    d=dict(schema='tunnel120_tail01_visual_v1',source_root=str(R),joint_sha256=PIN['three'],signed_pairs_sha256=PIN,
           signed_sources=['evidence/sim/tail_01/{name}_review.json','evidence/exploration/tail_results_01/{name}.json'],
           scope=['Single matched Tunnel scene per arm. Simulation time from first observation, t=(v-1)/10.',
                  'Pose and arrival at v are entity feedback. Control at v is actual signed travel and yaw change on v -> v+1. No final control.',
                  'Area is the cumulative union of raw me in world coordinates, not current valid support. Trapezoidal integration, 0.1 s intervals.',
                  'The HT and odometry CDR payloads are decoded from each consumer archive. Independent receiver archive SHA and per-packet index compared.',
                  'Cloud comparisons use trajectory digests only. First crossing times are quoted from the signed report.',
                  'Raw Path at selected source stamps is the current issued segment, never the unsent tail. A revoked dispatch is distinct from a refusal.',
                  'All host checks sampled after return. Exact unlock time unknown. No inference about occupancy during gaps.'],
           first_differences=pairs,arms=arms,guarded_detail_reference=narrow)
    target=HERE/'tail_data.json'
    target.write_text(json.dumps(d,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n',encoding='utf-8')
    print('Verified:',target,target.stat().st_size,filehash(target),flush=True)
    print(pairs,flush=True)
if __name__=='__main__':main()
