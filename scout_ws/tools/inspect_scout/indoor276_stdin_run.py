"""Reconcile the two released Indoor276 stdin01 runs from raw CDR and entity feedback.

Read only. No ROS, live planner, trial, or re-scoring. Run with python3 -B and single-threaded BLAS.
"""
from collections import Counter
from hashlib import sha256
from itertools import groupby
from math import sin, cos, pi, dist, fsum, degrees
from pathlib import Path
from zipfile import ZipFile
import numpy as np
from draw import WS,OUT,require
from door_run import aligned,digest
from indoor391_map import read_wire
from sensor_run import command
from tunnel120_run import grid
from tunnel193_run import BASE,PIN,NS,HASHES,hashfile,load,write,raw,measure,classify

NAME='indoor276_stdin01'
NAV=WS/'evidence/navigation'/NAME
BIND='9617dcf634d0e37ab125963dc8bbbcff4069e64a03ace9cc7a71559538faad0f'
REPORT='8b389aa52cc30c7a29762d47138c73592688a31ab574200769b000fc9dda0f55'
GOAL=[10.56,-2.88,3*pi/4]
ARMS=('direct_hybrid','full_grid')
N=301


def open_arm(key,ref,binding):
    p=BASE/f'indoor276_{key}_pair01'
    cp=BASE/(p.name+'_consumer')
    def doc(name):return load(p/(name+'.json'))
    before=load(NAV/(key+'_before.json'));after=load(NAV/(key+'_after.json'))
    reg=binding['case_bindings'][key];pr=doc('protocol');rel=doc('released');h=doc('history')
    res=doc('result');val=doc('validated');dual=doc('consumer_audit');sw=doc('sweep')
    require(before['binding']==after['binding']==BIND and before['arm']==after['arm']==key and
            before['runtime']['details']['foreground'] and pr['seal']==hashfile(p/'seal.json')==PIN and
            pr['resolved']==doc('seal')['cases']['indoor276/'+key] and pr['resolved']['params']==reg['parameters']
            and pr['mission_origin']==[0,0,0] and pr['goal']==GOAL and pr['case']=='indoor276' and pr['arm']==key
            and pr['domain']==77 and pr['consumer']==str(cp) and pr['limit']==16384 and pr['storage']==binding['storage']
            and doc('cmd')==reg['launch']==pr['resolved']['cmd']+['record:='+str(p/'audit.jsonl')],'registration')
    require(after['accepted'] and after['lock_released'] and after['host']['lock_released']
            and not after['host']['probe']['possible_simulator_owners'] and not after['post_sigint_reports']
            and rel['confirmed_pids']==after['launch']['confirmed_pids']==ref['children']
            and len(rel['confirmed_pids'])==5 and rel['GPU_use_released'] and not rel['owned_simulations_running']
            and not res['rc'] and set(res['max_publishers'].values())=={1} and val['success'] and val['within_limit']
            and after['verified']['confirmed'] and ref['confirmed'],'release')
    require(all(hashfile(Path(f))==v for f,v in ref['hashes'].items())
            and all(hashfile(p/f)==v for f,v in {**h['sha256'],**after['evidence']}.items())
            and hashfile(p/'trajectory.jsonl')==hashfile(p/'feedback/trajectory.jsonl')==dual['trajectory_sha256']
            ==sw['trajectory_sha256']==after['verified']['trajectory_sha'] and sw['ok']
            and hashfile(p/'feedback/gazebo_mesh.f64')==sw['mesh_sha256'],'source integrity')
    tr=load(p/'trajectory.jsonl');steps=load(p/'step_sha.jsonl');rec=[q['result'] for q in load(p/'receipts.jsonl')]
    log,=(p/'logs').glob('*/launch.log')
    lines=log.read_text().splitlines()
    stop,=[float(s.split()[0]) for s in lines if 'user interrupted with ctrl-c (SIGINT)' in s]
    clean=[s for s in lines if 'process has finished cleanly' in s]
    require(len(clean)==sum("sending signal 'SIGINT'" in s for s in lines)==5 and
            all(any('[pid '+str(pid)+']' in s for s in clean) for pid in rel['confirmed_pids'].values())
            and not any("sending signal 'SIGTERM'" in s or "sending signal 'SIGKILL'" in s for s in lines)
            and all(q['wall_ns']/1e9<=stop for q in tr),'clean process exit')
    obs=doc('rejection_cdr');cons=load(cp/'consumer_cdr.json');wire=doc('wire');idx=doc('wire_index')
    wc=doc('wire_check');side=doc('observations')
    require(len(tr)==len(steps)==N+1==sw['poses']==res['readbacks']==dual['readbacks'] and
            len(rec)==len(idx)==N==h['reports']==res['reports']==val['reports']==ref['reports']==dual['executed']
            and h['all_reports_replayable'] and not any(h[k] for k in ('conflicting_receipt_ns',
            'motion_without_matching_approval_ns','missing_observation_for_report_ns','missing_entity_for_report_ns'))
            and not (wire['dropped'] or wire['pair_errors'] or side['archive_loss'] or side['archive_paused'])
            and side['continuous_pairs']==N and side['unpaired']=={str((N+1)*NS):['/scout/odom']}
            and h['unacknowledged_entity_ns']==wire['incomplete']==[(N+1)*NS] and wc['all_executor_receipts_matched']
            and wc['matched_both']==N and hashfile(p/'wire.zip')==wire['sha256']==wc['wire_zip_sha256']
            and dual['complete'] and dual['matched_packets']==val['matched_packets']==2*N
            and dual['observer']['unpaired_readback_odom_only'] and not any(dual['timing_warnings'].values()),'coverage')
    for folder,stem,who,obj in ((p,'rejection_cdr','observer',obs),(cp,'consumer_cdr','planner',cons)):
        a=dual[who]
        require(hashfile(folder/(stem+'.zip'))==a['archive_sha256']==obj['sha256'] and
                hashfile(folder/(stem+'.json'))==a['index_sha256'] and N==a['pairs']==len(obj['frames'])==
                a['coverage_receipts_checked'] and not a['unexecuted_final_pair'],'dual archives')
    for i,(s,t) in enumerate(zip(steps,tr,strict=True)):
        require(s['stamp_ns']==t['stamp_ns']==(i+1)*NS and s['has_raw_pair']==(i<N) and
                s['cloud_sha256']==t['cloud_sha256'] and all(s['action'][k]==t[k] for k in
                ('nav_ack_ns','signed_m','source_plan_ns','source_version','turn_rad')),'step record')
    return p,cp,tr,rec,obs['frames'],cons['frames'],idx,sw,val


def inspect(key,ref,binding):
    p,cp,tr,rec,obs,cons,idx,sw,val=open_arm(key,ref,binding)
    seen=np.zeros((961,961),dtype=bool);o=480
    old=[];wp=0;frames=[];work=[];plans=[]
    with ZipFile(p/'wire.zip') as z,ZipFile(p/'rejection_cdr.zip') as a,ZipFile(cp/'consumer_cdr.zip') as b:
        require(len(z.namelist())==2*N+2 and len(a.namelist())==len(b.namelist())==2*N,'entry counts')
        for v,(t,u,r) in enumerate(zip(tr[:-1],tr[1:],rec,strict=True),1):
            ns=v*NS;row=idx[str(ns)];pose=t['odom_xyyaw'];after=u['odom_xyyaw'];d,w=u['signed_m'],u['turn_rad']
            tag=key+' v'+str(v)
            require(ns==t['stamp_ns']==r['stamp_ns']==r['plan_ns']==r['map_ns']==u['nav_ack_ns']==u['source_plan_ns']
                and u['source_version']==v==r['version'] and u['source_status']==r and r['ok']
                and r['requested_goal']==GOAL and r['search_profile']==key and aligned(pose,r['measured_pose'])
                and aligned(pose,[t['x'],t['y'],t['yaw']]) and aligned(after,[u['x'],u['y'],u['yaw']])
                and aligned(after,[pose[0]+d*cos(pose[2]),pose[1]+d*sin(pose[2]),pose[2]+w]) and not (d and w)
                and not any(r[k] for k in ('executed_unsupported_cells','executed_hard_cells','swept_unsupported_cells',
                      'swept_hard_cells','repair_attempts','repair_connections')),tag+' execution')
            status,text=read_wire(raw(z,row['navigation_status']),'navigation_status',ns)
            path=[[x,y,h] for x,y,_,h in read_wire(raw(z,row['path']),'path',ns)[0]]
            require(status==r and row['navigation_status']['matches_executor'] and
                    sha256(text.encode()).hexdigest()==row['navigation_status']['utf8_sha256'] and
                    len(path)==len(r['word'])+1==r['path_poses']==row['path']['poses'] and aligned(path[0],pose)
                    and aligned(path[-1],r['planned_end']) and abs(fsum(dist(x[:2],y[:2]) for x,y in
                    zip(path,path[1:]))-r['path_m'])<5.1e-6,tag+' Path')
            if path!=old or t['state']!='tracking':wp=int(len(path)>1)
            old=path;wp,ds,da=command(pose,path,wp)
            require(dist([ds,da],[d,w])<1.e-7,tag+' control from archived Path')
            pair=obs[str(ns)]
            for k in ('/scout/ht','/scout/odom'):
                other=cons[str(ns)][k];blob=raw(a,pair[k])
                require(blob==raw(b,other) and ns==other['stamp_ns'],tag+' CDR pair')
                if v==N:require(blob==z.read('last/'+pair[k]['name']),tag+' wire tail')
                if k.endswith('ht'):
                    page,(cx,cy)=grid(blob,ns,pose)
                    require(max(abs(cx),abs(cy))<=o-120,tag+' map extent')
                    seen[o+cx-120:o+cx+121,o+cy-120:o+cy+121]|=page['me']
                    require(int(np.count_nonzero(seen))==r['measured_cells'] and
                            abs(r['measured_m2']-.0016*r['measured_cells'])<1.e-8,tag+' measured union')
                else:
                    od=read_wire(blob,'odom',ns)[0]
                    require(aligned([*od['xyz'][:2],od['yaw']],pose),tag+' odometry')
            f=dict(v=v,stamp_ns=ns,pose=pose,after=after,z=t['z'],after_z=u['z'],command=[d,w],mode=classify(d,w),
                state=u['state'],ht=pair['/scout/ht']['sha256'],odom=pair['/scout/odom']['sha256'],cloud=t['cloud_sha256'],
                path=row['path']['sha256'],word=r['word'],goal=r.get('intermediate_target') or r.get('final_goal'),
                status=r['status'],path_poses=len(path),cells=r['measured_cells'],at_goal=r['at_final_goal'],
                reported_incoming_prior=r['executed_prior_cells'],reported_plan_prior=r['swept_prior_cells'],
                reported_plan_prior_gates=r['prior_gates'],**measure(pose))
            frames.append(f)
            q=r['action_work'];search=r.get('direct_search',{}).get('queries',[])
            require(0<=q['maintenance_fresh']<=q['maintenance']<=q['requests']<=q['limit']==16384 and
                    q['maintenance_fresh']<=q['fresh']<=q['requests'] and len(search)<=1,tag+' work')
            k=search[0] if search else {};direct=k.get('requests',0);decision=q['requests']-q['maintenance']
            if search:plans.append(dict(v=v,path=path,word=r['word'],status=r['status']))
            require(direct<=decision and (bool(search)==(r['status'] in ('verified_prefix','verified'))),tag+' search')
            work.append(dict(v=v,**q,decision=decision,decision_fresh=q['fresh']-q['maintenance_fresh'],
               direct_requests=direct,other_decision=decision-direct,pops=k.get('pops',0),checked=k.get('checked',0),
               outcome=k.get('status'),planner_ms=r['planner_ms'],query_wall_ms=k.get('wall_ms',0)))
    require(all(u['state']=='reached' and aligned(u['odom_xyyaw'],GOAL) and not(u['signed_m'] or u['turn_rad'])
                and u['source_status']['at_final_goal'] for u in tr[-2:]),'terminal')
    totals={k:sum(q[k] for q in work) for k in ('requests','maintenance','maintenance_fresh','fresh','decision',
             'decision_fresh','direct_requests','other_decision','pops','checked')}
    require(all(totals[k]==value['total'] for k,value in ref['search_work'].items())
          and totals['requests']==val['queries'] and totals['pops']==ref['recorded_expansions']
          and Counter(q['outcome'] for q in work if q['outcome'])==ref['queries_by_outcome']
          and Counter(f['status'] for f in frames)==ref['status']==val['status'],'signed work')
    dists=[dist(f['pose'][:2],f['after'][:2]) for f in frames]
    reverse=fsum(d for d,f in zip(dists,frames) if f['mode']=='reverse')
    turn=fsum(abs(f['command'][1]) for f in frames)
    require(abs(fsum(dists)-sw['distance_m'])<1.e-7 and abs(reverse-ref['reverse_m'])<1.e-7 and
            abs(turn-sw['absolute_turn_rad'])<1.e-7 and frames[-1]['cells']==ref['measured_cells'],'distance')
    metrics=dict(reports=N,readbacks=N+1,matched_packets=2*N,total=totals,planner_ms=fsum(q['planner_ms'] for q in work),
        query_wall_ms=fsum(q['query_wall_ms'] for q in work),peak=max(work,key=lambda q:q['requests']),
        status=ref['status'],outcomes=ref['queries_by_outcome'],end=tr[-1]['odom_xyyaw'],distance_m=fsum(dists),
        reverse_m=reverse,forward_m=fsum(dists)-reverse,turn_deg=degrees(turn),last_map_cells=frames[-1]['cells'],
        post_sigint_reports=0,clean_processes=5,terminal_odom_only=True)
    return dict(source=str(p),consumer=str(cp),metrics=metrics,work=work),frames,plans,seen


def run():
    require(hashfile(NAV/'registration.json')==BIND and hashfile(NAV/'results01.json')==REPORT,'reference hash')
    report=load(NAV/'results01.json');binding=load(NAV/'registration.json')['binding']
    require(binding['parent']==PIN and report['binding']==BIND and report['tool']==hashfile(NAV/'verify_outcomes.py')
            and report['review']==hashfile(NAV.parent/'indoor276_pair01/evaluate.py')==hashfile(NAV.parent/'long_pair01/evaluate.py')
            and hashfile(NAV/'reader_incident.md')=='62f1625d2effe4db53a0b604d8394a88e638db43a25ac71be809437d3cf5c177','readers')
    arms={}
    for i,k in enumerate(ARMS):
        arms[k],f,q,m=inspect(k,report['runs'][k],binding)
        if i==0:frames,plans,seen=f,q,m
        else:require(f==frames and plans==q and np.array_equal(seen,m),'different route or input, do not merge')
        print(k,arms[k]['metrics'],flush=True)
    a,b=[arms[k]['work'] for k in ARMS]
    events=[]
    for h,g in zip(a,b,strict=True):
        v=h['v'];delta=g['requests']-h['requests']
        require(h['maintenance']==g['maintenance'] and h['maintenance_fresh']==g['maintenance_fresh'] and
                delta==g['direct_requests']-h['direct_requests'] and h['other_decision']==g['other_decision'] and
                bool(h['direct_requests'])==bool(g['direct_requests'])==bool(delta)==(g['fresh']!=h['fresh']),'attribution')
        if delta:events.append(dict(v=v,hybrid=h['direct_requests'],grid=g['direct_requests'],delta=delta,
                fresh_delta=g['fresh']-h['fresh'],next_v=v+1,next_maintenance=a[v]['maintenance']))
    require([e['v'] for e in events]==[p['v'] for p in plans] and
            [e['next_v'] for e in events]==[r['v'] for r in a if r['maintenance']!=1],'all spikes')
    spans=[]
    for mode,group in groupby(frames,key=lambda f:f['mode']):
        rows=list(group);spans.append(dict(mode=mode,first=rows[0]['v'],last=rows[-1]['v'],start=rows[0]['pose'],end=rows[-1]['after']))
    exits={}
    for k in ('centre_m','body_m','envelope_m'):
        first=next(f['v'] for f in frames if f[k]>3+1.e-9)
        require(all(f[k]>3+1.e-9 for f in frames[first-1:]) and measure(frames[-1]['after'])[k]>3,'circle crossing')
        exits[k]=first
    last_prior={k:max(f['v'] for f in frames if f[k]) for k in ('reported_incoming_prior','reported_plan_prior','reported_plan_prior_gates')}
    x,y=np.nonzero(seen);lo,hi,bot,top=map(int,(x.min(),x.max(),y.min(),y.max()))
    chart=dict(resolution_m=.04,bounds=[lo-480,hi-480,bot-480,top-480],rows=[''.join(map(str,row)) for row in
            seen[lo:hi+1,bot:top+1].T[::-1].astype('uint8')])
    out=dict(case=NAME,goal=GOAL,registration=BIND,seal=PIN,arms=arms,source_sha256=HASHES,
        frames=frames,plans=plans,events=events,spans=spans,exits=exits,last_prior=last_prior,me_union=chart,
        scope='One simulated mission per method with the same fixed goal. Shared rows require exact equality of entity poses, '
              'commands, HT, odometry and local Path hashes, status categories and cloud digests. Per-arm status CDR checked '
              'against its own receipt. No point cloud decoding. World cells are the cumulative union of me through v301, '
              'not a traversability map. Prior counts come from receipts. v302 is readback and observed odometry only. '
              'The independent reader path incident was corrected offline. Neither stopped baseline nor rejected repair enters this report.')
    write(OUT/(NAME+'.json'),out)
    print('map',chart['bounds'],'exits',exits,'last prior',last_prior,'events',events,flush=True)
    return out


if __name__=='__main__':run()
