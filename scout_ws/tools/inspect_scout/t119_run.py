"""Read and verify the four Indoor/t119 first01 archives, no ROS or planning.

Only the current, hash-matched geometry functions and the independent recorded
Path follower are used. Never resume a cumulative check after a missing map.
"""
from collections import Counter
from hashlib import sha256
from itertools import combinations
from math import dist, fsum, hypot, isfinite
from pathlib import Path
from zipfile import ZipFile
import json
import sys
import numpy as np
from draw import WS, require
from door_hubs import grid
from door_run import digest, aligned
from indoor391_map import read_wire
from sensor_run import command

BASE=Path('/mnt/data/scout_research_20261219/sim77_four')
NAV=WS/'evidence/navigation/first01'
PACK=NAV.parent/'four77'
SENS=WS/'evidence/perception/t119_first01/windows_blind.json'
SEAL='9c82c02019bfe6523ad79db86a8c74ae61fce9b264161f59742daa6e286ada91'
ARMS=('baseline','repair','full_grid','direct_hybrid')
D=ARMS[-1]
SOURCES={}
NS=100_000_000
GOAL=[3.2,0.,0.]
LIMIT=16384


def hashfile(p):
    key=str(p.relative_to(WS) if p.is_relative_to(WS) else p)
    if key not in SOURCES: SOURCES[key]=digest(p)
    return SOURCES[key]


def load(p):
    hashfile(p)
    with p.open() as stream:
        return [json.loads(line) for line in stream] if p.suffix=='.jsonl' else json.load(stream)


def routines():
    require(hashfile(PACK/'seal.json')==SEAL,'four77 seal')
    seal=load(PACK/'seal.json')
    for file in ('motion.py','lattice.py'):
        key='scout_navigation/lib/python3.10/site-packages/scout_navigation/'+file
        require(hashfile(WS/'src/scout_navigation/scout_navigation'/file)==seal['installed'][key],
                'review current geometry before reuse')
    sys.path.insert(0,str(WS/'src/scout_navigation'))
    from scout_navigation.motion import geometry, advance, centre
    sys.path.pop(0)
    return geometry,advance,centre


def inside(x,y):
    return (4*abs(x)+2)**2+(4*abs(y)+2)**2<=300**2


def local(a,c,x,y):
    i,j=c[0]-x,c[1]-y
    require(0<=i<241 and 0<=j<241,'read outside current HT')
    return i,j


def window(pair,xy):
    a,c=pair
    i,j=local(a,c,*xy)
    require(min(i,j)>=25 and max(i,j)<=215,'incomplete 51x51')
    sl=np.s_[i-25:i+26,j-25:j+26]
    flags=['me','fresh','v','ph','expired','hard','ob']
    counts={k:int(a[k][sl].sum()) for k in flags}
    center={k:bool(a[k][i,j]) for k in flags}
    scores=[float(a['s'+str(k)][i,j]) for k in range(8)]
    ok=center['ph'] and center['v'] and not center['ob']
    require(all(isfinite(z)==ok for z in scores),'score mask')
    expired=[[xy[0]+25-int(u),xy[1]+25-int(v)] for u,v in np.argwhere(a['expired'][sl])]
    # World x increases rightwards. Row zero is the highest world y.
    code=(a['me'][sl]+a['fresh'][sl]+3*a['expired'][sl]).astype('uint8')[::-1].T
    require(counts['hard']==counts['ob']==0 and counts['me']+counts['expired']==2601
            and (code>=1).all() and (code<=3).all(),'show all and only observed classes')
    return dict(world_cell=xy,xy_m=[x*.04 for x in xy],native_ij=[i,j],prior=inside(*xy),
                center=center,counts=counts,expired_xy=expired,scores=scores if ok else None,
                raster=[''.join(map(str,row)) for row in code])


def verify_old_path(raw_path,pose,pair,history,geom):
    """Recompute the first unsupported step using only the current grid and earlier vetoes."""
    geometry,advance,centre=geom
    p=(*pose,0)
    a,c=pair
    wp=1
    steps=[]
    for j in range(1,256):
        wp,d,w=command(p[:3],raw_path,wp)
        if not (d or w): return dict(complete=True,steps=steps)
        q=advance(p,(d,w))
        body,gates=geometry((0.,0.),p,(d,w))
        body|={key[:2] for key in gates}|{centre(key) for key in gates}
        num_prior=0
        for x,y in body:
            ij=local(a,c,x,y)
            require(not history['veto'][x+128,y+128] and not a['ob'][ij], 'old path veto')
            if not a['me'][ij]:
                require(inside(x,y),'old path outside support')
                num_prior+=1
        readers=[];missing=[]
        for key in sorted(gates):
            x,y,k,cut=key
            ij=local(a,c,x,y)
            score=a['s'+str(k)][ij]
            require(history['low'][x+128,y+128,k]>=cut/100,'prior low veto')
            prior=inside(x,y) and inside(*centre(key))
            val=float(score) if a['v'][ij] and a['ph'][ij] and not a['ob'][ij] else None
            if val is not None: require(val>=cut/100,'low directional score')
            elif not prior: missing.append(list(key))
            readers.append(dict(key=key,score=val,prior_eligible=prior))
        steps.append(dict(j=j,pose=p[:3],target=q[:3],command=[d,w],cells=len(body),prior=num_prior,
                          readers=readers,missing=missing))
        if missing: return dict(complete=False,steps=steps)
        p=q
    raise ValueError('controller did not terminate')


def history_update(history,a,c,v):
    sl=np.s_[c[0]-240+128:c[0]+129,c[1]-240+128:c[1]+129]
    def flip(k): return a[k][::-1,::-1].astype(bool)
    history['hard'][sl]|=flip('hard')
    history['veto'][sl]&=~flip('fresh')
    history['veto'][sl]|=flip('ob')|history['hard'][sl]
    history['latest'][sl][flip('fresh')]=v
    for k in range(8):
        z=history['low'][sl[0],sl[1],k]
        np.fmin(z,a['s'+str(k)][::-1,::-1],out=z)


def movement(pair,pose,d,history):
    # For these zero-yaw straight motions the .485 m × .370 m half envelope
    # intersects 26 × 19 closed cells on a 4 cm grid, including both ends.
    x=round(pose[0]/.04)
    require(d>0 and abs(d-.04)<1.e-8 and abs(pose[0]-.04*x)<1.e-8 and pose[1:]==[0.,0.],
            'straight one-cell step prerequisite')
    a,c=pair
    prior=expired=0
    for i in range(x-12,x+14):
        for j in range(-9,10):
            ij=local(a,c,i,j)
            require(not a['ob'][ij] and
                    (history is None or not history['veto'][i+128,j+128]),'vetoed movement')
            if not a['me'][ij]:
                require(inside(i,j),'unmeasured step outside prior')
                prior+=1
                expired+=int(a['expired'][ij])
    return dict(required=494,measured=494-prior,prior=prior,expired_in_prior=expired,
                historical_veto_check=history is not None)


def event(arm,v,before,now,old_path,pose,ref,per,history,geom):
    raw=verify_old_path(old_path,pose,now,history,geom)
    last=raw['steps'][-1]
    old=ref['old_suffix']
    verdict=old['verdict']
    require(not raw['complete'] and last['j']==old['first_failure']==per['suffix']['first_failure']
            and len(last['missing'])==1 and last['missing'][0][:3]==verdict['key']
            and verdict['reason']=='no_score' and not old['front_in_prior'] and
            aligned(last['pose'],old['pose']) and aligned(last['target'],old['target']) and
            last['cells']==verdict['required'] and last['prior']==verdict['prior_cells']
            and not (verdict['unsupported'] or verdict['veto']),'old Path vs audit '+arm+' '+str(v))
    key=last['missing'][0];xy=key[:2]
    prev=window(before,xy);cur=window(now,xy)
    require(prev['counts']['me']==2601 and cur['counts']['me']==2600 and
            prev['scores']==old['old']['values'] and cur['scores'] is None and
            cur['center']['me'] and not cur['center']['expired'] and not cur['prior'] and
            len(cur['expired_xy'])==1,'expired neighbour only')
    lost=cur['expired_xy'][0]
    fresh=int(history['latest'][lost[0]+128,lost[1]+128])
    source=per['transition']['lost']
    require(len(source)==1 and source[0]['cell']==lost and source[0]['latest_fresh']==fresh and
            v-fresh==23 and per['after']['reader']==key and per['before']['score']==prev['scores'][key[2]]
            and per['after']['score'] is None and per['before']['far']==per['after']['far']==0 and
            all(z==cur['counts'][k] for k,z in per['after']['counts'].items()),'independent window report')
    return dict(v=v,actual_pose=pose,old_path_source_version=v-1,old_path_check=raw,reader=key,
                before=prev,now=cur,expired_last_fresh_v=fresh,expired_age_s=(v-fresh)/10,
                anchor_far_corner_m=hypot(*(abs(x*.04)+.02 for x in xy)))


def read_arm(arm,official,refs,per,release,geom):
    folder=BASE/f't119_{arm}_first01'
    def get(name):return load(folder/name)
    prot=get('protocol.json'); hist=get('history.json'); obs=get('observations.json')
    re=get('released.json');result=get('result.json');sw=get('sweep.json')
    require(hashfile(folder/'seal.json')==SEAL==prot['seal'] and prot['domain']==77 and
            prot['goal']==GOAL and prot['mission_origin']==[0.,0.,0.] and prot['case']=='t119'
            and prot['resolved']==load(PACK/'seal.json')['cases']['t119/'+arm] and
            get('cmd.json')==prot['resolved']['cmd']+['record:='+str(folder/'audit.jsonl')]
            and re['GPU_use_released'] and re['owned_simulations_running']==0 and
            re['confirmed_pids']==release['confirmed_pids'] and len(re['confirmed_pids'])==5 and
            result['rc']==0 and result['reason']=='eight consecutive rejected decisions' and
            all(x==1 for x in result['max_publishers'].values()),'sealed experiment')
    require(all(hashfile(folder/k)==v for k,v in hist['sha256'].items()) and
            hashfile(folder/'feedback/trajectory.jsonl')==sw['trajectory_sha256']==hashfile(folder/'trajectory.jsonl')
            and sw['ok'] and hashfile(folder/'feedback/gazebo_mesh.f64')==sw['mesh_sha256'],'ledger hash')
    traj=get('trajectory.jsonl'); rec=[r['result'] for r in get('receipts.jsonl')]
    n=len(rec); index=get('wire_index.json'); wire=get('wire.json'); review=get('wire_check.json')
    meta=get('rejection_cdr.json')
    summary={q['stamp_ns']:q for q in get('audit.jsonl') if q['topic']=='ht'}
    bad=[] if arm!=D else [13]
    require(n+1==len(traj)==sw['poses']==result['readbacks'] and n==hist['reports']==result['reports']
            and not hist['motion_without_matching_approval_ns'] and not hist['conflicting_receipt_ns'] and
            hist['missing_observation_for_report_ns']==[v*NS for v in bad] and
            hist['unacknowledged_entity_ns']==[(n+1)*NS] and
            obs['paired_frames']==meta['total_pairs']==len(meta['frames'])==n-len(bad)
            and obs['continuous_pairs']==meta['count']==(12 if bad else n)
            and hashfile(folder/'wire.zip')==wire['sha256']==review['wire_zip_sha256']
            and hashfile(folder/'rejection_cdr.zip')==meta['sha256'] and
            n==review['matched_both']==len(index) and review['all_executor_receipts_matched']
            and not (review['conflicts'] or wire['dropped'] or wire['pair_errors'])
            and wire['incomplete']==[i*NS for i in bad+[n+1]],'message extent')
    if bad:
        require(not (folder/'validated.json').exists() and not official['accepted'] and
                official['missing']==bad and not hist['all_reports_replayable'],'missing archive')
    else:
        val=get('validated.json')
        require(not val['success'] and val['within_limit'] and val['reports']==n and
                hist['all_reports_replayable'] and not official['success'] and
                per['archive']==meta['sha256'] and per['wire']==wire['sha256'],'validated arm')
    frames=[];events=[];old_path=[];prev=None; wp=0
    history={k:np.zeros((320,256),dtype=bool) for k in ('veto','hard')}
    history['low']=np.ones((320,256,8),dtype=np.float32)
    history['latest']=np.zeros((320,256),dtype=np.int16)
    with ZipFile(folder/'wire.zip') as z, ZipFile(folder/'rejection_cdr.zip') as maps:
        require(len(maps.namelist())==2*(n-len(bad)) and len(z.namelist())==2*n+2,'zip members')
        for v,(t,b,r) in enumerate(zip(traj[:-1],traj[1:],rec,strict=True),1):
            ns=NS*v;pose=t['odom_xyyaw'];after=b['odom_xyyaw'];d,w=b['signed_m'],b['turn_rad']
            work=r['action_work']
            require(ns==t['stamp_ns']==b['nav_ack_ns']==b['source_plan_ns']==r['plan_ns']==r['map_ns']
                    ==r['stamp_ns'] and b['stamp_ns']==ns+NS and b['source_version']==r['version']==v
                    and b['source_status']==r and r['search_profile']==arm and r['requested_goal']==GOAL and
                    aligned(pose,r['measured_pose']) and aligned(pose,[t['x'],t['y'],t['yaw']]) and
                    aligned(after,[b['x'],b['y'],b['yaw']]) and pose[1:]==after[1:]==[0.,0.]
                    and abs(pose[0]+d-after[0])<1e-8 and w==0 and not r.get('at_final_goal') and
                    work['requests']<=work['limit']==LIMIT and r['ok']==bool(d) and
                    (abs(d-.04)<1e-8 if r['ok'] else (r['status']=='work_budget' and work['requests']==LIMIT)),
                    f'{arm} v{v} timing / approval / execution')
            ix=index[str(ns)]
            decoded={}
            for k in ('navigation_status','path'):
                raw=z.read(ix[k]['name'])
                require(sha256(raw).hexdigest()==ix[k]['sha256'],'wire sha')
                decoded[k],s=read_wire(raw,k,ns)
                if k=='navigation_status':
                    require(decoded[k]==r and ix[k]['matches_executor'] and
                            sha256(s.encode()).hexdigest()==ix[k]['utf8_sha256'],'wire vs executor')
            path=[[x,y,a] for x,y,z0,a in decoded['path']]
            require(bool(path)==r['ok'] and len(path)==r['path_poses']==ix['path']['poses'] and
                    (not path or (aligned(path[0],pose) and aligned(path[-1],r['planned_end']) and
                     abs(fsum(dist(u[:2],t0[:2]) for u,t0 in zip(path,path[1:]))-r['path_m'])<5.1e-6)),
                    'published path')
            if path!=old_path:wp=int(len(path)>1 and aligned(path[0],pose))
            wp,step,da=command(pose,path,wp)
            require(dist((d,w),(step,da))<1e-8,'recovered command')
            item=dict(v=v,ns=ns,t_s=(v-1)/10,before=pose,after=after,cmd=[d,w],
                      cloud=t['cloud_sha256'],ht=None,odom=None,path=ix['path']['sha256'],
                      status=r['status'],word=r['word'],ok=r['ok'],work=work,goal=r.get('planned_end'),
                      path_m=r.get('path_m'),path_poses=len(path),motion_support=None,
                      repair_attempts=r.get('repair_attempts'),map_ms=r['map_ms'],planner_ms=r['planner_ms'])
            if v in (1,21,53,54,55,56):item['path_xyyaw']=path
            if v in bad:
                require(str(ns) not in meta['frames'] and ns not in summary,'gap must remain empty')
                history=None;prev=None
            else:
                m=meta['frames'][str(ns)]
                od=m['/scout/odom']; buf=maps.read(od['name'])
                require(sha256(buf).hexdigest()==od['sha256'],'odom sha')
                odom=read_wire(buf,'odom',ns)[0]
                require(aligned([*odom['xyz'][:2],odom['yaw']],pose),'odometry CDR')
                a,valid,flags,ht=grid(maps,meta,summary[ns])
                c=[120+round(k/.04) for k in summary[ns]['center'][:2]]
                require(aligned(summary[ns]['center'],pose),'HT centre on observed path')
                pair=(a,c)
                item.update(ht=ht['sha256'],odom=od['sha256'])
                if history is not None: history_update(history,a,c,v)
                if d:item['motion_support']=movement(pair,pose,d,history)
                if not bad:
                    require(per['ht_sha256'][v-1]==item['ht'],'perception source')
                    if v in refs:
                        ref=refs[v]
                        require(ref['status']==r['status'] and ref['work']==work and
                                ref['selected_word']==r['word'] and aligned(ref['source_pose'],pose),
                                'navigation source')
                        if 'terminal_predecessors' in ref:
                            require(all(k['check'][0]=='ok' for k in ref['terminal_predecessors'].values()),
                                    'terminal predecessor diagnostic')
                        if not ref.get('old_suffix',{'complete':True})['complete']:
                            check=next(t0 for t0 in per['events'] if t0['n']==v)
                            events.append(event(arm,v,prev,pair,old_path,pose,ref,check,history,geom))
                prev=pair
            frames.append(item);old_path=path
        for topic in ('ht','odom'):
            require(sha256(z.read(f'last/{n*NS}/{topic}.cdr')).hexdigest()==frames[-1][topic],
                    'independent last sensor pair')
    cuts=[t['v'] for t in frames if not t['ok']]
    end=traj[-1]['odom_xyyaw'];length=fsum(q['cmd'][0] for q in frames)
    moves=[q['motion_support'] for q in frames if q['ok'] and q['motion_support']]
    totals={k:sum(q['work'][k] for q in frames) for k in ('requests','maintenance','fresh','maintenance_fresh')}
    require(cuts==official['cutoffs']==list(range(n-7,n+1)) and totals==official['primary_queries']
            and abs(length-end[0])<1e-8 and abs(length-sw['distance_m'])<1e-8 and sw['absolute_turn_rad']==0.
            and Counter(r['status'] for r in frames)==official['status'] and
            all(v['prior']>0 for v in moves) and all(v['prior']==494 for v in moves[:4]) and
            moves[4]['measured']==1 and moves[-1]['prior']==moves[-1]['expired_in_prior']==145 and
            frames[0]['goal']==[.8,0.,0.] and next(t['v'] for t in frames if t['goal']==GOAL)==21 and
            all(t['word']=='F'*(21-t['v'] if t['v']<=20 else 81-t['v']) for t in frames[:53]),
            'timing and terminal cross-check')
    return dict(arm=arm,root=str(folder),accepted=not bad,observed_pairs=n-len(bad),
                contiguous_pairs=obs['continuous_pairs'],missing_ht_v=bad,readbacks=n+1,decisions=n,
                elapsed_task_s=n/10,launch_wall_s=result['elapsed'],reached=False,end=end,distance_m=length,
                target_gap_m=dist(end[:2],GOAL[:2]),forward_steps=n-8,cutoffs=cuts,exit_reason=result['reason'],
                sweep_ok=sw['ok'],checked_forward_sweeps=len(moves),forward_sweeps_with_prior=len(moves),
                last_motion_support=moves[-1],totals=totals,maintenance_fraction=totals['maintenance']/totals['requests'],
                events=events,frames=frames)


def audit():
    geom=routines()
    accepted=load(NAV/'accepted01.json')
    blocked=load(NAV/'direct_hybrid02.json')
    refs={o['arm']:{s['version']:s for s in o['tail']} for o in load(NAV/'reason01.jsonl')}
    per={o['arm']:o for o in load(SENS)}
    release=load(NAV/'final_release.json')['releases']
    require(set(refs)==set(per)==set(accepted['arms'])==set(ARMS[:-1]) and accepted['seal']==SEAL,
            'official eligible arms')
    runs={k:read_arm(k,accepted['arms'][k] if k!=D else blocked['incomplete'],refs.get(k),per.get(k),
                     release[k],geom) for k in ARMS}
    for key,num in zip(ARMS[:3],('01','02','04')):
        c,=load(NAV/f'controls{num}.jsonl')
        run=runs[key]
        require(c['arm']==key and c['integration_checks']['motion']==run['forward_steps'] and
                c['integration_checks']['matching']==run['decisions'] and
                c['integration_checks']['refusal_stop']==8,'auxiliary control check')
        for sample in c['samples']:
            frame=run['frames'][sample['i']-1]
            support=frame['motion_support']
            require(aligned(sample['pose'],frame['before']) and aligned(sample['after'],frame['after'])
                    and sample['command']==frame['cmd'] and
                    (not support or (support['prior']==sample['control_audit']['prior_cells'] and
                     support['required']==sample['control_audit']['required'])),'control support cross-check')
        run['supplementary_control_check']=c
    pairs={}
    for x,y in combinations(ARMS,2):
        a,b=runs[x]['frames'],runs[y]['frames']
        diff={k:next((i for i,(u,w) in enumerate(zip(a,b),1) if u[k] is not None and w[k] is not None
                      and u[k]!=w[k]),None)
              for k in ('cmd','before','after','cloud','ht','odom','word','path','status','ok')}
        both=[i for i,(u,w) in enumerate(zip(a,b),1) if u['ht'] and w['ht']]
        pairs[x+'__'+y]=dict(common_decision_count=min(len(a),len(b)),same_stamp_input_pairs=len(both),
                           excluded_frames=sorted(set(range(1,min(len(a),len(b))+1))-set(both)),
                           first_difference_on_observed=diff,complete_observation_prefix=(12 if D in (x,y) else len(both)))
        if y!=D:
            exp=accepted['pairs'][x+'__'+y]['first_difference']
            require(all(diff[k]==z for k,z in exp.items()) and diff['path']==diff['cmd'],'official split')
        else:
            require(diff['cmd']==blocked['comparisons'][x]['first_control_difference'],'diagnostic split')
    require([r['forward_steps'] for r in runs.values()]==[53,53,55,54] and
            [len(r['events']) for r in runs.values()]==[1,1,3,0] and
            all(q['repair_attempts']==0 for q in runs['repair']['frames'][:53]) and
            all(q['repair_attempts'] is None for q in runs['repair']['frames'][53:]),'caption invariants')
    return dict(scope='Indoor t119 first01 closed-loop simulation. No rerun, ROS or planning. Investigative case only.',
                timeline='Decision v at stamp 0.1v, task t=0.1(v−1). Command read at entity v+1.',
                field_notes=['HT CDRs with matching odometry only. Missing direct_hybrid v13 is not reconstructed.',
                    'Motion support sampled on the command map. No historical veto claim after loss.',
                    'Old suffix steps are map-frozen tests, never actual motion. Window raster north up, east right. '
                    '1 measured, 2 measured fresh, 3 expired. No synthetic values.',
                    'Budget counts motion requests, including maintenance and cache hits. Fresh is an overlapping subset.'],
                seal=SEAL,goal=GOAL,runs=runs,pairs=pairs,sources_sha256=SOURCES)


if __name__=='__main__':
    result=audit()
    print({k:[v['observed_pairs'],v['distance_m'],v['cutoffs'][0]] for k,v in result['runs'].items()})
