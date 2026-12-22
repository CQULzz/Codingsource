"""Audit the Indoor probe recording without planning or running ROS, simulation or inference.

From scout_ws, run OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/probe_actions.py
Import audit() for the same report without writing files. All frame IDs are one-based.
"""
import json
from collections import Counter
from hashlib import sha256
from math import atan2, cos, dist, hypot, pi, remainder, sin, tau
from pathlib import Path
import sys
from zipfile import ZipFile

from door_hubs import grid
from door_run import COMMAND, WORD, POSE, TICK, aligned, canonical_sha, digest, require

WS = Path(__file__).resolve().parents[2]
RUN = WS / 'evidence/sim/indoor_door_probe01'
STEPS = WS / 'evidence/navigation/probe01_first_steps.json'
OUT = WS / 'evidence/visual/probe_actions.json'
sys.path.insert(0, str(WS/'src/scout_navigation'))
from scout_navigation import lattice as T
from scout_navigation.motion import template
from scout_navigation.terrain import world
sys.path.pop(0)


def read(name):
    return json.loads((RUN/name).read_text())


def lines(name):
    with (RUN/name).open() as stream:
        return list(map(json.loads,stream))


def bind_sources():
    manifest=read('sources.json')
    sources={}
    for name in ('lattice','motion','terrain'):
        rel=f'src/scout_navigation/scout_navigation/{name}.py'
        source=Path(sys.modules['scout_navigation.'+name].__file__).resolve()
        require(source==(WS/rel).resolve() and digest(source)==manifest[rel], 'geometry changed '+name)
        sources[rel]=manifest[rel]
    executor='src/scout_sim/scripts/execute_path.py'
    require(digest(WS/executor)==manifest[executor], 'controller source changed')
    sources[executor]=manifest[executor]
    return sources


def verify_motion(tr,nav,ledger):
    require(len(tr)==len(ledger)==947 and len(nav)==946, 'incomplete recording')
    for i,(b,step) in enumerate(zip(tr,ledger,strict=True)):
        t=b['stamp_ns']
        act={k:b[k] for k in COMMAND}
        d,w=b['signed_m'],b['turn_rad']
        require(t==(i+1)*TICK and not (d and w) and aligned([b['x'],b['y'],b['yaw']],b['odom_xyyaw']),
                'entity pose or tick')
        if i:
            a,n=tr[i-1],nav[i-1]
            act.update({k:n.get(k) for k in WORD})
            require(b['source_status']==n and n['version']==b['source_version']==i and
                    n['stamp_ns']==n['plan_ns']==n['map_ns']==a['stamp_ns']==b['nav_ack_ns']==b['source_plan_ns']
                    and aligned(a['odom_xyyaw'],n['measured_pose']),'receipt, pose, or stamp mismatch')
            require(aligned([a['x']+d*cos(a['yaw']),a['y']+d*sin(a['yaw']),a['yaw']+w],b['odom_xyyaw'])
                    and (not (d or w) or (n['ok'] and n['word'] and n['path_poses'])), 'movement without permit')
        require(step['stamp_ns']==t and step['action']==act and step['cloud_sha256']==b['cloud_sha256'] and
                step['action_sha256']==canonical_sha(act) and step['pose_sha256']==canonical_sha({k:b[k] for k in POSE}),
                'action or pose digest')


def expand(root,word):
    """Only discrete words. Continuous ingress is never rounded onto the lattice."""
    u=tuple(root)
    path=[list(world(u))]
    states=[list(u)]
    for c in word:
        u=T.next_state(u,c)
        path.append(list(world(u)))
        states.append(list(u))
    return path,states


def predict(n,local,coarse):
    q=n['probe_proof']
    require(n['version']==q['version']==719 and n['prefix_source']=='direction_probe'
            and not n['ingress'] and n['grid_root']==q['root'], 'original proposal')
    path,states=expand(q['root'],n['word'])
    back,ret=expand(q['end'],q['return_word'])
    length=sum(dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
    chord=dist(path[0][:2],path[-1][:2])
    residual=lambda p:dist(p[:2],n['final_goal'][:2])
    require(states[-1]==q['end'] and q['return_word']==T.invert(n['word']) and ret[-1]==q['return_end']
            and aligned(path[-1],n['planned_end']) and aligned(path[0],n['measured_pose'])
            and aligned(back[-1],path[0]),'probe endpoint or inverse')
    require(len(path)==n['path_poses']==local['poses'] and coarse['poses']==2 and
            abs(local['length_xy_m']-length)<1e-8 and round(length,5)==n['path_m']
            and abs(chord-coarse['length_xy_m'])<1e-8 and
            abs(residual(path[0])-residual(path[-1])-q['progress_m'])<1e-8, 'three distance definitions')
    return dict(frame=719,word=n['word'],start=path[0],end=path[-1],path=path,grid_states=states,
                path_m=n['path_m'],length_xy_m=length,endpoint_distance_m=chord,progress_m=q['progress_m'],
                diagonal_reverse_m=dist(path[1][:2],path[2][:2]),straight_reverse_m=length-dist(path[1][:2],path[2][:2]),
                verified_return_word=q['return_word'],verified_return_path=back,missing_reader=q['missing_reader'],
                directional_gates=n['directional_gates'],gate_margin=n['gate_margin'],prior_gates=n['prior_gates'],
                swept_measured_cells=n['swept_measured_cells'],swept_prior_cells=n['swept_prior_cells'],
                scope='按第719帧原指令和当时栅格几何展开。返程只经当帧校验，未下发整段返程。')


def sample(ht,archive,index):
    layers,valid,flags,record=grid(archive,index,ht)
    cx,cy=(120+round(p/T.S) for p in ht['center'][:2])
    def read_gate(key):
        x,y,k,z=key
        i,j=cx-x,cy-y
        require(0<=i<241 and 0<=j<241,'outside current HT')
        score=float(layers['s'+str(k)][i,j]) if valid[i,j] else None
        require(score is None or 0<=score<=1,'invalid probability')
        return dict(reader=list(key),score=score,masks={s:bool(layers[s][i,j]) for s in flags})
    def direct(x,y):
        i,j=cx-x,cy-y
        require(0<=i<241 and 0<=j<241,'sweep outside HT')
        return bool(layers['me'][i,j]) and not bool(layers['ob'][i,j])
    return read_gate,direct,record['sha256']


def proposal_check(old,pred,gate,direct):
    """Compare the previous path's scheduled readers with this frame's archived HT."""
    keys=set()
    body=set()
    for a,u,c in zip(old['atoms'],pred['grid_states'][:-1],pred['word'],strict=True):
        _,readers,cells=template(u[2],c)
        gates=[[u[0]+dx,u[1]+dy,k,z] for dx,dy,k,z in readers]
        require(a['start']==u and a['cmd']==c and a['readers']==gates,'reader geometry')
        keys.update(map(tuple,gates))
        body.update((u[0]+dx,u[1]+dy) for dx,dy in cells)
    require(len(keys)==pred['directional_gates'] and len(body)==pred['swept_measured_cells'],
            'original template counts')
    missing=(*pred['missing_reader'],50)
    require(missing not in keys and keys|{missing}=={tuple(g['reader']) for g in old['gates']},
            'boundary is beyond the proposed leg')
    probes={}
    for g in old['gates']:
        key=tuple(g['reader'])
        raw=gate(key)
        require(raw['score']==g['score'] and raw['masks']==g['masks'],'CDR disagreement')
        probes[key]=dict(raw,low=g['low'],gate=g['verdict'][0])
    fail=old['original_forward']
    if old['version']<=720:
        require(fail['ok'] and old['original_reverse']['ok'],'unexpected early rejection')
    else:
        require(not fail['ok'] and fail['reason']=='latched_low' and fail['index']==6 and
                fail['key'][:3]==[32,354,6] and not old['original_reverse']['ok'],'changed withdrawal cause')
    return dict(critical_reader=probes[32,354,6,50],next_reader=probes[missing],
                original_forward=fail,original_reverse=old['original_reverse'],
                original_remaining_turn=old['carried_initial_turn'],
                raw_measured_sweep_cells=sum(direct(*q) for q in body))


def terminal_suffix(nav,ht,z,index):
    """Check the unexecuted part of the last approved leg against each later recorded map."""
    n=nav[937]
    require(n['version']==938 and n['word'][0]=='R' and not n['ingress'],'last carried path')
    path,states=expand(n['grid_root'],n['word'])
    require(aligned(path[0],n['measured_pose']) and aligned(path[1],nav[938]['measured_pose'])
            and aligned(path[-1],n['planned_end']),'remaining leg endpoints')
    keys={}
    cells=set()
    for i,c in enumerate(n['word'][1:],1):
        x,y,h,_=states[i]
        _,readers,coverage=template(h,c)
        cells.update((x+dx,y+dy) for dx,dy in coverage)
        for dx,dy,k,t in readers:
            keys.setdefault((x+dx,y+dy,k,t),i)
    checks=[]
    for frame in range(938,947):
        gate,direct,sha=sample(ht[frame*TICK],z,index)
        wire={k:gate(k) for k in keys}
        lost=[k for k,g in wire.items() if g['score'] is None]
        low=[k for k,g in wire.items() if g['score'] is not None and g['score']<k[3]/100]
        require(all(direct(*q) for q in cells) and not low,'other current evidence failure')
        require(len(keys)==100 and len(lost)==(0 if frame==938 else 60),'remaining gate count')
        first=next(iter(lost),None)
        if first:
            require(keys[first]==15 and first==(100,387,5,50),'first invalid reader')
        checks.append(dict(frame=frame,ht_sha256=sha,raw_measured_sweep_cells=len(cells),
                           missing_gates=len(lost),low_gates=len(low),first_missing_word_index=keys.get(first),
                           example=wire[100,387,5,50]))
    return dict(source_version=938,word=n['word'],remaining_word=n['word'][1:],planned_end=n['planned_end'],
                unique_remaining_gates=len(keys),snapshot_checks=checks,
                scope='第938帧原路线首个倒车动作已执行。复核剩余动作的当帧直测和评分，索引按原指令串从0起算。')


def audit():
    hashes=bind_sources()
    history=read('history.json')
    for name,value in history['sha256'].items():
        require(digest(RUN/name)==value,'archive hash '+name)
    index=read('rejection_cdr.json')
    audit_rows=lines('audit.jsonl')
    nav=[e['result'] for e in lines('receipts.jsonl')]
    require(nav==[e['result'] for e in audit_rows if e['topic']=='navigation_status'],'listener and receipts differ')
    maps={k:{e['stamp_ns']:e for e in audit_rows if e['topic']==k} for k in ('ht','path','global_path')}
    tr=lines('trajectory.jsonl')
    verify_motion(tr,nav,lines('step_sha.jsonl'))
    steps=json.loads(STEPS.read_text())
    require(steps['archive']==index['sha256']==history['sha256']['rejection_cdr.zip']
            and steps['query']==nav[718]['probe_proof'] and steps['all_receipts_match'],'offline audit provenance')
    pred=predict(nav[718],maps['path'][719*TICK],maps['global_path'][719*TICK])
    rows=[]
    with ZipFile(RUN/'rejection_cdr.zip') as z:
        for f,old in zip(range(719,729),steps['interval'],strict=True):
            n,a,b=nav[f-1],tr[f-1],tr[f]
            t=f*TICK
            path=maps['path'][t]
            require(old['version']==f and old['issued_word']==n['word'] and old['source']==n['prefix_source']
                    and old['receipt_status']==n['status'] and aligned(old['pose'],a['odom_xyyaw']),'step alignment')
            require(len(n['word'])+1==n['path_poses']==path['poses'] and n['path_m']==round(path['length_xy_m'],5)
                    and aligned([*path['start'][:2],path['start_yaw']],a['odom_xyyaw'])
                    and aligned([*path['end'][:2],path['end_yaw']],n['planned_end']),'published path')
            gate,direct,sha=sample(maps['ht'][t],z,index)
            replay=proposal_check(old,pred,gate,direct)
            d,w=b['signed_m'],b['turn_rad']
            cmd='F' if d>0 else 'R' if d<0 else '+' if w>0 else '-' if w<0 else 'S'
            data={k:n[k] for k in ('stamp_ns','status','prefix_source','word','ingress','planned_end',
                                   'path_m','path_poses','gate_margin','swept_measured_cells','swept_prior_cells',
                                   'directional_gates','prior_gates','remaining_goal_m')}
            data.update(frame=f,pose=a['odom_xyyaw'],result_pose=b['odom_xyyaw'],result_frame=f+1,
                        result_ns=b['stamp_ns'],signed_m=d,turn_rad=w,actual_cmd=cmd,ht_sha256=sha,
                        first_symbol_matches=(cmd==n['word'][0]),nav_ack_ns=b['nav_ack_ns'],
                        source_version=b['source_version'],**replay)
            rows.append(data)
        suffix=terminal_suffix(nav,maps['ht'],z,index)
    require([q['frame'] for q in rows if not q['first_symbol_matches']]==[725,726], 'controller token differences')
    require(all(r['prefix_source']==('direction_probe' if r['frame']<=720 else 'observation_detour')
                for r in rows),'unexpected decision switch')
    # The recorded direct ingress at 721 has a numerically negligible final turn.
    # At 726 another direct ingress begins with a numerically negligible turn.
    eps=1e-6
    require(nav[720]['ingress']=='+R+' and nav[725]['ingress']=='+F-','ingress changed')
    residual_725=abs(remainder(world(nav[720]['grid_root'])[2]-rows[6]['pose'][2],tau))
    x,y,yaw=rows[7]['pose']
    tx,ty,_=world(nav[725]['grid_root'])
    residual_726=abs(remainder(atan2(ty-y,tx-x)-yaw,tau))
    require(max(residual_725,residual_726)<eps,'non-negligible skipped pivot')
    passage=read('passage.json')
    overlap=read('continuous_overlap.json')
    require(passage['trajectory_sha256']==overlap['trajectory_sha256']==history['sha256']['trajectory.jsonl']
            and passage['closest_entry_ns']==725*TICK and not passage['passage']['body']['passed']
            and overlap['complete_crossing_excluded_by_centre'],'door geometry provenance')
    f=next(q for q in rows if q['frame']==721)
    require(f['original_remaining_turn'][0]=='ok' and f['critical_reader']['score']<.5 and
            f['next_reader']['score'] is None and f['next_reader']['masks']['me'],'two separate readers')
    withdrawal=dict(replaced_at=721,new_target=f['planned_end'],low_reader=f['critical_reader'],
            failed_word_index=f['original_forward']['index'],failed_action=f['original_forward']['cmd'],
            probe_issued_ticks=[719,720],probe_abs_translation_m=sum(abs(r['signed_m']) for r in rows[:2]),
            probe_rotation_rad=sum(r['turn_rad'] for r in rows[:2]),
            reverse_after_replan_m=sum(max(0.,-r['signed_m']) for r in rows[2:]),
            closest_frame=725,closest_pose=rows[6]['pose'],centre_short_of_entry_m=passage['minimum_recorded_centre_to_entry_m'],
            original_xy_again_frame=727,original_xy_again_pose=rows[8]['pose'],
            mismatched_leading_turn_rad={'725':residual_725,'726':residual_726},executor_yaw_tolerance_rad=eps,
            body_peak_depth_interval_m=overlap['envelopes']['body']['greatest_depth_interval_m'],
            scope='第721帧更换路线。低分来自同归档逐步复核，原始状态未直接列出撤销原因。第725和726帧首个转角小于执行容差，实际平移依实体回读。')
    rejected=[n for n in nav if not n['ok']]
    result=read('result.json')
    require([n['version'] for n in rejected]==list(range(939,947)) and
            all(n['status']=='no_verified_prefix' and not n['word'] and not n['path_poses'] and
                n['why'] is None and len(n['prefix_trials'])==9 and
                all(v=='hybrid_budget' for _,v in n['prefix_trials']) for n in rejected)
            and all(not(q['signed_m'] or q['turn_rad']) for q in tr[939:]),'terminal record')
    terminal=dict(first_rejected=939,last_rejected=946,reason=result['reason'],
                  statuses=dict(Counter(n['status'] for n in nav)),last_pose=tr[-1]['odom_xyyaw'],
                  last_entity_frame=len(tr),unpaired_entity_ns=history['unacknowledged_entity_ns'],
                  position_error_m=dist(tr[-1]['odom_xyyaw'][:2],result['goal_xyyaw'][:2]),
                  arrived=any(n['at_final_goal'] for n in nav),body_passed=passage['passage']['body']['passed'],
                  old_suffix=suffix,rejected=[{k:n[k] for k in ('version','status','why','prefix_trials','stats')}
                                              for n in rejected],
                  scope='旧余段缺分与新前缀搜索预算分开统计。未找到已核验路线不能证明物理上无路。')
    origins={str((RUN/p).relative_to(WS)):v for p,v in history['sha256'].items()}
    for p in (STEPS,RUN/'history.json',RUN/'sources.json',RUN/'passage.json',RUN/'continuous_overlap.json',RUN/'result.json'):
        origins[str(p.relative_to(WS))]=digest(p)
    return dict(run=RUN.name,frame_id='map',resolution_m=T.S,tick_ns=TICK,pose_units=['m','m','rad'],
                goal=result['goal_xyyaw'],prediction=pred,rows=rows,withdrawal=withdrawal,terminal=terminal,
                inputs=origins,checked_sources=hashes,
                scope='仿真闭环归档的事后数据核验。第i帧回执对应第i+1帧实体反馈。未重跑仿真、规划、ROS或GPU。')


if __name__=='__main__':
    data=audit()
    OUT.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(OUT)
