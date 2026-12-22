"""Compare two recorded 3.2 m Indoor trajectories and their body support, at simulation time."""
from collections import defaultdict,Counter
from math import isclose,dist,degrees
import json
from draw import Page, OUT, WS, require, sha, INK, MUTED
from indoor import SIM,read_lines,read_json,UNIT,STOP,GO,COMMON

NAMES=('indoor_farwire01','indoor_farwirecmu01')
GOAL=[3.2,0.,0.]

def check_run(name):
    root=SIM/name
    cmd=read_json(root/'cmd.json')
    require('goal:=3.2,0.0,0.0' in cmd and 'scene:=indoor' in cmd, 'goal or scene')
    pos=read_lines(root/'trajectory.jsonl')
    sweep=read_json(root/'sweep.json')
    require(sha(root/'trajectory.jsonl')==sweep['trajectory_sha256'] and sweep['poses']==len(pos)
            and sweep['checked_stamp_range_ns']==[pos[0]['stamp_ns'],pos[-1]['stamp_ns']],'sweep binding')
    profile=next(json.loads(s.split('scout_perception]: ')[1]) for s in (root/'launch.log').read_text().splitlines()
                 if 'scout_perception]: {' in s and 'variance_profile' in s)
    key=profile['variance_profile']
    require((key=='cmu')==('variance_profile:=cmu' in cmd),'profile')
    check=WS/'evidence/navigation'/f'{key}_command_check.json'
    commands=read_json(check)
    require(commands['source']==name,'control audit source')
    streams=defaultdict(dict)
    execution=defaultdict(list)
    for item in read_lines(root/'audit.jsonl'):
        k=item['topic']
        e=item.get('result',item)
        if k=='execution_status':
            execution[e['stamp_ns']].append(e)
        elif k in ('navigation_status','points','odom','ht','path'):
            require(e['stamp_ns'] not in streams[k],'duplicate record')
            streams[k][e['stamp_ns']]=e
    stamps=[UNIT*i for i in range(1,len(pos)+1)]
    for k in ('navigation_status','path','ht','odom','points'):
        require(sorted(streams[k])==(stamps if k in ('odom','points') else stamps[:-1]),'missing '+k)
    out=[]
    for i,q in enumerate(pos):
        ns=q['stamp_ns']
        require(ns==stamps[i] and dist(q['odom_xyyaw'],[q['x'],q['y'],q['yaw']])<1e-9 and q['y']==0 and
                streams['odom'][ns]['xyz']==[q[k] for k in ['x','y','z']] and
                streams['points'][ns]['points']==q['points'],'entity or sensor mismatch')
        require(any(s['state']==q['state'] and dist(s['entity_xyyaw'],q['odom_xyyaw'])<1e-9 and s['nav_ack_ns']==q['nav_ack_ns']
                    for s in execution[ns]),'execution acknowledgement')
        if i:
            require(q['nav_ack_ns']==q['source_plan_ns']==stamps[i-1] and q['source_version']==i,'feedback not linked')
            require(isclose(q['signed_m'],q['x']-pos[i-1]['x'],abs_tol=1e-7) and
                    isclose(q['turn_rad'],q['yaw']-pos[i-1]['yaw'],abs_tol=1e-7),'displacement')
            if q['signed_m'] or q['turn_rad']:
                require(out[-1]['ok'] and out[-1]['word'],'missing command')
        t={k:q[k] for k in ('stamp_ns','state','x','y','yaw','signed_m','turn_rad','cloud_sha256','points','source_version')}
        t['frame']=i+1
        if ns in streams['navigation_status']:
            n=streams['navigation_status'][ns]
            h=streams['ht'][ns]
            path=streams['path'][ns]
            require(dist(n['measured_pose'][:3],q['odom_xyyaw'])<1e-9 and n['target']==n['final_goal']==GOAL and
                    n['map_ns']==n['plan_ns']==ns and n['version']==i+1 and n['prior_cells']==17393,'planner registration')
            require(n['path_poses']==path['poses'] and bool(path['poses'])==n['ok'] and
                    isclose(n['measured_m2'],.04**2*n['measured_cells'],abs_tol=1e-6),'path or area mismatch')
            for scope in ['executed_','swept_']:
                require(n[scope+'support_cells']==sum(n[scope+k+'_cells'] for k in ('prior','measured','unsupported')),
                        'sweep partition')
            t.update({k:v for k,v in n.items() if k.startswith('executed_') or k in
                   ('status','ok','word','why','stats','changes','measured_m2','remaining_goal_m','intermediate_target',
                    'terminal_reason','at_final_goal','path_m','path_poses','prior_checks','connectors')})
            t['valid_ht']=h['all_eight_valid']
            t['me']=h['me']
        out.append(t)
    nav=out[:-1]
    moving=[t for t in nav if t['signed_m'] or t['turn_rad']]
    prior=[t for t in moving if t['executed_prior_cells']]
    direct=[t for t in moving if t['executed_support_cells']==t['executed_measured_cells']]
    require(commands['steps_using_prior_support']==len(prior) and
            commands.get('steps_fully_measured',0)==len(direct) and
            commands['moving_steps']==len(moving)==len(prior)+len(direct) and
            commands['through_ns']==nav[-1]['stamp_ns'] and
            commands['first_fully_measured_step_ns']==(direct[0]['stamp_ns'] if direct else None),'command audit')
    require(isclose(sweep['distance_m'],sum(abs(t['signed_m']) for t in out)) and
            isclose(sweep['absolute_turn_rad'],sum(abs(t['turn_rad']) for t in out)) and
            sweep['ok'] and not any(t['executed_hard_cells'] or t['executed_unsupported_cells'] for t in nav),'sweep flags')
    return dict(run=name,profile=profile,frames=out,command_check=commands,sweep=sweep,result=read_json(root/'result.json'),
                sha256={k:sha(root/k) for k in ('audit.jsonl','cmd.json','trajectory.jsonl','sweep.json','launch.log','result.json')}
                        | {check.name:sha(check)},status_counts=dict(Counter(t['status'] for t in nav)))

def audit():
    a,b=map(check_run,NAMES)
    require(a['sweep']['mesh_sha256']==b['sweep']['mesh_sha256'] and
            all(a['profile'][k]==b['profile'][k] for k in ('weight_sha256','mapper_profile','model_sha256')),'base assets')
    A,B=a['frames'],b['frames']
    require(next(i for i,(u,v) in enumerate(zip(A,B),1) if u['cloud_sha256']!=v['cloud_sha256'])==55 and
            all((u['x'],u['y'],u['yaw'],u['points'])==(v['x'],v['y'],v['yaw'],v['points']) for u,v in zip(A[:54],B[:54])),'shared prefix')
    require((len(A),len(B))==(65,83) and A[53]['x']==B[53]['x']==2.12 and A[53]['word'].startswith('+') and
            B[53]['word']=='F'*27 and A[61]['status']=='hybrid_budget' and A[61]['stats']['hybrid_calls']==5 and
            [q['status'] for q in A[62:64]]==['no_candidate']*2 and all(q['state']=='stopped' for q in A[62:]),
            'failure mechanism changed')
    require(B[75]['x']==3 and B[76]['x']>3 and B[80]['x']==3.2 and B[81]['state']=='reached' and
            B[81]['executed_measured_cells']==B[81]['executed_support_cells']==475 and
            all(t['executed_prior_cells'] for t in B[1:33]) and not any(t['executed_prior_cells'] for t in B[33:82]),
            'arrival or support')
    diagnosis=SIM/NAMES[0]/'straight_diagnosis.json'
    d=read_json(diagnosis)
    marks={q['version']:q for q in d['frames']}
    for i,q in marks.items():
        r=A[i-1]
        require(q['stamp_ns']==r['stamp_ns'] and q['recorded']['status']==r['status'] and
                q['recorded']['word']==r['word'],'straight probe mismatch')
    before,after=[next(z for z in marks[n]['reader_75_and_newly_missing'] if z['q']==[75,0]) for n in [53,54]]
    require(marks[53]['straight_suffix']['ok'] and marks[54]['straight_suffix']['reason']=='no_score' and
            marks[54]['all_missing_s0_world_x']==[75] and before['s0']>.99 and after['s0'] is None and
            after['me'] and not after['prior'] and not after['ob'] and
            all(marks[i]['goal_stop'][0]=='ok' and not marks[i]['backward_reachability']['root_reached']
                for i in (62,63,64)),'changed diagnostic cell or gate')
    record=dict(goal_m_rad=GOAL,first_different_pointcloud_frame=55,diagnostic_source_sha256=sha(diagnosis),
                t119_reader_world_xy_m=[3.,0.],before=before,after=after,straight_recheck=marks[54]['straight_suffix'],
                scope='Actual Gazebo kinematic motion. Executed support is measured against the map at the end of each reported step. Command-time totals also checked against separate navigation audits. End poses have no final HT. No physical collision dynamics or causal single-parameter claim.',
                runs=[a,b])
    (OUT/'far_compare.json').write_text(json.dumps(record,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    return record

if __name__=='__main__':
    d=audit()
    print([(r['run'],r['command_check']) for r in d['runs']])
