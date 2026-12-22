"""Compare two archived, synchronized Gazebo Indoor runs. No ROS or scene access."""
from pathlib import Path
from collections import defaultdict
from math import isclose,dist,hypot
import json
from draw import WS, OUT, Page, require, sha, INK, MUTED, ACCENT

SIM=WS/'evidence/sim'
A,B='indoor_a01','indoor_raw01'
STOP,GO,COMMON='#AF461D','#007768','#244E78'
UNIT=100_000_000

def read_json(path):
    return json.loads(path.read_text())

def read_lines(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line]

def run(name):
    root=SIM/name
    cmd=read_json(root/'cmd.json')
    require('scene:=indoor' in cmd and 'goal:=1.2,0.0,0.0' in cmd,'wrong scene/goal')
    tr=read_lines(root/'trajectory.jsonl')
    sw=read_json(root/'sweep.json')
    require(sw['trajectory_sha256']==sha(root/'trajectory.jsonl') and sw['poses']==len(tr)
            and sw['checked_stamp_range_ns']==[tr[0]['stamp_ns'],tr[-1]['stamp_ns']], 'trajectory not bound to sweep')
    calculated=sum(dist([a['x'],a['y']],[b['x'],b['y']]) for a,b in zip(tr,tr[1:]))
    require(isclose(sw['distance_m'],calculated) and sw['absolute_turn_rad']==0,'sweep distance/turn')
    audit=defaultdict(dict)
    exec_states=defaultdict(list)
    for row in read_lines(root/'audit.jsonl'):
        topic=row['topic']
        d=row.get('result',row)
        if topic=='execution_status':
            exec_states[d['stamp_ns']].append(d)
        elif topic in ('navigation_status','odom','points','ht','path'):
            require(d['stamp_ns'] not in audit[topic],'duplicate stamp')
            audit[topic][d['stamp_ns']]=d
    perception={}
    profile={}
    for line in (root/'launch.log').read_text().splitlines():
        if '[scout_perception]: {' in line:
            item=json.JSONDecoder().raw_decode(line[line.index('{'):])[0]
            if 'weight_sha256' in item:
                profile={k:item[k] for k in ('weight_sha256','model_sha256','mapper_profile')}
            if 'frame' in item and item.get('source')=='sim':
                require(item['ns'] not in perception,'duplicate frame')
                perception[item['ns']]=item
    stamps=[i*UNIT for i in range(1,len(tr)+1)]
    require([t['stamp_ns'] for t in tr]==stamps and profile,'timeline or source mismatch')
    for topic in ('odom','points','navigation_status','path','ht'):
        require(sorted(audit[topic])==(stamps if topic in ('odom','points') else stamps[:-1]),'missing '+topic)
    require(sorted(perception)==stamps[:-1],'perception cut differs')
    out=[]
    for i,t in enumerate(tr):
        ns=t['stamp_ns']
        xyz=[t[k] for k in ('x','y','z')]
        require(t['odom_xyyaw']==[t['x'],t['y'],t['yaw']] and xyz==audit['odom'][ns]['xyz'] and
                t['points']==audit['points'][ns]['points'],'pose or points mismatch')
        require(t['y']==t['yaw']==t['turn_rad']==0 and 0<=t['x']<=1.2,'not the observed straight run')
        if i:
            require(t['source_plan_ns']==t['nav_ack_ns']==tr[i-1]['stamp_ns'] and
                    t['source_version']==i and isclose(t['signed_m'],t['x']-tr[i-1]['x'],abs_tol=1e-9),
                    'command acknowledgement or displacement')
            if t['signed_m']:
                require(out[-1]['nav']['ok'] and out[-1]['nav']['word'].startswith('F'),'no approved forward motion')
        if exec_states:
            require(any(s['entity_xyyaw']==t['odom_xyyaw'] and s['state']==t['state'] and
                        s['nav_ack_ns']==t['nav_ack_ns'] for s in exec_states[ns]),'execution state does not match entity')
        rec={k:t[k] for k in ('stamp_ns','x','y','yaw','state','reason','signed_m','points','cloud_sha256','source_plan_ns','nav_ack_ns')}
        rec.update(frame=i+1,nav=None,perception=None)
        if ns in perception:
            n=audit['navigation_status'][ns]
            ht=audit['ht'][ns]
            path=audit['path'][ns]
            gpu=perception[ns]
            require(n['plan_ns']==n['map_ns']==n['stamp_ns']==ns and n['version']==gpu['frame']==i+1 and
                    n['measured_pose'][:3]==t['odom_xyyaw'] and n['target']==[1.2,0,0] and
                    n['prior_cells']==17393 and n['path_poses']==path['poses'] and
                    isclose(n['measured_m2'],n['measured_cells']*.04**2,abs_tol=1e-6),'nav consistency')
            require(gpu['measured']==ht['me'] and gpu['obstacles']==ht['ob'] and gpu['points']==t['points'],
                    'map mask counts')
            if n['ok']:
                require(isclose(n['path_m'],1.2-t['x'],abs_tol=1e-6),'unexpected remaining distance')
            else:
                require(not (n['path_poses'] or n['word'] or n['path_m']),'stale path')
            rec['nav']={k:n[k] for k in ('status','ok','why','word','changes','measured_m2','measured_cells',
                                        'prior_cells','prior_checks','path_poses','path_m','veto')}
            rec['perception']={k:gpu.get(k) for k in ('measured','scored','fresh','hard','obstacles','expired')}
        out.append(rec)
    return dict(name=name,source_sha256={k:sha(root/k) for k in ['cmd.json','trajectory.jsonl','audit.jsonl',
                        'launch.log','result.json','sweep.json']},profile=profile,frames=out,sweep=sw,
                result=read_json(root/'result.json'),max_radius_m=max(hypot(t['x'],t['y']) for t in tr),
                decisions=len(perception),execution_audit_stamps=len(exec_states),
                reached_at_ns=next((t['stamp_ns'] for t in tr if t['state']=='reached'),None))

def compare():
    a,b=run(A),run(B)
    require(a['sweep']['mesh_sha256']==b['sweep']['mesh_sha256'] and a['profile']==b['profile'],'mesh or model mismatch')
    both=list(zip(a['frames'],b['frames']))
    common=next(i for i,(x,y) in enumerate(both) if x['cloud_sha256']!=y['cloud_sha256'])
    require(common==23 and all((i['x'],i['points'],i['nav']['measured_m2'])==(j['x'],j['points'],j['nav']['measured_m2'])
                               for i,j in both[:common]),'mismatched shared observations')
    x,y=both[22]
    require(x['x']==y['x']==.88 and x['nav']['why'][:2]==['obstacle',[18,7]] and
            x['nav']['changes']=={'withdrawn':1} and y['nav']['status']=='revalidated' and
            y['nav']['prior_checks']==8 and y['nav']['path_m']==.32,'event changed')
    require(all(t['state']=='stopped' and t['x']==.88 for t in a['frames'][23:]) and
            b['frames'][30]['x']==1.2 and b['reached_at_ns']==32*UNIT and
            a['result']['reason']=='navigation failed' and b['result']['reason']=='reached','unexpected outcome')
    src=SIM/B/'cell_audit.json'
    report=read_json(src)
    require(report['comparison']['matching_payloads']==common and
            report['comparison']['first_trajectory_sha256']==a['sweep']['trajectory_sha256'],'cell reference mismatch')
    cells=[]
    for f in report['frames']:
        q=b['frames'][f['frame']-1]
        require(f['stamp_ns']==q['stamp_ns'] and f['cloud_sha256']==q['cloud_sha256'],'cell frame mismatch')
        c=next(c for c in f['cells'] if c['world_index']==[18,7])
        cells.append(dict(frame=f['frame'],**{k:c[k] for k in ('world_xy_m','me','ob','hard','v','fresh','expired','finite_s0_to_s7')}))
    event=next(c for c in cells if c['frame']==23)
    require(event['expired']==1 and event['me']==event['v']==event['hard']==event['ob']==event['finite_s0_to_s7']==0,'cell classification')
    output=dict(common_pointcloud_prefix=common,step_ns=UNIT,goal_m_rad=[1.2,0,0],fixed_start_prior_radius_m=3,
                metric='navigation_status.measured_m2, never observed_m2 or prior area',
                first_different_motion_frame=24,raw01_cell_audit_sha256=sha(src),raw01_cell_evidence=cells,
                runs=[a,b],limitations=['a01 has no cell-level GridMap record. Do not infer its cell mask from raw01.',
                'Perception and planning both changed. This is not a controlled ablation.',
                'Final entity and scan in each run have no matching navigation record. No extrapolation.',
                'Fixed-height vehicle kinematics. Sweep values are post-run reports, not impact dynamics.'])
    (OUT/'indoor_compare.json').write_text(json.dumps(output,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    return output

if __name__=='__main__':
    d=compare()
    print([(r['name'],r['decisions'],r['sweep']['distance_m'],r['frames'][-2]['nav']['measured_m2']) for r in d['runs']])
