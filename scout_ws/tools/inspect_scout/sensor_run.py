"""Read-only Indoor probe01 / sensor01 comparison, standard library only.

From scout_ws: python3 -B tools/inspect_scout/sensor_run.py
audit() never writes. The CLI writes evidence/visual/sensor_run.json.
"""
from collections import Counter, defaultdict
from hashlib import sha256
import json
from math import atan2, copysign, cos, dist, hypot, pi, remainder, sin, tau
from pathlib import Path
import re
from zipfile import ZipFile

if __package__:
    from . import door_run as door
    from .real667_run import Reader
else:
    import door_run as door
    from real667_run import Reader


PROBE = door.ROOT/'indoor_door_probe01'
SENSOR = Path('/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01')
FROZEN = door.ROOT/'door_sensor_f1d110d/frozen.json'
OUT = door.ROOT.parent/'visual/sensor_run.json'
TICK,GOAL,check,digest = door.TICK,door.GOAL,door.require,door.digest
EPS_M,EPS_RAD = 1e-5,1e-6
NAV = ('word','ingress','terminal_word','measured_pose','target','final_goal','requested_goal',
       'remaining_goal_yaw','grid_root','intermediate_target','measured_cells','scored','veto',
       'untraversed_cells','revalidated','prefix_profile','scanner_profile')
DECISION = ('word','ingress','terminal_word','prefix_source','planned_end','path_poses','path_m',
            'status','ok','intermediate_target','revalidated','terminal_reason')


def read(path):
    return json.loads(path.read_bytes())


def lines(path):
    return list(map(json.loads,path.read_bytes().splitlines()))


def wrapped(a,b):
    return remainder(a-b,tau)


def process(folder,run):
    log = (folder/'launch.log').read_text()
    started = re.findall(r'^\[INFO\] \[([^]]+)-\d+\]: process started with pid \[(\d+)\]',log,re.M)
    closed = re.findall(r'^\[INFO\] \[([^]]+)-\d+\]: process has finished cleanly \[pid (\d+)\]',log,re.M)
    r = run['released']
    check(len(started)==len(set(pid for _,pid in started))==5 and sorted(started)==sorted(closed)
          and {k:int(pid) for k,pid in started}==r['confirmed_pids'] and r['domain']==77
          and r['owned_simulations_running']==0 and r['GPU_use_released'] and len(r['process_exits'])==5
          and all(log.count(s)==1 for s in r['process_exits']),'release or process log')
    events = [json.loads(s.split('[scout_perception]: ',1)[1]) for s in log.splitlines()
              if '[scout_perception]: {' in s]
    model, = [v for v in events if 'weight_sha256' in v]
    run['perception'] = model
    return [v for v in events if 'process_publish_ms' in v]


def command(pose,points,first):
    """One step from the recorded path. Do not evaluate or propose alternative routes."""
    x,y,yaw = pose
    for index in range(first,len(points)):
        px,py,a = points[index]
        length = hypot(px-x,py-y)
        if length>EPS_M:
            bearing = atan2(py-y,px-x)
            back = cos(a-bearing)<0
            angle = remainder(bearing-yaw+(pi if back else 0.),tau)
            if abs(angle)<EPS_RAD:
                return index,(-1 if back else 1)*min(.06,length),0.
        else:
            angle = wrapped(a,yaw)
            if abs(angle)<EPS_RAD:
                continue
        return index,0.,copysign(min(.12,abs(angle)),angle)
    return len(points),0.,0.


def wire(folder,run,nav):
    info,index = read(folder/'wire.json'),read(folder/'wire_index.json')
    rows = run['frames']
    last = rows[-2]['stamp_ns']
    check(info['sha256']==digest(folder/'wire.zip') and info['last_pair_ns']==last
          and info['incomplete']==[last+TICK] and info['archived_messages']==2*len(index)==2*len(nav)
          and not info['dropped'] and not info['pair_errors'],'wire coverage')
    names,route,wp = set(),[],0
    total = byte_count = 0
    errors = [0.,0.]
    with ZipFile(folder/'wire.zip') as z:
        for f,n,after in zip(rows[:-1],nav,rows[1:],strict=True):
            ns = f['stamp_ns']
            ifile = index[str(ns)]
            check(set(ifile)=={'navigation_status','path'},'wire topics')
            for key in ('navigation_status','path'):
                entry = ifile[key]
                name = entry['name']
                raw = z.read(name)
                check(name not in names and name.endswith('/'+key+'.cdr')
                      and sha256(raw).hexdigest()==entry['sha256'],'wire digest')
                names.add(name)
                byte_count += len(raw)
                r = Reader(raw)
                if key=='navigation_status':
                    s = r.string()
                    check(sha256(s.encode()).hexdigest()==entry['utf8_sha256'] and json.loads(s)==n
                          and entry['matches_executor'],'wire status vs controller')
                    continue
                check(r.header()==(ns,'map') and entry['map_frame'],'wire path header')
                points = []
                for _ in range(r.u32()):
                    check(r.header()==(ns,'map'),'waypoint header')
                    (x,y,z0),(qx,qy,qz,qw) = r.pose()
                    check(abs(qx)+abs(qy)<1e-4 and abs(hypot(qz,qw)-1)<1e-4,'waypoint quaternion')
                    points.append([x,y,remainder(2*atan2(qz,qw),tau)])
                path = f['path']
                check(len(points)==path['poses']==entry['poses'] and
                      (not points or (door.aligned(points[0],f['odom_xyyaw'])
                      and door.aligned(points[-1],f['planned_end'])
                      and abs(sum(dist(a[:2],b[:2]) for a,b in zip(points,points[1:]))-path['length_xy_m'])<1e-8)),
                      'CDR path vs summary')
                total += len(points)
                if points!=route:
                    wp = int(len(points)>1 and door.aligned(points[0],f['odom_xyyaw']))
                route = points
                wp,d,a = command(f['odom_xyyaw'],route,wp)
                err = [abs(d-after['signed_m']),abs(a-after['turn_rad'])]
                check(max(err)<1e-10 and (not points or wp==after['waypoint']),
                      f"wire vs next control v{f['frame']}")
                errors = list(map(max,errors,err))
                f.update(wire_path_sha256=entry['sha256'],wire_active_waypoint=wp if points else None,
                         next_target_xyyaw=points[wp] if wp<len(points) else None)
                if f['frame'] in (719,721,725,775):
                    f['wire_path_xyyaw'] = points
        for topic in ('ht','odom'):
            name = f'last/{last}/{topic}.cdr'
            check(sha256(z.read(name)).hexdigest()==rows[-2][topic+'_sha256'],'last raw pair')
            names.add(name)
        check(len(names)==len(z.namelist()) and set(z.namelist())==names
              and byte_count==info['bytes_uncompressed_commands'],'wire archive extent')
    return dict(matched_status_and_path=len(nav),total_poses=total,last_pair_ns=last,
                next_command_checks=len(nav),max_distance_error_m=errors[0],max_turn_error_rad=errors[1])


def terminal(run,nav):
    rows,c = run['frames'],run['checks']
    n = len(rows)
    first = next(i for i,r in enumerate(rows,1) if r['ok'] is False)
    last = max(r['frame'] for r in rows if r['signed_m'] or r['turn_rad'])
    end = rows[-1]
    tail = rows[first:]
    rejected = nav[first-1:]
    p = run['passage']
    a = p['arrival']
    minimum = min(rows,key=lambda f:f['distance_to_goal_m'])
    check(first==last==n-8 and len(rejected)==8 and run['result']['reason']=='eight consecutive rejected decisions'
          and all(r['status']=='no_verified_prefix' and not r['ok'] and not r['path_poses']
                  and not r['word'] and r['planned_end'] is None for r in rejected)
          and all(not r['signed_m'] and not r['turn_rad'] and r['state']=='stopped'
                  and r['reason']=='navigation_not_ready' and r['odom_xyyaw']==end['odom_xyyaw']
                  and not any(r['delta_xyyaw']) for r in tail)
          and not end['has_raw_pair'] and not end['has_nav'] and end['has_audit_points']
          and end['ht_sha256'] is None and end['source_version']==n-1,'final readbacks')
    check(minimum['stamp_ns']==a['closest_goal_ns'] and
          abs(minimum['distance_to_goal_m']-a['minimum_recorded_goal_distance_m'])<1e-9
          and minimum['distance_to_goal_m']>a['position_tolerance_m']
          and c['arrived']==a['confirmed']==False and not any(r['at_final_goal'] for r in nav)
          and not a['audited_at_expected_goal_ns'] and not p['trajectory_issues'],'arrival evidence')
    lo,hi = p['entry_x_m']
    base,top = p['entry_y_m'],p['exit_y_m']
    inside = [r['frame'] for r in rows if lo<r['x']<hi and base<r['y']<top]
    check(not any(lo<r['x']<hi and r['y']>=top for r in rows)
          and all(not q['passed'] for q in p['passage'].values()),'centre or passage')
    for key,part in p['passage'].items():
        half_span = (part['length_m']*abs(sin(end['yaw']))+part['width_m']*abs(cos(end['yaw'])))/2
        check(abs(end['y']-half_span-top-part['final_rear_beyond_exit_m'])<1e-8,'last body extent')
    c.update(first_rejection_frame=first,last_motion_frame=last,last_accepted_frame=first-1,
             last_motion_action=rows[last-1]['action'],last_motion_signed_m=rows[last-1]['signed_m'],
             rejected_range=[first,n-1],stationary_readback_range=[last+1,n],
             stationary_intervals=n-last,stationary_seconds=(n-last)*TICK/1e9,
             rejection_trials=[dict(frame=q['version'],why=q['why'],terminal_reason=q['terminal_reason'],
                                    reasons=dict(Counter(item[1] for item in q['prefix_trials'])),
                                    trials=q['prefix_trials']) for q in rejected],
             closest_goal_frame=minimum['frame'],nearest_goal_m=minimum['distance_to_goal_m'],
             remaining_yaw_rad=end['yaw_error_rad'],goal_delta_xy_m=[GOAL[0]-end['x'],GOAL[1]-end['y']],
             centre_inside_frames=inside,centre_depth_m=end['y']-base if n in inside else None,
             stop_reason=run['result']['reason'])


def load(folder,profile):
    run = door.load(str(folder))
    run['name'],run['source'] = folder.name,str(folder)
    c,frames = run['checks'],run['frames']
    n = len(frames)
    check(run['finished'] and c['controller_raw_prefix_frames']==c['complete_ticks']==c['navigation_reports']==n-1
          and c['complete_moving_feedback'] and c['fully_matched_motion'] and c['archive_loss']==[]
          and c['archive_paused'] is None and c['moving_steps']==c['matched_moving_steps']
          and f'prefix_profile:={profile}' in run['command'] and run['command'][-1]=='record:='+str(folder/'audit.jsonl'),
          'archive completeness or command')
    files = ['launch.log','installed.json','first_rejection.json','verdict.json']
    if profile=='sensor':
        files += ['wire.zip','wire.json','wire_index.json','location.json','comparison.json']
    run['input_sha256'].update({k:digest(folder/k) for k in files})
    scan = process(folder,run)
    traj = lines(folder/'trajectory.jsonl')
    nav = [e['result'] for e in lines(folder/'receipts.jsonl')]
    data = lines(folder/'audit.jsonl')
    check([e['result'] for e in data if e['topic']=='navigation_status']==nav
          and len(scan)==len(nav)==n-1 and read(folder/'first_rejection.json')==next(q for q in nav if not q['ok']),
          'scan, observer and controller')
    topics = {}
    for k in ('path','global_path','ht','elevation','goal','untraversed'):
        records = [{a:b for a,b in r.items() if a!='received_ns'} for r in data if r['topic']==k]
        check([r['stamp_ns'] for r in records]==[q['stamp_ns'] for q in nav]
              and all(r['frame']=='map' for r in records),k+' timestamp')
        topics[k] = records
    execution = defaultdict(list)
    for e in data:
        if e['topic']=='execution_status':
            q = e['result']
            check(q['scene']=='indoor' and q['sync_nav'],'execution context')
            execution[q['stamp_ns']].append(q)
    check(sorted(execution)==[q['stamp_ns'] for q in nav],'execution timing')
    step_errors,turn_errors = [],[]
    for j,(r,t) in enumerate(zip(frames,traj,strict=True)):
        pose = t['odom_xyyaw']
        d,a = r['signed_m'],r['turn_rad']
        action = 'scan' if not j else 'forward' if d>0 else 'reverse' if d<0 else 'pivot' if a else 'hold'
        ns = r['stamp_ns']
        prev = frames[j-1] if j else r
        delta = [r['x']-prev['x'],r['y']-prev['y'],wrapped(r['yaw'],prev['yaw'])]
        step_errors.append(dist(delta[:2],[d*cos(prev['yaw']),d*sin(prev['yaw'])]))
        turn_errors.append(abs(wrapped(delta[2],a)))
        check(len(bytes.fromhex(r['cloud_sha256']))==32 and r['points']>0 and abs(d)<=.0600001 and abs(a)<=.1200001,
              'cloud or step bounds')
        r.update(odom_xyyaw=pose,action=action,delta_xyyaw=delta,distance_to_goal_m=dist(pose[:2],GOAL[:2]),
                 yaw_error_rad=abs(wrapped(pose[2],GOAL[2])),waypoint=None,execution=None,
                 path=None,global_path=None,ht_summary=None,perception_scan=None,elevation_points=None)
        if j==n-1:
            r.update(dict.fromkeys(NAV))
            continue
        v,s,ht = nav[j],scan[j],topics['ht'][j]
        feedback, = [e for e in execution[ns] if e['nav_ack_ns']<ns and e['path_stamp_ns']<ns]
        check(feedback['state']==r['state'] and feedback['reason']==r['reason']
              and feedback.get('source_version')==r['source_version'] and feedback['nav_ack_ns']==r['nav_ack_ns']
              and feedback['path_stamp_ns']==r['source_plan_ns'] and all(door.aligned(q['entity_xyyaw'],pose)
              for q in execution[ns]),'execution readback')
        check(v['target']==v['requested_goal']==v['final_goal']==GOAL and v['prefix_profile']==profile
              and v['search_profile']=='baseline' and abs(v['remaining_goal_yaw']-r['yaw_error_rad'])<1e-8
              and v['untraversed_cells']==topics['untraversed'][j]['marked_cells']
              and s['source']=='sim' and s['frame']==r['frame'] and s['ns']==ns and s['points']==r['points']
              and s['measured']==ht['me'] and s['scored']==ht['all_eight_valid'] and s['hard']==ht['hard']
              and s['fresh']==ht['fresh'] and s['varying']==ht['direction_varies'],'sensor and navigation')
        fields = {k:v.get(k) for k in NAV}
        r.update(**fields,execution=execution[ns],waypoint=feedback['waypoint'],
                 perception_scan={k:x for k,x in s.items() if not k.endswith(('_ms','_bytes'))},
                 path=topics['path'][j],global_path=topics['global_path'][j],ht_summary=ht,
                 elevation_points=topics['elevation'][j]['points'])
        if v.get('probe_proof'):
            r['probe_proof'] = v['probe_proof']
    check(max(step_errors)<2e-7 and max(turn_errors)<1e-7,'motion mismatch')
    c.update(max_step_error_m=max(step_errors),max_turn_error_rad=max(turn_errors),
             actions=dict(Counter(r['action'] for r in frames[1:])),
             first_motion_frame=next(r['frame'] for r in frames if r['signed_m'] or r['turn_rad']),
             first_translation_frame=next(r['frame'] for r in frames if r['signed_m']))
    terminal(run,nav)
    if profile=='sensor':
        run['wire'] = wire(folder,run,nav)
    verdict = read(folder/'verdict.json')
    check(verdict['run']==run['name'] and verdict['frames']==n and verdict['reports']==len(nav)
          and verdict['arrival']==run['passage']['arrival'] and verdict['reports_by_status']==c['statuses']
          and verdict['moving_frames']==c['moving_steps'] and verdict['terminal_readback_stationary']
          and verdict['missing_status']==[n*TICK] and verdict['authorized_motion'],'aggregate crosscheck')
    return run


def provenance(probe,sensor):
    loc = read(SENSOR/'location.json')
    installed = read(SENSOR/'installed.json')
    f = read(FROZEN)
    sources = [read(d/'sources.json') for d in (PROBE,SENSOR)]
    a,b = sources
    changed = sorted(k for k in set(a)|set(b) if a.get(k)!=b.get(k))
    executor = 'src/scout_sim/scripts/execute_path.py'
    check(loc['archive']==str(SENSOR) and loc['trial']==sensor['name'] and loc['reference']==probe['name']
          and loc['source_snapshot']==str(FROZEN) and loc['domain']==77
          and installed['frozen_sha256']==digest(FROZEN)=='fb1bda0fa07cccbd3991477fe88c8eba580a0c8c07f3d0b2c03112b8855403c4'
          and f['commit']==installed['commit'] and f['source_count']==len(f['source_sha256'])
          and f['installed_count']==len(f['installed_sha256'])
          and all(f['source_sha256'][k]==v for k,v in b.items())
          and all(f['installed_sha256'][k]==v for k,v in installed['installed'].items())
          and a[executor]==b[executor]=='2cb33d8cdae48c2853ade24d07d4cdcca00842f5810604f9bd91ba8693a189ef'
          and installed['reference']==probe['command'][:-1] and installed['trial_command_without_record']==sensor['command'][:-1]
          and probe['command'][:-2]==sensor['command'][:-2] and probe['perception']==sensor['perception']
          and probe['sweep']['mesh_sha256']==sensor['sweep']['mesh_sha256']
          and f['same_binary']==installed['simulator_binary_matches_old'],'source or launch identity')
    return dict(commit=f['commit'],frozen_sha256=digest(FROZEN),source_count=f['source_count'],
                installed_count=f['installed_count'],changed_source_entries=changed,executor_sha256=a[executor],
                simulator_source_matches=all(f['simulator_source_matches'].values()),same_simulator_binary=f['same_binary'],
                section_matches=f['section_matches'],same_resolved_dependencies=f['same_resolved_dependencies'],
                same_perception_configuration=True,same_scene_mesh=True,
                same_command_except_profile_and_record=True)


def compare(probe,sensor,identity):
    pairs = list(zip(probe['frames'],sensor['frames']))
    shared = [(a,b) for a,b in pairs if a['complete_tick'] and b['complete_tick']]
    check(all(a['stamp_ns']==b['stamp_ns'] for a,b in pairs) and shared==pairs[:-1],'shared stamps')
    def first(rows,test):
        return next((a['frame'] for a,b in rows if test(a,b)),None)
    stages = dict(decision=DECISION,command=('signed_m','turn_rad'),entity=('x','y','z','yaw'),xy=('x','y'),
                  authorization=('source_plan_ns','nav_ack_ns','source_version'),controller=('state','reason'),
                  translation=('signed_m',),movement=('delta_xyyaw',),cloud=('points','cloud_sha256'),
                  sensor=('points','cloud_sha256','ht_sha256','odom_sha256','perception_scan'),
                  target=('target','requested_goal','final_goal'))
    for k in (*NAV,*DECISION,'x','y','z','yaw','odom_xyyaw','action','state','reason','execution','waypoint',
              'path','global_path','signed_m','turn_rad','cloud_sha256','points','ht_sha256','odom_sha256',
              'ht_summary','elevation_points','perception_scan','measured_m2','remaining_goal_m'):
        stages.setdefault(k,(k,))
    physical = set(door.POSE+door.COMMAND+('odom_xyyaw','delta_xyyaw','state','reason','action','points','cloud_sha256'))
    exact = {}
    for k,keys in stages.items():
        rows = pairs if set(keys)<=physical else shared
        exact[k] = first(rows,lambda a,b:any(a[key]!=b[key] for key in keys))
    material = {}
    for k,criterion in {
        'xy':lambda a,b:dist(a['odom_xyyaw'][:2],b['odom_xyyaw'][:2])>EPS_M,
        'yaw':lambda a,b:abs(wrapped(a['yaw'],b['yaw']))>EPS_RAD,
        'signed_m':lambda a,b:abs(a['signed_m']-b['signed_m'])>EPS_M,
        'turn_rad':lambda a,b:abs(a['turn_rad']-b['turn_rad'])>EPS_RAD,
        'translation':lambda a,b:dist(a['delta_xyyaw'][:2],b['delta_xyyaw'][:2])>EPS_M,
        'rotation':lambda a,b:abs(wrapped(a['delta_xyyaw'][2],b['delta_xyyaw'][2]))>EPS_RAD,
    }.items():
        material[k] = first(pairs,criterion)
    for k,fields in (('command',('signed_m','turn_rad')),('entity',('xy','yaw')),('motion',('translation','rotation'))):
        material[k] = min((material[t] for t in fields if material[t] is not None),default=None)
    for k in ('action','decision','path','global_path','cloud','ht_sha256','odom_sha256','sensor','execution','target'):
        material[k] = exact[k]
    prefix = min(exact[k] for k in ('sensor','entity','command','movement'))-1
    prefix_checks = {}
    for k in ('sensor','entity','command','movement','authorization','controller','execution','target'):
        series = [[{field:r[field] for field in stages[k]} for r in run['frames'][:prefix]] for run in (probe,sensor)]
        prefix_checks[k] = dict(equal=series[0]==series[1],probe_sha256=door.canonical_sha(series[0]),
                                sensor_sha256=door.canonical_sha(series[1]))
    archived = read(SENSOR/'comparison.json')
    mapping = {'/scout/odom.cdr':'odom_sha256','/scout/ht.cdr':'ht_sha256'}
    check(archived['reference']==probe['name'] and archived['trial']==sensor['name']
          and archived['source_changes']==identity['changed_source_entries'] and archived['compared_commands']==len(shared)
          and archived['continuous_identical_raw_pairs']==prefix and archived['first_choice_divergence']==exact['decision']
          and all(exact[mapping.get(k,k.split('.')[-1])]==v for k,v in archived['first_differences'].items()),
          'archived and independent differences disagree')
    keep = ('frame','stamp_ns','x','y','yaw','source_version','signed_m','turn_rad','action','delta_xyyaw',
            'status','prefix_source','planned_end','path_poses','path_m','word','ingress','waypoint','points',
            'cloud_sha256','ht_sha256','odom_sha256','distance_to_goal_m','yaw_error_rad','next_target_xyyaw')
    def focus(run,i):
        row = run['frames'][i-1]
        out = {k:row[k] for k in keep if k in row}
        out['next_readback'] = ({k:run['frames'][i][k] for k in ('frame','source_version','action','signed_m','turn_rad')}
                                if i<len(run['frames']) else None)
        return out
    selected = sorted(set(range(exact['decision']-2,material['motion']+2))|
                      set(range(sensor['checks']['last_motion_frame']-2,len(pairs)+1)))
    return dict(first_difference_frame=exact,first_material_difference_frame=material,
                paired_frames=len(pairs),paired_navigation_frames=len(shared),paired_raw_frames=len(shared),
                unpaired_probe_entities=[len(pairs)+1,len(probe['frames'])],
                unpaired_probe_navigation=[len(shared)+1,probe['checks']['navigation_reports']],
                same_decisions_through_frame=exact['decision']-1,identical_sensor_prefix_frames=prefix,
                identical_motion_prefix_frames=material['motion']-1,prefix_checks=prefix_checks,
                first_different_command_source_version=material['command']-1,
                control_distance_tolerance_m=EPS_M,control_yaw_tolerance_rad=EPS_RAD,
                archived_first_differences_verified=len(archived['first_differences']),
                focus={str(i):dict(probe=focus(probe,i),sensor=focus(sensor,i)) for i in selected},
                terminal_distance_delta_sensor_minus_probe_m=sensor['checks']['remaining_m']-probe['checks']['remaining_m'])


def audit():
    probe=load(PROBE,'probe')
    sensor=load(SENSOR,'sensor')
    identity=provenance(probe,sensor)
    comparison=compare(probe,sensor,identity)
    for run,folder in ((probe,PROBE),(sensor,SENSOR)):
        check(all(digest(folder/k)==v for k,v in run['input_sha256'].items()),'archive changed while checking')
    return dict(probe=probe,sensor=sensor,comparison=comparison,provenance=identity,tick_ns=TICK,goal_xyyaw=GOAL,
                scope='两轮室内仿真，按 100 ms 仿真戳配对。第 v 帧的导航决定第 v+1 帧运动。'
                      '实质运动差采用执行器的 10 微米、1 微弧度阈值，原始值与散列另外精确比较。'
                      '点云按载荷散列及点数核对。两轮均逐包核对 HT 和里程 CDR，只有 sensor01 另存完整路径和导航状态原文。'
                      '末帧保留实体、里程和点云摘要，不计为新 HT、路径或导航决策。未重跑仿真、感知、规划或几何求交。'
                      '候选结果是记录中的搜索结论，未指定唯一拒绝原因。版本和仿真二进制有差异，不能推断单一因果。')


if __name__=='__main__':
    report = audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(report['comparison']['first_material_difference_frame'])
    for key in ('probe','sensor'):
        checks=report[key]['checks']
        print(key,checks['rejected_range'],checks['stationary_readback_range'],checks['remaining_m'])
    print(OUT,digest(OUT))
