"""Offline comparison of the sealed Garage probe and ingress trials.

From scout_ws: python3 -B tools/inspect_scout/ingress_run.py
audit() never writes. The CLI writes only evidence/visual/ingress_run.json.
No ROS, simulation, planning, geometry intersection or GPU imports.
"""
from collections import Counter
from difflib import unified_diff
import gzip
from hashlib import sha256
import json
from math import atan2, cos, dist, hypot, pi, remainder, sin, tau
import shlex

if __package__:
    from . import grade_run as g, grade_seal as seal
    from .real667_run import Reader
else:
    import grade_run as g
    import grade_seal as seal
    from real667_run import Reader


ROOT,BASE,WS = g.ROOT,g.NEW,seal.WS
STUDY = ROOT/'ingress_protocol_01'
OUT = ROOT.parent/'visual/ingress_run.json'
PREFLIGHT = '84add7fc100f1179b2e8c6fbe9c870e1bd3adc7edb94b5638dbafeeb6fdbb705'
ENGINE = 'scout_navigation/engine.py'
WINDOW = range(167,174)
CHANNELS = ('ht','path','odom','navigation_status','execution_status')
FILES = g.FILES+('protocol_check.json','timing.json')
STAGES = dict(cloud=('points','cloud_sha256'),odometry=('odom_xyz','odom_xyzw','odom_xyyaw'),
              entity=('x','y','z','roll','pitch','yaw','entity_xyzw','map_x','map_y'),
              command=('signed_m','turn_rad'),authorization=('nav_ack_ns','source_version','source_plan_ns'),
              controller=('state','reason'),ht_cdr=('ht_sha256',),lane_payload=('lane_payload_sha256',),
              beam_samples=('beam_samples_sha256',),grid_root=('grid_root',),
              route=('status','ok','revalidated','intermediate','prefix_source','planned_end','path_poses',
                     'ingress','word','terminal_word','why','at_final_goal'),
              path_summary=('path',),global_path_summary=('global_path',),navigation_status=('nav_digest',),
              execution=('execution',),waypoint=('waypoint',),translation=('delta_xyz',),position=('x','y','z'),
              target=('target','requested_goal','final_goal'),action=('action',),heading=('yaw',),
              next_target=('next_xy','next_yaw'),heading_error=('remaining_goal_yaw',),
              next_yaw_error=('next_yaw_error_rad',),goal_message=('goal',),goal_z=('goal_z',))
check,read,digest = g.check,g.read,g.digest


def canonical(obj):
    return sha256(json.dumps(obj,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def normalized(files):
    out = {k.split('/pinned/')[-1]:v for k,v in files.items()}
    check(len(out)==len(files)==47,'runtime ledger aliases or incorrect extent')
    return out


def frozen():
    check(digest(STUDY/'preflight.json')==PREFLIGHT,'ingress preflight changed')
    pre = read(STUDY/'preflight.json')
    p = pre['protocol']
    base = read(BASE/'manifest.json')
    before = read(BASE/'pinned/identity.json')
    plan = read(BASE/'four_arm_plan.json')
    check(digest(BASE/'four_arm_plan.json')==g.PLAN_SHA and digest(BASE/'manifest.json')==p['protocol_sha256']
          ==plan['protocol_sha256'] and digest(BASE/'pinned/identity.json')==plan['identity_sha256']
          and before['revision']==p['pinned_revision'] and digest(BASE/'released.json')==pre['baseline_release_sha256']
          and digest(STUDY/'pinned/run.sh')==p['launcher_sha256']
          and digest(seal.EXPERIMENT/'capture_ingress.py')==pre['observer_sha256']
          and digest(seal.EXPERIMENT/'prepare_ingress.py')==pre['guard_sha256'],'version or baseline release')
    old,new = BASE/'pinned'/ENGINE,STUDY/'pinned'/ENGINE
    delta = ''.join(unified_diff(old.read_text().splitlines(True),new.read_text().splitlines(True),
                                 'a/'+ENGINE,'b/'+ENGINE))
    stable = ROOT.parent/'navigation/grade_candidate/stable'
    check(digest(old)==p['old_engine_sha256'] and digest(new)==p['new_engine_sha256']==digest(stable/'engine.py')
          and sha256(delta.encode()).hexdigest()==p['patch_sha256']==digest(stable/'ingress.patch')
          and p['changed_files']==['src/scout_navigation/'+ENGINE],'base-to-candidate patch')
    expected = dict(before['files'])
    check(all(digest(BASE/'pinned'/k)==v for k,v in expected.items()),'original probe modules')
    expected[ENGINE] = p['new_engine_sha256']
    actual = {str(k.relative_to(STUDY/'pinned')):digest(k) for k in (STUDY/'pinned').glob('scout_*/*') if k.is_file()}
    check(expected==actual and actual['scout_perception/mapper.json']==p['mapper_sha256']
          and p['assets_sha256']==base['assets_sha256'],'unexpected overlay or assets')
    artifacts = {}
    for d in ('down','up'):
        name = d+'_probe.json'
        prev = read(BASE/'pinned_checks'/name)
        case = read(STUDY/name)
        old_files,new_files = normalized(prev['source_sha256']),normalized(p['runtime_sha256'])
        check(digest(STUDY/name)==pre['prepared_sha256'][d] and
              case==dict(prev,source_sha256=p['runtime_sha256']) and
              {k for k in set(old_files)|set(new_files) if old_files.get(k)!=new_files.get(k)}=={ENGINE}
              and case['arguments']==p['proposed'][d]['arguments']
              and case['planner_parameters']==p['proposed'][d]['planner_parameters']
              and case['arguments']['prefix_profile']=='probe','preparation drift '+d)
        artifacts[d] = digest(STUDY/(d+'_launch.bash'))
    return pre,dict(preflight_sha256=PREFLIGHT,baseline_release_sha256=pre['baseline_release_sha256'],
                    base_revision=p['pinned_revision'],old_engine_sha256=p['old_engine_sha256'],
                    new_engine_sha256=p['new_engine_sha256'],patch_sha256=p['patch_sha256'],
                    changed_runtime_files=[ENGINE],runtime_files=47,overlay_files=len(actual),
                    assets_sha256=p['assets_sha256'],observer_sha256=pre['observer_sha256'],
                    prepared_sha256=pre['prepared_sha256'],launch_archive_sha256=artifacts)


def clean(r):
    return {k:v for k,v in r.items() if k not in ('received_ns','wall_ns','planner_ms','map_ms')}


def wrapped(a,b):
    return remainder(a-b,tau)


def close_command(row,prev):
    d,a = row['signed_m'],row['turn_rad']
    check(row['nav_ack_ns']==prev['stamp_ns'] and row['source_version']==prev['frame']
          and not (d and a) and abs(d)<=.0600001 and abs(a)<=.1200001,'out-of-range or stale command')
    if d or a:
        check(prev['ok'] and prev['path_poses'] and row['source_plan_ns']==prev['stamp_ns']
              and row['state']=='tracking' and row['cloud_sha256']!=prev['cloud_sha256'],'unapproved motion')
    delta = [row[k]-prev[k] for k in ('x','y','z')]
    yaw,pitch = prev['yaw'],prev['pitch']
    expected = [d*cos(yaw)*cos(pitch),d*sin(yaw)*cos(pitch),-d*sin(pitch)]
    err,ang = dist(delta,expected),abs(wrapped(row['yaw']-yaw,a))
    check(err<2e-6 and ang<1e-7,'measured motion disagrees with command')
    return delta,err,ang


def load(name,pre,offsets):
    d = name.split('_')[1]
    fixed = name==pre['protocol']['proposed'][d]['run']
    root = ROOT/name
    hashes = {k:digest(root/k) for k in FILES}
    config,result,sweep,beams,receipt,timing = (read(root/k) for k in FILES[4:8]+FILES[9:])
    if fixed:
        p = pre['protocol']
        check(config['code_sha256']==p['runtime_sha256'] and config['assets_sha256']==p['assets_sha256']
              and config['arguments']==p['proposed'][d]['arguments'] and config['domain_id']==79
              and config['localhost_only'] and config['mode']=='navigation','runtime mismatch '+name)
    else:
        g.identity(name,config,False,d,'probe')
    text = (root/'finish.log').read_text().strip()
    log = (root/'process.log').read_text()
    pids,model,scans = g.process(log,text)
    finish = json.loads(text.removeprefix('GARAGE_DONE '))
    track = list(map(json.loads,(root/'trajectory.jsonl').read_bytes().splitlines()))
    lane = (root/'lane.bin').read_bytes()
    n = len(track)
    stamps = [t['stamp_ns'] for t in track]
    latest = stamps[-1]
    check(stamps==[i*g.TICK for i in range(1,n+1)] and 0<n<=320 and not finish['hold']
          and n==len(scans)==finish['frames']==result['frames']==result['matched_sensor_map_path_status_frames']
          ==sweep['poses']==beams['frames']==timing['frames'] and len(lane)==n*g.STRIP
          and latest==finish['stamp_ns']==finish['nav_ack_ns']==result['simulation_ns']
          and result['feedback_intervals']==n-1 and result['finished']==finish['reason']
          and (finish['reason']=='at_final_goal' if finish['at_final_goal'] else finish['reason']=='frame_limit' and n==320)
          and sweep['checked_stamp_range_ns']==[g.TICK,latest],name+' time span')
    check(all(obj['trajectory_sha256']==hashes['trajectory.jsonl'] for obj in (result,sweep,beams))
          and result['navigation_sha256']==hashes['navigation.jsonl']
          and sweep['mesh_sha256']==beams['mesh_sha256']==config['assets_sha256']['garage_dae']
          and beams['table_sha256']==config['assets_sha256']['rays'] and timing['profile']==model
          and timing['input_sha256']==dict(perception_log=hashes['process.log'],navigation_jsonl=hashes['navigation.jsonl'])
          and len(timing['events'])==n,name+' input digests')
    binding = dict(run=name,frames=n,reason=finish['reason'],at_final_goal=finish['at_final_goal'],
                   pids_started_and_finished_cleanly=pids,process_log_sha256=hashes['process.log'],
                   run_sha256=hashes['run.json'],finish_sha256=hashes['finish.log'])
    check(all(receipt[k]==v for k,v in binding.items()),'process binding '+name)
    profile = receipt['profile' if fixed else 'profile_check']
    check(profile==dict(run=name,frames=n,direction=d,prefix_profile='probe',matches_preparation=True,
                        run_sha256=hashes['run.json'],navigation_sha256=hashes['navigation.jsonl']),name+' profile')
    if not fixed:
        baseline, = [r for r in read(BASE/'released.json')['runs'] if r['run']==name]
        check(baseline==binding,'baseline release '+name)
    raw = (root/'navigation.jsonl').read_bytes()
    obs,execution = g.topics(raw,stamps)
    events = list(map(json.loads,raw.splitlines()))
    globals_ = [e for e in events if e['topic']=='global_path']
    check(Counter(e['topic'] for e in events)==dict.fromkeys(
          (*g.TOPICS,'global_path','roadmap','exploration_targets'),n)|{'execution_status':2*n},'topic totals')
    check([e['stamp_ns'] for e in globals_]==stamps and all(e['frame']=='map' for e in globals_),'global path clock')
    sign = 1 if d=='down' else -1
    offset,goal = [40.,39. if sign==1 else 49.,0.],[0.,10.*sign,sign*pi/2]
    frames,actions = [],Counter()
    xy = xyz = reverse = rotation = max_pos = max_ang = 0.
    for i,(t,scan,global_path) in enumerate(zip(track,scans,globals_,strict=True),1):
        ns = t['stamp_ns']
        cloud,odom,elev,ht,path,target,v,untr = (obs[k][ns] for k in g.TOPICS)
        tag = f'{name} v{i}'
        pos = g.pose_check(t,odom,offset,tag)
        pose = [*pos[:2],t['yaw']]
        _,up,minimum = g.axes(t)
        prior,current = execution[ns]
        check(up[2]>0 and up[1]>0 and abs(up[0])<.001
              and prior['path_stamp_ns']==t['source_plan_ns'] and prior.get('source_version')==t['source_version']
              and prior['state']==t['state'] and prior['reason']==t['reason']
              and current['path_stamp_ns']==ns and current.get('source_version') is None
              and all(q['nav_ack_ns']==t['nav_ack_ns'] and dist(q['entity_xyyaw'],pose)<2e-7 for q in execution[ns]),
              tag+' execution receipt')
        check(v['version']==i and v['stamp_ns']==v['map_ns']==v['plan_ns']==ns
              and v['search_profile']=='baseline' and v['prefix_profile']=='probe' and v.get('update_profile','full')=='full'
              and dist(v['measured_pose'][:3],pose)<2e-7 and v['target']==v['requested_goal']==v['final_goal']==goal
              and seal.close_pose([*target['xyz'][:2],target['yaw']],goal)
              and abs(dist(pos[:2],goal[:2])-v['remaining_goal_m'])<1e-8
              and abs(abs(wrapped(pose[2],goal[2]))-v['remaining_goal_yaw'])<1e-8,tag+' goal or navigation stamp')
        chunk = lane[(i-1)*g.STRIP:i*g.STRIP]
        g.strip_check(chunk,ht)
        check(scan['source']=='sim' and scan['frame']==i and scan['ns']==ns and len(bytes.fromhex(t['cloud_sha256']))==32
              and cloud['points']==t['points']==scan['points']>0 and timing['events'][i-1][:2]==[ns,t['points']]
              and elev['points']>0 and ht['resolution']==.04 and ht['me']==scan['measured']
              and ht['all_eight_valid']==scan['scored'] and ht['measured_union']==v['measured_cells']
              and v['prior_cells']==g.PRIOR and abs(v['measured_cells']*.0016-v['measured_m2'])<1e-8
              and untr['marked_cells']==v['untraversed_cells']<=v['measured_cells']
              and (not frames or frames[-1]['measured_cells']<=v['measured_cells']),tag+' sensor evidence')
        check(v['path_poses']==path['poses'] and (v['ok'] or not path['poses'])
              and abs(v['path_m']-path.get('length_xy_m',0))<=5.1e-6
              and v['executed_support_cells']==sum(v['executed_'+k+'_cells'] for k in ('prior','measured','unsupported'))
              and v['directional_gates']==v['prior_gates']+v['scored_gates']
              and (not v['ok'] or not (v['swept_unsupported_cells'] or v['swept_hard_cells'])),tag+' path or support')
        if path['poses']:
            check(seal.close_pose([*path['start'][:2],path['start_yaw']],pose)
                  and seal.close_pose([*path['end'][:2],path['end_yaw']],v['planned_end']),tag+' path endpoints')
        step,action = [0.,0.,0.],'scan'
        if not frames:
            check(not t['signed_m'] and not t['turn_rad'] and t['state']=='idle' and t['source_version'] is None
                  and t['nav_ack_ns']==t['source_plan_ns']==-1 and sign*t['pitch']>0
                  and dist(pose,[0.,0.,goal[2]])<1e-7,tag+' start')
        else:
            step,err,ang = close_command(t,frames[-1])
            max_pos,max_ang = max(max_pos,err),max(max_ang,ang)
            xy += hypot(*step[:2])
            xyz += hypot(*step)
            reverse += max(0.,-t['signed_m'])
            rotation += abs(t['turn_rad'])
            action = 'forward' if t['signed_m']>0 else 'reverse' if t['signed_m']<0 else 'pivot' if t['turn_rad'] else 'hold'
            actions[action] += 1
        frames.append(dict(frame=i,**{k:t[k] for k in g.TRAJ+('entity_xyzw','odom_xyyaw')},
                           **{k:v[k] for k in g.NAV+('target','final_goal','remaining_goal_yaw','ingress','terminal_word','grid_root')},
                           beam_samples_sha256=canonical(t['beams']),ht_sha256=ht['ht_sha256'],
                           lane_sha256=ht['lane_sha256'],lane_payload_sha256=sha256(chunk[40:]).hexdigest(),
                           ht_all_eight_valid=ht['all_eight_valid'],nav_digest=canonical(clean(v)),execution=execution[ns],
                           path=clean(path),global_path=clean(global_path),goal=clean(target),goal_z=target['xyz'][2],
                           waypoint=prior['waypoint'],
                           next_xy=path.get('next_xy'),next_yaw=path.get('next_yaw'),
                           next_yaw_error_rad=wrapped(path['next_yaw'],pose[2]) if 'next_yaw' in path else None,
                           action=action,delta_xyz=step,progress_m=sign*t['map_y'],xy_path_m=xy,executed_m=xyz,
                           cumulative_reverse_m=reverse,prism_min_xy_m=minimum,
                           previous_ok=frames[-1]['ok'] if frames else None))
    last = frames[-1]
    dz = last['z']-frames[0]['z']
    conflicts = [r['stamp_ns'] for r in frames if r['executed_hard_cells'] or r['executed_unsupported_cells']]
    arrived = bool(last['at_final_goal'] and finish['at_final_goal'] and last['remaining_goal_m']<1e-5
                   and last['remaining_goal_yaw']<1e-5)
    passed = bool(arrived and not conflicts and sweep['ok'] and beams['ok'] and last['prism_min_xy_m']>3
                  and last['executed_prior_cells']==0)
    check(finish['map_xyz']==last['odom_xyz']==result['final_map_xyz'] and result['target']==goal
          and dist(finish['rpy'],[last[k] for k in ('roll','pitch','yaw')])<1e-7
          and all(abs(x-y)<1e-7 for x,y in ((result['distance_3d_m'],xyz),(sweep['distance_m'],xyz),
                  (result['delta_z_m'],dz),(sweep['delta_z_m'],dz),(sweep['absolute_turn_rad'],rotation),
                  (result['remaining_m'],last['remaining_goal_m']),(result['remaining_yaw_rad'],last['remaining_goal_yaw'])))
          and result['states']==Counter(q['status'] for q in frames) and result['audit_complete']
          and result['executed_conflict_or_unsupported_ns']==conflicts and result['arrived']==arrived
          and result['mission_passed']==passed and result['beams_ok']==beams['ok'] and result['sweep_ok']==sweep['ok']
          and result['beam_samples_checked']==beams['checked_hits'],name+' summary')
    for f in root.glob('ht_*.cdr.gz'):
        ns = int(f.name[3:].split('.')[0])
        check(sha256(gzip.decompress(f.read_bytes())).hexdigest()==obs['ht'][ns]['ht_sha256'],'HT payload '+f.name)
        hashes[f.name] = digest(f)
    check(all(f'ht_{i*g.TICK}.cdr.gz' in hashes for i in (144,145,146) if i<=n),'missing retained HT')
    arm = dict(name=name,profile='probe',direction=d,cohort='ingress' if fixed else 'probe',frames=frames,
               input_sha256=hashes,finish=finish,result=result,perception=model,sweep=sweep,beams=beams,
               receipt=receipt,native_minus_map_xyz_m=offset,
               checks=dict(frames=n,feedback_intervals=n-1,actions=dict(actions),xy_path_m=xy,xyz_path_m=xyz,
                           reverse_m=reverse,rotation_rad=rotation,progress_m=last['progress_m'],delta_z_m=dz,
                           remaining_m=last['remaining_goal_m'],max_step_error_m=max_pos,max_yaw_error_rad=max_ang,
                           final_measured_m2=last['measured_m2'],arrived=arrived,mission_passed=passed))
    arm['checks'].update(seal.milestones(arm),**seal.geometry(track,arm,offsets))
    if fixed:
        arm['observer'] = verify_capture(d,arm,pre,obs,track)
    check(all(digest(root/k)==v for k,v in hashes.items()),'archive changed during audit '+name)
    return arm


def verify_capture(direction,arm,pre,obs,track):
    cap = STUDY/(direction+'_capture')
    root = ROOT/arm['name']
    ready,summary = read(cap/'ready.json'),read(cap/'summary.json')
    exit_path = STUDY/(direction+'_exit.json')
    closed = read(exit_path)
    receipt = arm['receipt']
    console = STUDY/(direction+'_console.log')
    output = console.read_text()
    header,_ = json.JSONDecoder().raw_decode(output)
    expected = pre['protocol']['proposed'][direction]
    files = [STUDY/'preflight.json',root/'run.json',root/'finish.log',root/'process.log',cap/'ready.json']
    check(header['sealed'] and header['changed']==pre['protocol']['changed_files'] and header['source_files']==47
          and header['engine_sha256']==pre['protocol']['new_engine_sha256']
          and output.count('GARAGE_OUTPUT '+str(root)+'\n')==1 and output.count((root/'process.log').read_text())==1
          and closed['hashes']=={str(k.relative_to(WS)):digest(k) for k in files}
          and closed['closed'] and closed['run']==arm['name']==expected['run'] and closed['exit']==0
          and closed['command']==shlex.split(expected['command']) and closed['finish']==arm['finish']
          and closed['pids']==receipt['pids_started_and_finished_cleanly'] and receipt['receipt_sha256']==digest(exit_path)
          and all(receipt[k]==closed[k] for k in ('started','ended','observer_pid','observer_exit')),
          'process, launcher or receipt')
    check(ready['ready'] and ready['pid']==closed['observer_pid'] and ready['domain']==79 and ready['localhost_only']
          and ready['script_sha256']==pre['observer_sha256'] and ready['versions']==list(WINDOW)
          and ready['topics']==['/scout/'+k for k in CHANNELS]
          and seal.utc(closed['started']).timestamp()<=track[0]['wall_ns']/1e9<=track[-1]['wall_ns']/1e9
          <=seal.utc(closed['ended']).timestamp() and all(a['wall_ns']<b['wall_ns'] for a,b in zip(track,track[1:])),
          'capture identity or wall clock')
    rows = list(map(json.loads,(cap/'records.jsonl').read_bytes().splitlines()))
    observer_log = STUDY/(direction+'_observer.log')
    check(json.loads(observer_log.read_text().split('READY '+str(cap)+'\n',1)[1])==summary
          and str(ready['pid']) not in closed['pids'].values(),'observer log or PID')
    check(summary==closed['observer_summary'] and summary['ok']==receipt['observer_window_complete']
          and summary['samples']==len(rows) and summary['records_sha256']==digest(cap/'records.jsonl')
          and summary['ok'] and closed['observer_exit']==0 and not summary['missing'] and not summary['duplicates']
          and summary['stop']=='window_closed' and set(summary['first_later_version'])==set(CHANNELS)
          and all(v>173 for v in summary['first_later_version'].values()),'observer coverage')
    counts = {str(i):dict.fromkeys(CHANNELS,0) for i in WINDOW}
    for rec in rows:
        i,k = rec['version'],rec['topic']
        check(i in WINDOW and k in CHANNELS and rec['stamp_ns']==i*g.TICK,'unexpected CDR stamp')
        counts[str(i)][k] += 1
        idx = counts[str(i)][k]
        filename = f'v{i:03}_{k}_{idx:02}.cdr.gz'
        check(rec['index']==idx and rec['file']==filename and digest(cap/filename)==rec['gzip_sha256'],'CDR file')
        raw = gzip.decompress((cap/filename).read_bytes())
        check(sha256(raw).hexdigest()==rec['cdr_sha256'] and len(raw)==rec['cdr_bytes'],'CDR serialized bytes')
        row = arm['frames'][i-1]
        reader = Reader(raw)
        if k.endswith('_status'):
            value = json.loads(reader.string())
            expected = obs[k][i*g.TICK] if k=='navigation_status' else row['execution'][idx-1]
            check(value==expected,'CDR status vs primary '+filename)
            continue
        check(reader.header()==(i*g.TICK,'map'),'invalid CDR header')
        if k=='ht':
            check(rec['cdr_sha256']==row['ht_sha256'],'HT subscription mismatch')
        elif k=='odom':
            check(reader.string()=='base_footprint' and reader.pose()==(tuple(row['odom_xyz']),tuple(row['odom_xyzw'])),
                  'odometry subscription mismatch')
        else:
            poses = []
            for _ in range(reader.u32()):
                check(reader.header()==(i*g.TICK,'map'),'waypoint stamp')
                point,(x,y,z,w) = reader.pose()
                poses.append([*point,atan2(2*(w*z+x*y),1-2*(y*y+z*z))])
            path = row['path']
            check(len(poses)==path['poses'] and (not poses or
                  (poses[0][:3]==path['start'] and poses[-1][:3]==path['end']
                   and abs(sum(dist(a[:2],b[:2]) for a,b in zip(poses,poses[1:]))-path['length_xy_m'])<1e-9))
                  and (len(poses)<2 or (poses[1][:2]==row['next_xy'] and
                  abs(wrapped(poses[1][3],row['next_yaw']))<1e-10)),'path subscription mismatch')
            row['captured_path_xyz_yaw'] = poses
    check(counts==summary['counts'] and all(v[k]==1 for v in counts.values() for k in CHANNELS[:-1])
          and all(v['execution_status']==len(arm['frames'][int(i)-1]['execution'])>0 for i,v in counts.items()),
          'CDR window or execution coverage')
    return dict(versions=list(WINDOW),samples=len(rows),counts=counts,receipt_sha256=digest(exit_path),
                records_sha256=summary['records_sha256'],summary_sha256=digest(cap/'summary.json'),
                console_sha256=digest(console),observer_log_sha256=digest(observer_log),
                observer_exit=closed['observer_exit'],closed=True)


def compare(a,b):
    rows = list(zip(a['frames'],b['frames']))
    check(a['perception']==b['perception'] and len(rows)>=169 and
          all(x['stamp_ns']==y['stamp_ns'] for x,y in rows),'paired extent or model')
    first,ranges,fields = {},{},{}
    for stage,keys in STAGES.items():
        diffs = []
        for x,y in rows:
            changed = [k for k in keys if x[k]!=y[k]]
            if changed:
                i = x['frame']
                if not diffs:
                    fields[stage] = changed
                if not diffs or diffs[-1][1]+1!=i:
                    diffs.append([i,i])
                else:
                    diffs[-1][1] = i
        ranges[stage] = diffs
        first[stage] = diffs[0][0] if diffs else None
    subset = ('cloud','odometry','entity','ht_cdr','beam_samples','authorization','command','translation',
              'target','heading','action','controller')
    prefix = {}
    for key in STAGES:
        vals = [[{k:r[k] for k in STAGES[key]} for r in run['frames'][:169]] for run in (a,b)]
        prefix[key] = dict(equal=vals[0]==vals[1],probe_sha256=canonical(vals[0]),ingress_sha256=canonical(vals[1]))
    fields_focus = ('frame','stamp_ns','map_x','map_y','z','yaw','action','delta_xyz','signed_m','turn_rad',
                    'grid_root','status','prefix_source','planned_end','word','ingress','path_poses','path_m',
                    'next_xy','next_yaw','next_yaw_error_rad','remaining_goal_yaw','remaining_goal_m',
                    'cloud_sha256','ht_sha256','source_version','nav_ack_ns','waypoint')
    def focus(arm,i):
        f = arm['frames']
        out = {k:f[i-1][k] for k in fields_focus}
        out['next_readback'] = ({k:f[i][k] for k in ('frame','action','signed_m','turn_rad','delta_xyz','yaw')}
                                if i<len(f) else None)
        return out
    execution_fields = sorted({k for x,y in rows for e,f in zip(x['execution'],y['execution'],strict=True)
                               for k in set(e)|set(f) if e.get(k)!=f.get(k)})
    details = sorted({162,*WINDOW,*[first[k] for k in ('grid_root','route','execution') if first[k]]})
    return dict(probe=a['name'],ingress=b['name'],paired_frames=len(rows),
                unpaired={r['name']:[len(rows)+1,len(r['frames'])] for r in (a,b) if len(r['frames'])>len(rows)},
                first_difference_frame=first,first_difference_fields=fields,different_ranges=ranges,
                prefix169=prefix,inputs_and_motion_equal_through_169=all(prefix[k]['equal'] for k in subset),
                input_and_motion_fields=list(subset),execution_messages_equal_through_169=prefix['execution']['equal'],
                execution_fields_different=execution_fields,
                focus={str(i):dict(probe=focus(a,i),ingress=focus(b,i)) for i in details if i<=len(rows)})


def crosscheck(d,pair,probe,candidate):
    path = STUDY/(d+'_comparison.json')
    if not path.is_file():
        return None
    data = read(path)['directions'][d]
    for label,run in (('probe',probe),('candidate',candidate)):
        recorded = data[label]
        check(recorded['run']==run['name'] and recorded['frames']==len(run['frames'])
              and all(run['input_sha256'][k]==v for k,v in recorded['file_sha256'].items()),'study inputs')
    check(data['paired_frames']==pair['paired_frames'] and len(data['stages'])==14
          and all(v['first_difference_v']==pair['first_difference_frame'][k]
                  and v['different_v_ranges']==pair['different_ranges'][k] for k,v in data['stages'].items()),
          'independent and archived stage comparisons disagree')
    return dict(sha256=digest(path),matching_stages=list(data['stages']),all_ranges_match=True)


def audit():
    pre,identity = frozen()
    offsets = seal.calibration()
    release = None
    runs,pending,invalid,comparisons = {},{},{},{}
    baseline = read(BASE/'released.json')
    check(baseline['GPU_use_released'] and baseline['lock_available'] and baseline['plan_sha256']==g.PLAN_SHA
          and [r['run'] for r in baseline['runs']]==list(seal.ORDER),'prior release')
    previous_end = seal.utc(baseline['observed_utc'])
    for d in ('down','up'):
        ref = f'grade10_{d}_probe_01'
        runs[ref] = load(ref,pre,offsets)
        name = pre['protocol']['proposed'][d]['run']
        root = ROOT/name
        cap = STUDY/(d+'_capture')
        required = [root/k for k in FILES]+[STUDY/(d+s) for s in ('_exit.json','_console.log','_observer.log')]+[
            cap/k for k in ('ready.json','summary.json','records.jsonl')]
        absent = [str(k.relative_to(ROOT)) for k in required if not k.is_file() or not k.stat().st_size]
        if absent:
            pending[name] = dict(missing=absent)
            continue
        try:
            trial = load(name,pre,offsets)
            check(previous_end<seal.utc(trial['receipt']['started']),'serial order violation')
            previous_end = seal.utc(trial['receipt']['ended'])
            pair = compare(runs[ref],trial)
            pair['archived_crosscheck'] = crosscheck(d,pair,runs[ref],trial)
            runs[name],comparisons[d] = trial,pair
        except seal.ERRORS as e:
            invalid[name] = str(e)
    path = STUDY/'released.json'
    if path.is_file() and not pending and not invalid:
        doc = read(path)
        checks = [runs[pre['protocol']['proposed'][d]['run']]['receipt'] for d in ('down','up')]
        check(doc['domain']==79 and doc['ROS_LOCALHOST_ONLY']==1 and doc['runs']==checks
              and doc['GPU_use_released'] and doc['lock_available'] and doc['preflight_sha256']==PREFLIGHT
              and seal.utc(doc['observed_utc'])>=previous_end,'release binding')
        release = dict(sha256=digest(path),observed_utc=doc['observed_utc'],closed=[q['run'] for q in doc['runs']])
    return dict(complete=not pending and not invalid and release is not None,runs=runs,comparisons=comparisons,
                pending=pending,invalid=invalid,release=release,release_pending=not path.is_file(),frozen=identity,
                scope='同向独立闭环按 100 ms 仿真戳配对，只比较共同长度，未配对尾段单列。'
                      'v 帧回读由 v−1 帧授权，v 帧路径影响下一帧。首差按记录值精确比较，剔除墙钟与处理耗时。'
                      '点云散列对应数据载荷，HT 散列对应订阅者序列化消息。执行回执另含航点索引，独立于实动与命令比较。'
                      '固定目标比较 x、y 和航向，另列目标消息高度差。旧组仅有路径摘要。新组仅在 v167–173 '
                      '另存五话题 CDR。归档核验未重算规划、完整地图或几何求交。')


if __name__=='__main__':
    report = audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('complete',report['complete'],'pending',list(report['pending']),'invalid',report['invalid'])
    for d,pair in report['comparisons'].items():
        print(d,pair['first_difference_frame'])
    print(OUT,digest(OUT))
    if report['invalid']:
        raise SystemExit(1)
