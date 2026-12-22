"""Offline Garage 10 m audit, using only the Python standard library.

From scout_ws: python3 -B tools/inspect_scout/grade_run.py
audit() is read-only. The CLI writes only evidence/visual/grade_run.json.
"""
from collections import Counter, defaultdict
import gzip
from hashlib import sha256
import json
from math import cos, degrees, dist, hypot, isfinite, pi, remainder, sin, tau
from pathlib import Path
import re
from statistics import median
from struct import unpack_from


ROOT = Path(__file__).resolve().parents[2]/'evidence/garage'
OLD, NEW = ROOT/'pair10_frozen', ROOT/'probe_protocol_01'
OUT = ROOT.parent/'visual/grade_run.json'
PLAN_SHA = '7eb5dcda187ccc035d3d09079a090e3c45c94132567f914435af4de6ef84d992'
TICK, LIMIT, STRIP = 100_000_000, 320, 8484
PRIOR = sum((4*abs(i)+2)**2 + (4*abs(j)+2)**2 <= 300**2
            for i in range(-75,76) for j in range(-75,76))
HISTORICAL = ('grade10_down_01','grade10_up_01')
TOPICS = ('points','odom','elevation','ht','path','goal','navigation_status','untraversed')
FILES = ('trajectory.jsonl','navigation.jsonl','process.log','finish.log','run.json','result.json',
         'sweep.json','beams.json','lane.bin')
TRAJ = ('stamp_ns','x','y','z','map_x','map_y','roll','pitch','yaw','odom_xyz','odom_xyzw',
        'state','reason','signed_m','turn_rad','source_version','nav_ack_ns','source_plan_ns',
        'points','cloud_sha256')
NAV = ('status','why','ok','at_final_goal','path_m','path_poses','intermediate','prefix_source',
       'planned_end','remaining_goal_m','requested_goal','prior_gates','scored_gates','measured_cells',
       'measured_m2','untraversed_cells','word','revalidated','executed_support_cells',
       'executed_measured_cells','executed_prior_cells','executed_prior_only_m2','executed_hard_cells',
       'executed_unsupported_cells','executed_expired_prior_cells')


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def near(x,y,tol=1e-7):
    return abs(x-y) <= tol


def protocol():
    plan = read(NEW/'four_arm_plan.json')
    meta, identity, hand = (read(NEW/f) for f in ('manifest.json','pinned/identity.json','cpu_handoff.json'))
    previous = read(OLD/'manifest.json')
    check(digest(NEW/'four_arm_plan.json') == PLAN_SHA and
          digest(NEW/'manifest.json') == plan['protocol_sha256'] == identity['source_manifest_sha256'] ==
          hand['manifest_sha256'] and plan['identity_sha256'] == hand['identity_sha256'] ==
          digest(NEW/'pinned/identity.json') and digest(NEW/'cpu_handoff.json') == plan['cpu_handoff_sha256']
          and plan['localhost_only'] and plan['domain'] == 79, 'four-arm plan or handoff changed')
    prep = meta['preparations']
    check(previous['revision'] == meta['previous_revision'] and digest(OLD/'manifest.json') == prep['previous_pair']
          and digest(ROOT/'pair10_report.json') == prep['previous_report']
          and digest(OLD/'run_pair.sh') == previous['launcher_sha256']
          and digest(NEW/'pinned/run.sh') == identity['launcher_sha256'], 'historical manifest or launcher')
    for folder,entries in ((OLD/'scout_navigation',previous['frozen_navigation_modules']),
                           (NEW/'pinned',identity['files'])):
        for key,value in entries.items():
            check(digest(folder/key) == value, 'frozen module mismatch '+key)
    for arm in plan['arms']:
        check(digest(NEW/arm['preflight']) == prep[Path(arm['preflight']).stem], 'preflight changed')
    return dict(arms=[a['run'] for a in plan['arms']], plan_sha256=PLAN_SHA, protocol_sha256=plan['protocol_sha256'],
                previous_revision=previous['revision'], pinned_revision=identity['revision'],
                historical_manifest_sha256=prep['previous_pair'], identity_sha256=plan['identity_sha256'],
                cpu_handoff_sha256=plan['cpu_handoff_sha256'], scope=plan['scope'])


def identity(name, manifest, old, direction, profile):
    pre = ROOT/f'preflight_10m_{direction}.json' if old else NEW/f'{direction}_{profile}.json'
    cfg = read(pre)
    meta = read(NEW/'manifest.json')
    if old:
        check(digest(ROOT/name/'run.json') == meta['preparations'][direction+'_original']
              and cfg['source_sha256'] == read(OLD/'manifest.json')['registered_files'], name+' historical identity')
    def deployed(key):
        parts = Path(key).parts
        if len(parts) == 4 and parts[0]=='src' and parts[1]==parts[2]:
            if old and parts[1]=='scout_navigation':
                return 'evidence/garage/pair10_frozen/'+'/'.join(parts[-2:])
            if not old and parts[1] in ('scout_navigation','scout_perception','scout_bringup'):
                return 'evidence/garage/probe_protocol_01/pinned/'+'/'.join(parts[-2:])
        return key
    expected = {deployed(k):h for k,h in cfg['source_sha256'].items()}
    check(manifest['code_sha256']==expected and manifest['assets_sha256']==meta['assets_sha256']
          and manifest['arguments']==cfg['arguments'] and cfg['fixed_start_prior_cells']==PRIOR
          and cfg['max_frames']==LIMIT and cfg['strip_bytes_per_frame']==STRIP and cfg['direction']==direction
          and manifest['domain_id']==79 and manifest['localhost_only'] and manifest['mode']=='navigation'
          and manifest['arguments'].get('prefix_profile','progress')==profile, name+' run identity')
    return digest(pre)


def process(log, finish):
    starts = re.findall(r'^\[INFO\] \[([^]]+)\]: process started with pid \[(\d+)\]',log,re.M)
    stops = re.findall(r'^\[INFO\] \[([^]]+)\]: process has finished cleanly \[pid (\d+)\]',log,re.M)
    check(sorted(starts)==sorted(stops) and len(starts)==len(set(p for _,p in starts))==5
          and {k for k,_ in starts}=={'planner-2','perception-3','python3-1','gzserver-4','python3-5'}
          and finish.startswith('GARAGE_DONE ') and log.count(finish)==1, 'process or final receipt')
    events = [json.loads(s.split('[scout_perception]: ',1)[1]) for s in log.splitlines()
              if '[scout_perception]: {' in s]
    model, = [e for e in events if 'weight_sha256' in e]
    hand = read(NEW/'cpu_handoff.json')
    check(model['weight_sha256']==hand['weight_sha256'] and model['mapper_profile']==hand['mapper_sha256']
          and model['variance_profile']=='cmu' and model['terrain_profile']=='local_plane', 'perception identity')
    scans = [e for e in events if 'process_publish_ms' in e]
    return dict(starts), model, scans


def topics(raw, stamps):
    series = {k:{} for k in TOPICS}
    execution = defaultdict(list)
    for e in map(json.loads,raw.splitlines()):
        k,r = e['topic'],e.get('result',e)
        check(k!='goal_pose' and 'error' not in e,'external goal or error')
        if k=='execution_status' and r['sync_nav'] and r['scene']=='garage':
            execution[r['stamp_ns']].append(r)
        if k not in series:
            continue
        ns = r['stamp_ns']
        check(ns not in series[k] and (k=='navigation_status' or r['frame']=='map'),k+' duplicate or wrong frame')
        series[k][ns] = r
    for k,v in {**series,'execution_status':execution}.items():
        check(sorted(v)==stamps,'missing or extra stamps '+k)
    return series,execution


def axes(t):
    """Rz Ry Rx columns. Project all eight padded body corners onto the radial axis."""
    r,p,y = (t[k] for k in ('roll','pitch','yaw'))
    sr,sp,sy,cr,cp,cy = sin(r),sin(p),sin(y),cos(r),cos(p),cos(y)
    forward = (cy*cp,sy*cp,-sp)
    side = (cy*sp*sr-sy*cr,sy*sp*sr+cy*cr,cp*sr)
    up = (cy*sp*cr+sy*sr,sy*sp*cr-cy*sr,cp*cr)
    x,y = t['map_x'],t['map_y']
    radius = hypot(x,y)
    projections = [(x*a[0]+y*a[1])/radius if radius else 0. for a in (forward,side,up)]
    u,v,w = projections
    minimum = max(0.,radius-.485*abs(u)-.37*abs(v)+min(0.,w))
    return forward,up,minimum


def pose_check(t,odom,offset,label):
    r,p,y = (t[k]/2 for k in ('roll','pitch','yaw'))
    sr,sp,sy,cr,cp,cy = sin(r),sin(p),sin(y),cos(r),cos(p),cos(y)
    q = (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)
    xyz = [t['map_x'],t['map_y'],t['z']]
    check(odom['xyz']==t['odom_xyz'] and odom['xyzw']==t['odom_xyzw']
          and dist(odom['xyz'],xyz)<2e-7 and dist(t['odom_xyyaw'],[*xyz[:2],t['yaw']])<2e-7
          and dist([t['x']-offset[0],t['y']-offset[1]],xyz[:2])<2e-7
          and all(min(dist(q,v),dist(q,[-a for a in v]))<1e-7 for v in (odom['xyzw'],t['entity_xyzw']))
          and t['position_error_m']<2e-7 and t['quaternion_error']<1e-7, label+' pose')
    return xyz


def strip_check(chunk,ht):
    ns,h,cx,cy,visible = unpack_from('<q32siiB',chunk)
    check(ns==ht['stamp_ns'] and h.hex()==ht['ht_sha256'] and sha256(chunk).hexdigest()==ht['lane_sha256']
          and [cx,cy]==[round(x/.04) for x in ht['center'][:2]] and visible==(-111<=cx<=111),
          'HT strip and serialized grid hash mismatch')


def refusal(root, hashes, frames, lane, sign):
    """Check the historical straight continuation at the first rejection, not the executed route."""
    f = read(root/'refusal.json')
    report = f['straight_centreline']
    i = f['frame']
    row = frames[i-1]
    chunk = lane[(i-1)*STRIP:i*STRIP]
    check(not row['ok'] and all(q['ok'] for q in frames[:i-1]) and row['status']==f['original_verdict']
          and row['ht_sha256']==f['ht_cdr_sha256'] and row['lane_sha256']==f['strip_sha256']
          and all(hashes['process.log' if k=='process_log' else k]==v for k,v in f['input_hashes'].items())
          and all(digest(root/'first_rejection'/k)==v for k,v in f['excerpt_hashes'].items())
          and chunk==(root/'first_rejection/strip.bin').read_bytes(), 'refusal excerpt mismatch')
    channel = 's2' if sign>0 else 's6'
    centre = unpack_from('<i',chunk,44)[0]
    j0,j1 = round(row['map_y']/.04),sign*250
    gates = sorted((j0+sign*12,j1+sign*12))
    missing,valid = [],[]
    for j in range(gates[0],gates[1]+1):
        k = j-centre+120
        check(0<=k<=240,'required gate outside recorded strip')
        flags = chunk[49+9*241+k]
        score = unpack_from('<f',chunk,49+19*241+4*(241*(2 if sign>0 else 3)+k))[0]
        scored = (flags & 14)==6
        check(scored==isfinite(score) and (not scored or 0<=score<=1), 'invalid score mask')
        if scored:
            valid.append(score)
        else:
            missing.append(j)
    check(report['required_gate_j']==gates and report['travel_channel']==channel and report['scored']==len(valid)
          and [g['local_j'] for g in report['missing']]==missing and min(valid)==report['min_current_valid_score'],
          'historical directional readings')
    return dict(frame=i,channel=channel,gate_range_j=gates,valid=len(valid),missing_j=missing,
                min_valid_score=min(valid),full_ht_retained=f['retained_complete_ht'],
                scope='仅核对首次拒绝时未执行的直行续段。无分值与低分分开，不能据此断定搜索拒绝的唯一原因。')


def load(name):
    old = name in HISTORICAL
    check(old or name in [a['run'] for a in read(NEW/'four_arm_plan.json')['arms']], 'unknown arm')
    direction = name.split('_')[1]
    sign = 1 if direction=='down' else -1
    profile = 'progress' if old else name.split('_')[2]
    offset,goal = [40.,39. if sign>0 else 49.,0.],[0.,sign*10.,sign*pi/2]
    root = ROOT/name
    raw = {k:(root/k).read_bytes() for k in FILES}
    hashes = {k:sha256(v).hexdigest() for k,v in raw.items()}
    manifest,result,sweep,beams = (json.loads(raw[k]) for k in FILES[4:8])
    pre_sha = identity(name,manifest,old,direction,profile)
    text = raw['finish.log'].decode().strip()
    pids,model,scans = process(raw['process.log'].decode(),text)
    finish = json.loads(text.removeprefix('GARAGE_DONE '))
    traj = list(map(json.loads,raw['trajectory.jsonl'].splitlines()))
    n = len(traj)
    stamps = [r['stamp_ns'] for r in traj]
    lane = raw['lane.bin']
    check(0<n<=LIMIT and stamps==[i*TICK for i in range(1,n+1)] and len(lane)==n*STRIP
          and n==result['frames']==result['matched_sensor_map_path_status_frames']==sweep['poses']==beams['frames']
          ==finish['frames']==len(scans) and result['feedback_intervals']==n-1 and not finish['hold']
          and stamps[-1]==result['simulation_ns']==finish['stamp_ns']==finish['nav_ack_ns']
          and result['finished']==finish['reason'] and (finish['reason']=='at_final_goal' if finish['at_final_goal']
          else finish['reason']=='frame_limit' and n==LIMIT), name+' terminal clock')
    check(all(v['trajectory_sha256']==hashes['trajectory.jsonl'] for v in (result,sweep,beams))
          and result['navigation_sha256']==hashes['navigation.jsonl']
          and sweep['checked_stamp_range_ns']==[TICK,n*TICK]
          and sweep['mesh_sha256']==beams['mesh_sha256']==manifest['assets_sha256']['garage_dae']
          and beams['table_sha256']==manifest['assets_sha256']['rays']
          and beams['checked_hits']==sum(len(t['beams']) for t in traj)==result['beam_samples_checked'],
          name+' record hashes or sampling')
    obs,execution = topics(raw['navigation.jsonl'],stamps)
    frames,counts,actions = [],Counter(),Counter()
    path = planar = reverse = rot = max_pose = max_yaw = 0.
    for i,(t,scan) in enumerate(zip(traj,scans,strict=True),1):
        ns = t['stamp_ns']
        cloud,odom,elevation,ht,route,target,v,untr = (obs[k][ns] for k in TOPICS)
        label = f'{name} v{i}'
        xyz = pose_check(t,odom,offset,label)
        pose = [*xyz[:2],t['yaw']]
        forward,up,minimum = axes(t)
        check(up[2]>0 and up[1]>0 and abs(up[0])<.001 and
              any(dist(q['entity_xyyaw'],pose)<2e-7 and q['nav_ack_ns']==t['nav_ack_ns']
                  and q['state']==t['state'] for q in execution[ns]),label+' grade normal or execution')
        check(v['version']==i and v['map_ns']==v['plan_ns']==ns and dist(v['measured_pose'][:3],pose)<2e-7
              and v['requested_goal']==v['final_goal']==goal and dist([*target['xyz'][:2],target['yaw']],goal)<1e-7
              and near(v['remaining_goal_m'],dist(goal[:2],pose[:2]))
              and near(abs(v['remaining_goal_yaw']),abs(remainder(t['yaw']-goal[2],tau)))
              and v['prefix_profile']==profile and v['search_profile']=='baseline',label+' time or goal')
        strip_check(lane[(i-1)*STRIP:i*STRIP],ht)
        check(scan['frame']==i and scan['ns']==ns and cloud['points']==t['points']==scan['points']>0
              and len(bytes.fromhex(t['cloud_sha256']))==32 and elevation['points']>0 and ht['resolution']==.04
              and scan['scored']==ht['all_eight_valid'] and scan['measured']==ht['me']
              and ht['measured_union']==v['measured_cells'] and v['prior_cells']==PRIOR
              and near(v['measured_m2'],v['measured_cells']*.0016)
              and untr['marked_cells']==v['untraversed_cells']<=v['measured_cells']
              and (not frames or v['measured_cells']>=frames[-1]['measured_cells']),label+' measurement')
        check(route['poses']==v['path_poses'] and (v['ok'] or not route['poses'])
              and near(route.get('length_xy_m',0),v['path_m'])
              and v['directional_gates']==v['prior_gates']+v['scored_gates']
              and v['executed_support_cells']==sum(v['executed_'+k+'_cells'] for k in ('prior','measured','unsupported'))
              and (not v['ok'] or v['swept_unsupported_cells']==v['swept_hard_cells']==0),label+' path or support')
        if route['poses']:
            check(dist(route['start'][:2],pose[:2])<2e-7 and dist(route['end'][:2],v['planned_end'][:2])<2e-7,
                  label+' path endpoints')
        d,a = t['signed_m'],t['turn_rad']
        action = 'scan'
        prev = frames[-1] if frames else None
        if not prev:
            check(not d and not a and dist(pose,[0,0,goal[2]])<1e-7 and t['state']=='idle'
                  and t['source_version'] is None and t['nav_ack_ns']==t['source_plan_ns']==-1
                  and sign*t['pitch']>0,label+' starting scan')
        else:
            action = 'forward' if d>0 else 'reverse' if d<0 else 'pivot' if a else 'hold'
            actions[action] += 1
            check(t['nav_ack_ns']==prev['stamp_ns'] and t['source_version']==i-1 and not (d and a)
                  and abs(d)<=.0600001 and abs(a)<=.1200001,label+' action or receipt')
            if d or a:
                check(prev['ok'] and prev['path_poses'] and t['source_plan_ns']==prev['stamp_ns']
                      and t['state']=='tracking' and t['cloud_sha256']!=prev['cloud_sha256'],label+' unauthorized motion')
                counts['moves'] += 1
                for k in ('prior_gates','scored_gates'):
                    if prev[k]:
                        counts['moves_with_'+k+'_on_plan'] += 1
            if not prev['ok']:
                counts['stopped_after_rejection'] += 1
                check(action=='hold',label+' moved after refusal')
            vector = axes(prev)[0]
            delta = [t[k]-prev[k] for k in ('x','y','z')]
            max_pose = max(max_pose,dist(delta,[d*u for u in vector]))
            max_yaw = max(max_yaw,abs(remainder(t['yaw']-prev['yaw']-a,tau)))
            check(max_pose<2e-6 and max_yaw<1e-7,label+' measured motion')
            path += hypot(*delta)
            planar += hypot(*delta[:2])
            reverse += max(0.,-d)
            rot += abs(a)
        frames.append(dict(frame=i,**{k:t[k] for k in TRAJ},**{k:v[k] for k in NAV},
                           action=action,previous_ok=prev['ok'] if prev else None,
                           authorizing_status=prev['status'] if prev else None,
                           authorizing_source=prev['prefix_source'] if prev else None,
                           executed_m=path,xy_path_m=planar,cumulative_reverse_m=reverse,progress_m=sign*xyz[1],
                           prism_min_xy_m=minimum,centre_radius_m=hypot(*xyz[:2]),ht_sha256=ht['ht_sha256'],
                           lane_sha256=ht['lane_sha256'],ht_all_eight_valid=ht['all_eight_valid'],
                           ht_slope_median=ht.get('slope_median'),ht_slope_deg=ht.get('slope_deg_median')))
    first,last = frames[0],frames[-1]
    def when(pred):
        return next((r['stamp_ns'] for r in frames if pred(r)),None)
    raw_centre = when(lambda r:r['centre_radius_m']>3.)
    centre = when(lambda r:r['centre_radius_m']>3.+1e-8)
    body = when(lambda r:r['prism_min_xy_m']>3.+1e-8)
    refused = when(lambda r:not r['ok'])
    conflicts = [r['stamp_ns'] for r in frames if r['executed_hard_cells'] or r['executed_unsupported_cells']]
    dz = last['z']-first['z']
    grade = median(r['ht_slope_median'][1] for r in frames if r['ht_slope_median'])
    check(grade<0 and near(grade,result['slope']['ht_gradient_xy_median'][1])
          and near(degrees(first['pitch']),result['slope']['pitch_deg'])
          and (abs(last['map_y'])<1e-5 or dz*last['map_y']<0)
          and near(path,sweep['distance_m']) and near(path,result['distance_3d_m'])
          and near(rot,sweep['absolute_turn_rad']) and near(dz,result['delta_z_m']) and near(dz,sweep['delta_z_m'])
          and near(max_pose,result['max_step_position_error_m'],1e-10)
          and result['target']==goal and near(last['remaining_goal_m'],result['remaining_m'])
          and result['final_map_xyz']==last['odom_xyz']==finish['map_xyz']
          and dist(finish['rpy'],[last[k] for k in ('roll','pitch','yaw')])<1e-7,name+' motion summary')
    check(result['states']==Counter(r['status'] for r in frames) and result['actions']==counts
          and conflicts==result['executed_conflict_or_unsupported_ns']
          and (result['first_rejection'] or {}).get('stamp_ns')==refused
          and raw_centre==result['centre_first_outside_ns'] and body==result['whole_prism_first_outside_ns']
          and near(last['prism_min_xy_m'],result['final_prism_min_xy_lower_bound_m'])
          and result['fixed_prior_cells']==PRIOR and result['independent_measured_union_matches']
          and first['measured_m2']==result['initial_measured_m2'] and last['measured_m2']==result['final_measured_m2']
          and all(last[k]==v for k,v in result['final_support'].items()),name+' counts or prior')
    arrived = bool(last['at_final_goal'] and finish['at_final_goal'] and last['remaining_goal_m']<1e-5
                   and abs(remainder(last['yaw']-goal[2],tau))<1e-5)
    passed = bool(arrived and not conflicts and sweep['ok'] and beams['ok']
                  and last['prism_min_xy_m']>3 and last['executed_prior_cells']==0)
    check(result['audit_complete'] and result['arrived']==arrived and result['mission_passed']==passed
          and result['sweep_ok']==sweep['ok'] and result['beams_ok']==beams['ok'],name+' outcome')
    retained = []
    for f in sorted(root.glob('ht_*.cdr.gz')):
        ns = int(f.name.split('.')[0][3:])
        check(sha256(gzip.decompress(f.read_bytes())).hexdigest()==obs['ht'][ns]['ht_sha256'],name+' HT archive')
        hashes[f.name] = digest(f)
        retained.append(ns//TICK)
    if not old:
        check(all(i in retained for i in (144,145,146) if i<=n),name+' missing retained HT')
    rejection = refusal(root,hashes,frames,lane,sign) if old else None
    if old:
        hashes['refusal.json'] = digest(root/'refusal.json')
    return dict(name=name,direction=direction,profile=profile,cohort='historical' if old else 'planned',
                native_minus_map_xyz_m=offset,frames=frames,result=result,sweep=sweep,beams=beams,finish=finish,
                input_sha256=hashes,preflight_sha256=pre_sha,retained_ht_frames=sorted(retained),perception=model,
                pids_started_and_finished_cleanly=pids,historical_straight_readers=rejection,
                checks=dict(frames=n,feedback_intervals=n-1,actions=dict(actions),xy_path_m=planar,xyz_path_m=path,
                            reverse_m=reverse,rotation_rad=rot,progress_m=last['progress_m'],delta_z_m=dz,
                            max_step_error_m=max_pose,max_yaw_error_rad=max_yaw,median_dz_dy=grade,
                            centre_first_outside_ns=centre,centre_first_outside_raw_ns=raw_centre,
                            whole_prism_first_outside_ns=body,first_rejection_ns=refused,
                            first_stopped_after_rejection_ns=when(lambda r:r['previous_ok'] is False),
                            first_full_plan_ns=when(lambda r:r['ok'] and not r['intermediate']),
                            stopped_after_rejection=counts['stopped_after_rejection'],remaining_m=last['remaining_goal_m'],
                            initial_measured_m2=first['measured_m2'],final_measured_m2=last['measured_m2'],
                            mission_passed=passed,arrived=arrived))


def release(path,runs,old):
    report = read(path)
    check(report['domain']==79 and report['GPU_use_released'] and report['lock_available']
          and report['ROS_LOCALHOST_ONLY']==1,'release receipt')
    if old:
        records = report['runs']
    else:
        check(report['plan_sha256']==PLAN_SHA,'release plan changed')
        records = {q['run']:q for q in report['runs']}
    expected = set(HISTORICAL if old else (a['run'] for a in read(NEW/'four_arm_plan.json')['arms']))
    check(set(records)==expected,'release coverage')
    for name,v in records.items():
        if name not in runs:
            continue
        arm = runs[name]
        ids = arm['pids_started_and_finished_cleanly']
        check((sorted(v['pids_started_and_finished_cleanly'])==sorted(ids.values()) if old
               else v['pids_started_and_finished_cleanly']==ids and v['run_sha256']==arm['input_sha256']['run.json']
               and v['finish_sha256']==arm['input_sha256']['finish.log'])
              and v['process_log_sha256']==arm['input_sha256']['process.log']
              and all(v[k]==arm['finish'][k] for k in ('frames','reason','at_final_goal')),name+' release crosscheck')
    return dict(sha256=digest(path),recorded_utc=report['observed_utc'],runs=list(records))


def compare(a,b):
    rows = list(zip(a['frames'],b['frames']))
    inputs = ('stamp_ns','points','cloud_sha256','odom_xyz','odom_xyzw','ht_sha256')
    diffs = {k:next((x['frame'] for x,y in rows if x[k]!=y[k]),None)
             for k in inputs+('ok','status','word','planned_end','signed_m','turn_rad','measured_cells')}
    return dict(compared_frames=len(rows),identical_input_prefix_frames=min(
        (diffs[k]-1 for k in inputs if diffs[k]),default=len(rows)),first_difference_frame=diffs,
        same_revision=a['cohort']==b['cohort'],unequal_lengths=len(a['frames'])!=len(b['frames']))


def audit():
    plan = protocol()
    runs = {name:load(name) for name in HISTORICAL}
    pending,invalid,comparisons = {},{},{}
    for name in plan['arms']:
        root = ROOT/name
        missing = [k for k in FILES if not (root/k).is_file() or not (root/k).stat().st_size]
        if missing:
            pending[name] = dict(status='incomplete_archive' if root.is_dir() else 'plan_only',missing=missing)
            continue
        try:
            runs[name] = load(name)
        except (ValueError,KeyError,TypeError,OSError,IndexError) as exc:
            invalid[name] = str(exc)
    for direction in ('down','up'):
        original,progress,probe = (f'grade10_{direction}{s}_01' for s in ('','_progress','_probe'))
        for a,b in ((original,progress),(progress,probe),(original,probe)):
            if a in runs and b in runs:
                comparisons[a+' vs '+b] = compare(runs[a],runs[b])
    old_release = release(ROOT/'grade10_up_01/released.json',runs,True)
    new_release = release(NEW/'released.json',runs,False) if (NEW/'released.json').is_file() else None
    return dict(runs=runs,pending=pending,invalid=invalid,plan=plan,comparisons=comparisons,
                historical_release=old_release,four_arm_release=new_release,tick_ns=TICK,prior_cells=PRIOR,
                scope='每个方向独立运行。场景与 map 轴平行，下坡朝 +Y，上坡朝 −Y。动作由上一帧授权，'
                      '本帧状态许可下一步。累计实测按 HT 独立订阅并集与导航逐帧核对，先验单列。'
                      '3 m 边界另用 1e-8 m 容差，整车为带 2 cm 余量的倾斜棱柱径向下界。'
                      '只复核留存 HT、车道条带和原始记录摘要，未重算完整点云、全图、扫体或光束求交。'
                      '历史与新方案版本不同。新组计划、单组完成和四组进程释放分别记录。')


if __name__=='__main__':
    report = audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    for name,arm in report['runs'].items():
        print(name,arm['checks'])
    print('pending',list(report['pending']),'invalid',report['invalid'])
    print(OUT,digest(OUT))
    if report['invalid']:
        raise SystemExit(1)
