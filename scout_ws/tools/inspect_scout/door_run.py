"""Read-only cross-check of the recorded Indoor narrow-gap experiments.

Run from scout_ws with python3 -B tools/inspect_scout/door_run.py.
The standard library reads local evidence only. No simulation, ROS or inference.
"""
from collections import Counter
from hashlib import sha256
import json
from math import atan2, cos, dist, hypot, pi, remainder, sin, tau
from pathlib import Path
from struct import unpack_from
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[2] / 'evidence' / 'sim'
OUT = ROOT.parent / 'visual' / 'door_runs.json'
TICK = 100_000_000
GOAL = [1.16, 16.36, pi/2]
TOPICS = ('points', 'odom', 'elevation', 'ht', 'path', 'goal', 'navigation_status')
COMMAND = ('signed_m', 'turn_rad', 'source_plan_ns', 'nav_ack_ns', 'source_version')
WORD = ('stamp_ns', 'version', 'ok', 'word', 'ingress', 'terminal_word')
POSE = ('stamp_ns', 'x', 'y', 'z', 'yaw')
NAV = ('version', 'status', 'ok', 'why', 'at_final_goal', 'planned_end', 'path_m', 'path_poses',
       'prefix_source', 'intermediate', 'terminal_reason', 'measured_m2', 'remaining_goal_m',
       'executed_support_cells', 'executed_measured_cells', 'executed_prior_cells',
       'executed_expired_prior_cells', 'executed_unsupported_cells', 'executed_hard_cells')


def require(test, message):
    if not test:
        raise ValueError(message)


def digest(path):
    h = sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def canonical_sha(data):
    raw = json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return sha256(raw.encode()).hexdigest()


def aligned(a, b):
    return dist(a[:2], b[:2]) < 2e-7 and abs(remainder(a[2]-b[2], tau)) < 1e-7


def streams(folder, stamps):
    rows = {k:{} for k in TOPICS}
    execution = set()
    with (folder/'audit.jsonl').open() as f:
        for e in map(json.loads, f):
            key = e['topic']
            row = e.get('result', e)
            if key == 'execution_status' and row['sync_nav'] and row['scene'] == 'indoor':
                execution.add(row['stamp_ns'])
            if key not in rows:
                continue
            t = row['stamp_ns']
            require(t in stamps and t not in rows[key], f'bad or duplicate {key} time {t}')
            require(key == 'navigation_status' or row['frame'] == 'map', f'wrong {key} frame at {t}')
            rows[key][t] = row
    missing = {k: sorted(stamps-set(v)) for k,v in rows.items()}
    missing['execution_status'] = sorted(stamps-execution)
    return rows, missing


def raw_pairs(folder, meta, traj, records):
    """Verify every retained HT/odom CDR without loading ROS or extracting any file."""
    pairs = {int(k):v for k,v in meta['frames'].items()}
    prefix = next((i-1 for i in range(1,len(traj)+1) if i*TICK not in pairs),len(traj))
    require(len(pairs) == meta.get('total_pairs',meta['count']) and prefix == meta['count']
            and meta['tick_ns'] == TICK, 'archive count or continuous prefix')
    names = set()
    with ZipFile(folder/'rejection_cdr.zip') as z:
        for ns, pair in pairs.items():
            require(ns in traj and set(pair) == {'/scout/ht','/scout/odom'}, f'bad pair {ns}')
            for topic, item in pair.items():
                name = item['name']
                require(name == f"{ns}/{topic.split('/')[-1]}.cdr" and name not in names, 'archive keys')
                names.add(name)
                payload = z.read(name)
                require(len(payload) == item['bytes'] and sha256(payload).hexdigest() == item['sha256'],
                        f'payload digest mismatch {name}')
                sec, nano, size = unpack_from('<iII', payload, 4)
                require(payload[:4] == bytes((0,1,0,0)) and sec*10**9+nano == ns and size == 4
                        and payload[16:20] == b'map\x00', f'CDR header {name}')
                if topic == '/scout/odom':
                    require(payload[24:39] == b'base_footprint\x00', f'odom child {name}')
                    x,y,h,qx,qy,qz,qw = unpack_from('<7d', payload, 44)
                    yaw = atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
                    require(aligned([x,y,yaw], traj[ns]['odom_xyyaw']) and abs(h-traj[ns]['z']) < 2e-7,
                            f'CDR odometry {ns}')
                elif ns in records['ht']:
                    res,w,h,x,y,z0 = unpack_from('<6d', payload, 20)
                    require(res == .04 and w == h == 9.64 and [x,y,z0] == records['ht'][ns]['center'],
                            f'CDR grid {ns}')
        require(len(names) == len(z.namelist()) and set(z.namelist()) == names, 'unexpected CDR members')
    return pairs


def load(name):
    folder = ROOT / name
    files = ('cmd.json', 'sources.json', 'trajectory.jsonl', 'step_sha.jsonl', 'audit.jsonl',
             'history.json', 'rejection_cdr.zip', 'rejection_cdr.json', 'result.json',
             'sweep.json', 'passage.json', 'released.json')
    absent = [k for k in files if not (folder/k).is_file() or not (folder/k).stat().st_size]
    if absent:
        return dict(name=name, finished=False, missing_files=absent, frames=[], result=None,
                    sweep=None, passage=None, checks=None)
    hashes = {k:digest(folder/k) for k in files}
    def read(k):
        return json.loads((folder/k).read_text())
    def lines(k):
        return list(map(json.loads, (folder/k).read_bytes().splitlines()))
    history, meta, result, sweep, passage, released = map(read, files[5:6]+files[7:])
    # The asynchronous recorder introduced a second, controller-side copy
    # of each decision. Keep the observer gaps visible even when it exists.
    has_receipts = 'receipts.jsonl' in history['sha256']
    if has_receipts:
        hashes['receipts.jsonl'] = digest(folder/'receipts.jsonl')
    cmd = read('cmd.json')
    require('scene:=indoor' in cmd and 'search_profile:=baseline' in cmd and 'variance_profile:=cmu' in cmd
            and 'terrain_profile:=flat' in cmd and 'goal:=1.16,16.36,1.5707963267948966' in cmd
            and result['goal_xyyaw'] == GOAL, f'{name} scene/goal')
    require(all(hashes[k] == v for k,v in history['sha256'].items())
            and hashes['rejection_cdr.zip'] == meta['sha256']
            and hashes['trajectory.jsonl'] == sweep['trajectory_sha256'] == passage['trajectory_sha256']
            and hashes['audit.jsonl'] == passage['audit_sha256'], f'{name} input digest')
    trace, ledger = lines('trajectory.jsonl'), lines('step_sha.jsonl')
    traj = {q['stamp_ns']:q for q in trace}
    n = len(trace)
    require(n == len(ledger) == history['entities'] == sweep['poses'] == passage['poses']
            and list(traj) == [i*TICK for i in range(1,n+1)]
            and [TICK,n*TICK] == sweep['checked_stamp_range_ns'] == passage['stamp_range_ns'],
            f'{name} trajectory range')
    records, missing = streams(folder, set(traj))
    pairs = raw_pairs(folder, meta, traj, records)
    nav = dict(records['navigation_status'])
    receipts = {}
    if has_receipts:
        for event in lines('receipts.jsonl'):
            r = event['result']
            t = r['stamp_ns']
            require(t in traj and t not in receipts and event['topic'] == 'navigation_status'
                    and (t not in nav or nav[t] == r), f'{name} conflicting receipt at {t}')
            receipts[t] = r
        require(len(receipts) == history['receipt_count'] == result['actual_navigation_reports']
                and sorted(set(receipts)-set(nav)) == sorted(history['audit_missing_but_received_ns'])
                and not history['conflicting_receipt_ns'] and meta['count'] == history['continuous_pairs'],
                f'{name} receipt manifest')
        nav.update(receipts)
    require(len(pairs) == history['paired_frames'] and len(nav) == history['reports']
            and sorted(set(traj)-set(nav)) == history['unacknowledged_entity_ns']
            and sorted(set(nav)-set(pairs)) == history['missing_observation_for_report_ns'],
            f'{name} missing records')
    frames, missing_permits, rejected_moves = [], [], []
    forward = reverse = rotation = xy = 0.
    prev_area = 0.
    for i,(q,step) in enumerate(zip(trace,ledger,strict=True),1):
        t = q['stamp_ns']
        label = f'{name} frame {i}'
        x,y,z,angle = (q[k] for k in ('x','y','z','yaw'))
        pose = [x,y,angle]
        d,a = q['signed_m'],q['turn_rad']
        moving = bool(d or a)
        old = nav.get(t-TICK)
        if has_receipts:
            require(q.get('source_status') == receipts.get(t-TICK) and
                    (not moving or q.get('source_status') is not None), f'{label} executor receipt')
        action = {k:q[k] for k in COMMAND}
        if old is not None:
            action.update({k:old.get(k) for k in WORD})
        require(step['stamp_ns'] == t and step['cloud_sha256'] == q['cloud_sha256']
                and step['has_raw_pair'] == (t in pairs) and step['action'] == action
                and step['pose_sha256'] == canonical_sha({k:q[k] for k in POSE})
                and step['action_sha256'] == canonical_sha(action), f'{label} ledger mismatch')
        require(aligned(pose, q['odom_xyyaw']) and not (d and a) and abs(d) < .100001
                and abs(a) < pi/20 + 1e-6, f'{label} pose/command')
        if i == 1:
            require(not moving and pose == [0.,0.,0.] and q['nav_ack_ns'] == q['source_plan_ns'] == -1
                    and q['source_version'] is None, f'{label} initial pose')
        else:
            last = trace[i-2]
            require(q['nav_ack_ns'] == q['source_plan_ns'] == t-TICK
                    and q['source_version'] == i-1, f'{label} recorded receipt mismatch')
            require(aligned(pose, [last['x']+d*cos(last['yaw']), last['y']+d*sin(last['yaw']),
                                   last['yaw']+a]), f'{label} measured motion')
            xy += hypot(x-last['x'], y-last['y'])
            if moving and old is None:
                missing_permits.append(t)
            if moving and old is not None and not (old['ok'] and old['path_poses'] and old['word']):
                rejected_moves.append(t)
        forward += max(0.,d)
        reverse += max(0.,-d)
        rotation += abs(a)
        cloud,odom,elevation,ht,path,goal,v = (records[k].get(t) for k in TOPICS)
        v = nav.get(t)
        if cloud is not None:
            require(cloud['points'] == q['points'], f'{label} cloud count')
        if odom is not None:
            require(aligned([*odom['xyz'][:2],odom['yaw']], pose) and abs(odom['xyz'][2]-z) < 2e-7,
                    f'{label} odometry')
        if elevation is not None:
            require(elevation['points'] > 0, f'{label} empty elevation')
        if ht is not None:
            require(ht['resolution'] == .04 and ht['all_eight_valid'] <= ht['me'], f'{label} HT summary')
        if goal is not None:
            require(aligned([*goal['xyz'][:2],goal['yaw']], GOAL), f'{label} goal')
        if v is not None:
            require(v['version'] == i and v['plan_ns'] == v['map_ns'] == t
                    and aligned(v['measured_pose'],pose) and v['requested_goal'] == GOAL
                    and v['prior_cells'] == 17393 and v['measured_m2'] >= prev_area
                    and abs(v['measured_m2'] - .0016*v['measured_cells']) < 1e-6
                    and abs(v['remaining_goal_m'] - dist(pose[:2],GOAL[:2])) < 1e-6,
                    f'{label} navigation and measured pose')
            prev_area = v['measured_m2']
            require(v['executed_support_cells'] == v['executed_prior_cells'] + v['executed_measured_cells']
                    + v['executed_unsupported_cells'], f'{label} support')
            if path is not None:
                require(path['poses'] == v['path_poses'] and bool(v['ok']) == bool(path['poses'])
                        and abs(path.get('length_xy_m',0) - v['path_m']) < 5.1e-6, f'{label} path')
                if path['poses']:
                    require(dist(path['start'][:2],pose[:2]) < 1e-6
                            and dist(path['end'][:2],v['planned_end'][:2]) < 1e-6, f'{label} endpoints')
        pair = pairs.get(t,{})
        complete = t in pairs and all(t in records[k] for k in TOPICS)
        frames.append(dict(frame=i, **{k:q[k] for k in POSE+COMMAND+('state','reason','points','cloud_sha256')},
                           **{k:v[k] if v else None for k in NAV}, has_nav=v is not None,
                           ht_sha256=pair.get('/scout/ht',{}).get('sha256'),
                           odom_sha256=pair.get('/scout/odom',{}).get('sha256'),
                           has_raw_pair=t in pairs, complete_tick=complete, executed_m=xy,
                           previous_permit_matched=(old is not None and old['ok'] and bool(old['path_poses']))
                           if moving else None))
        if has_receipts:
            frames[-1].update(has_observer_nav=t in records['navigation_status'],
                              has_controller_receipt=t in receipts, has_audit_points=cloud is not None)
    require(sorted(missing_permits+rejected_moves) == history['motion_without_matching_approval_ns'],
            f'{name} prior report mismatch')
    require(abs(xy-sweep['distance_m']) < 1e-7 and abs(xy-forward-reverse) < 1e-7
            and abs(rotation-sweep['absolute_turn_rad']) < 1e-7, f'{name} sweep and motion totals')
    arrival = passage['arrival']
    xmin,xmax = passage['entry_x_m']
    entrance = passage['entry_y_m']
    gap = min(hypot(max(0.,xmin-r['x'],r['x']-xmax), r['y']-entrance) for r in frames)
    # Bounding the body by its circumcircle proves non-entry for these distant trials.
    max_north = max(r['y'] for r in frames) + hypot(.485,.37)
    require(abs(gap-passage['minimum_recorded_centre_to_entry_m']) < 1e-7
            and aligned(arrival['last_xyyaw'], pose) and abs(dist(pose[:2],GOAL[:2])-arrival['position_error_m']) < 1e-7
            and abs(abs(remainder(pose[2]-GOAL[2],tau))-arrival['yaw_error_rad']) < 1e-7, f'{name} terminal pose')
    if max_north < entrance:
        require(all(not part['entered'] and not part['passed'] for part in passage['passage'].values()),
                f'{name} unexpected passage')
    prefix = next((r['frame']-1 for r in frames if not r['complete_tick']),n)
    checks = dict(entities=n, navigation_reports=len(nav), result_report_count=result['actual_navigation_reports'],
                  raw_pairs=len(pairs), complete_ticks=sum(r['complete_tick'] for r in frames),
                  complete_prefix_frames=prefix, recorded_receipts=n-1, statuses=dict(Counter(v['status'] for v in nav.values())),
                  missing_ns=missing, missing_raw_pair_ns=sorted(set(traj)-set(pairs)),
                  moving_without_prior_report_ns=missing_permits, moving_after_recorded_rejection_ns=rejected_moves,
                  moving_without_current_report_ns=[r['stamp_ns'] for r in frames
                        if (r['signed_m'] or r['turn_rad']) and not r['has_nav']],
                  moving_steps=sum(bool(r['signed_m'] or r['turn_rad']) for r in frames),
                  matched_moving_steps=sum(r['previous_permit_matched'] is True for r in frames),
                  first_rejection_ns=next((t for t in sorted(nav) if not nav[t]['ok']),None),
                  last_nav_ns=max(nav), last_raw_pair_ns=max(pairs), last_entity_ns=n*TICK,
                  last_xyyaw=pose, terminal_stationary=not moving, distance_m=xy, forward_m=forward,
                  reverse_m=reverse, absolute_turn_rad=rotation, remaining_m=dist(pose[:2],GOAL[:2]),
                  nearest_centre_to_entry_m=gap, north_bound_m=max_north, entirely_south_of_entry=max_north<entrance,
                  arrived=arrival['confirmed'], body_passed=passage['passage']['body']['passed'],
                  fully_matched_motion=not (missing_permits or rejected_moves),
                  complete_moving_feedback=all(r['complete_tick'] and r['previous_permit_matched']
                      for r in frames if r['signed_m'] or r['turn_rad']))
    require(checks['first_rejection_ns'] == result['first_rejected_ns'], f'{name} first rejection')
    if has_receipts:
        def consecutive(keys):
            return next((i-1 for i in range(1,n+1) if i*TICK not in keys),n)
        checks.update(controller_receipts=len(receipts), observer_reports=len(records['navigation_status']),
                      controller_prefix_frames=consecutive(receipts), raw_prefix_frames=consecutive(pairs),
                      controller_raw_prefix_frames=consecutive(set(receipts) & set(pairs)),
                      missing_controller_receipt_before_steps_ns=sorted(set(traj)-{n*TICK}-set(receipts)),
                      observer_missing_but_received_ns=sorted(set(receipts)-set(records['navigation_status'])),
                      archive_loss=history.get('archive_loss'), archive_paused=history.get('archive_paused'))
    return dict(name=name, finished=True, input_sha256=hashes, command=cmd, frames=frames, checks=checks,
                result=result, sweep=sweep, passage=passage, released=released)


def audit():
    a,b = (load('indoor_door_'+key+'01') for key in ('baseline','detour'))
    comparison = None
    if a['finished'] and b['finished']:
        rows = list(zip(a['frames'], b['frames']))
        def first(pred):
            return next((x['frame'] for x,y in rows if pred(x,y)),None)
        def mismatch(k):
            return first(lambda x,y:x[k] is not None and y[k] is not None and x[k] != y[k])
        split = {k:mismatch(k) for k in ('status','ok','path_poses','turn_rad','yaw','cloud_sha256',
                                         'ht_sha256','odom_sha256','measured_m2')}
        split['xy'] = first(lambda x,y:hypot(x['x']-y['x'],x['y']-y['y']) > 1e-7)
        require(all(split[key] == 45 for key in ('status','ok','path_poses'))
                and all(split[key] == 46 for key in ('turn_rad','yaw','cloud_sha256','ht_sha256','odom_sha256'))
                and all(x['complete_tick'] and y['complete_tick'] for x,y in rows[:45]),
                'shared observation prefix or decision divergence changed')
        manifests = [json.loads((ROOT/r['name']/'sources.json').read_text()) for r in (a,b)]
        changed = sorted(k for k in set(manifests[0]) | set(manifests[1])
                         if manifests[0].get(k) != manifests[1].get(k))
        comparison = dict(first_difference_frame=split, identical_sensor_prefix_frames=45,
                          common_entity_frames=len(rows), changed_source_entries=changed,
                          scene_mesh_matches=a['sweep']['mesh_sha256'] == b['sweep']['mesh_sha256'])
    return dict(baseline=a, detour=b, comparison=comparison, tick_ns=TICK, goal_xyyaw=GOAL,
                scope='仿真记录，时间为仿真戳。完整帧要求同戳实体、点云及高程摘要、HT、里程、路径、目标、导航和原始 HT/里程对。'
                      '首帧仅扫描。前帧决定本帧运动。实体记录中的回执与独立留存的前帧许可分开核对，缺报告无法证明有无许可。'
                      '点云仅有载荷摘要。已核对压缩包所有 CDR 的散列与时间戳，未重算场景求交。'
                      '日志结束不代表任务成功。缺失的导航与实测字段保持为空，未作插值。')


if __name__ == '__main__':
    report = audit()
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(report['comparison'])
    for key in ('baseline','detour'):
        r = report[key]
        print(key, r['checks'] if r['finished'] else r['missing_files'])
    print(OUT, digest(OUT))
