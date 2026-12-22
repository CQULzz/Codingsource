"""Independently join and verify the three recorded Garage grade runs.

From scout_ws, run python3 -B tools/inspect_scout/garage_run.py.
Only the Python standard library is required. No live ROS, simulation or inference.
"""
from collections import Counter
import gzip
from hashlib import sha256
import json
from math import cos, dist, hypot, isclose, pi, sin
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2] / 'evidence' / 'garage'
OUT = ROOT.parent / 'visual' / 'garage_runs.json'
RUNS = ('nav36_01', 'nav36_02', 'nav36_03')
TICK = 100_000_000
GOAL = [0., 3.6, pi / 2]
TOPICS = ('points', 'odom', 'elevation', 'ht', 'path', 'goal', 'navigation_status')
INPUTS = ('stamp_ns', 'points', 'cloud_sha256', 'odom_xyz', 'odom_xyzw')
COMMAND = ('signed_m', 'turn_rad', 'nav_ack_ns', 'source_plan_ns', 'source_version')
POSE = ('x', 'y', 'z', 'map_x', 'map_y', 'roll', 'pitch', 'yaw', 'state', 'reason')
PLAN = ('status', 'why', 'ok', 'at_final_goal', 'path_m', 'path_poses', 'intermediate',
        'planned_end', 'remaining_goal_m', 'prior_gates', 'scored_gates', 'measured_m2',
        'executed_prior_cells', 'executed_measured_cells', 'executed_support_cells',
        'executed_hard_cells', 'executed_unsupported_cells', 'executed_expired_prior_cells')


def require(test, message):
    if not test:
        raise ValueError(message)


def close(a, b):
    return isclose(a, b, abs_tol=1e-8, rel_tol=0.)


def quaternion(t):
    r, p, y = (t[k] / 2 for k in ('roll', 'pitch', 'yaw'))
    return (sin(r)*cos(p)*cos(y) - cos(r)*sin(p)*sin(y),
            cos(r)*sin(p)*cos(y) + sin(r)*cos(p)*sin(y),
            cos(r)*cos(p)*sin(y) - sin(r)*sin(p)*cos(y),
            cos(r)*cos(p)*cos(y) + sin(r)*sin(p)*sin(y))


def read_messages(raw, stamps):
    by_topic = {k: {} for k in TOPICS}
    execution = set()
    for line in raw.splitlines():
        e = json.loads(line)
        k, row = e['topic'], e.get('result', e)
        if k == 'execution_status' and row.get('sync_nav') and row.get('scene') == 'garage':
            execution.add(row['stamp_ns'])  # Multiple updates in the same tick are expected.
        if k not in by_topic:
            continue
        ns = row['stamp_ns']
        require(ns not in by_topic[k], f'duplicate {k} at {ns}')
        if k != 'navigation_status':
            require(row['frame'] == 'map', f'unexpected {k} frame at {ns}')
        by_topic[k][ns] = row
    expected = set(stamps)
    errors = {}
    for k, series in {**by_topic, 'execution_status': execution}.items():
        if set(series) != expected:
            errors[k] = dict(missing_ns=sorted(expected-set(series)), extra_ns=sorted(set(series)-expected))
    require(not errors, f'incomplete or misaligned topics {errors}')
    return by_topic


def load(name):
    """Return per-tick records for a completed straight, constant-grade Garage run."""
    root = ROOT / name
    required = ('trajectory.jsonl', 'navigation.jsonl', 'finish.log', 'result.json', 'sweep.json', 'beams.json')
    missing = [f for f in required if not (root / f).is_file()]
    require(not missing, f'{name} missing {missing}')
    raw = {f: (root / f).read_bytes() for f in required}
    hashes = {f: sha256(b).hexdigest() for f, b in raw.items()}
    result, sweep, beams = (json.loads(raw[f]) for f in required[3:])
    require(all(a['trajectory_sha256'] == hashes['trajectory.jsonl'] for a in (result, sweep, beams))
            and result['navigation_sha256'] == hashes['navigation.jsonl']
            and sweep['mesh_sha256'] == beams['mesh_sha256'], f'{name} input SHA mismatch')
    finish = json.loads(raw['finish.log'].decode().split('GARAGE_DONE ')[-1])
    traj = [json.loads(line) for line in raw['trajectory.jsonl'].splitlines()]
    stamps = [t['stamp_ns'] for t in traj]
    n = len(stamps)
    require(n and stamps == [i*TICK for i in range(1, n+1)], f'{name} incomplete trajectory')
    require(result['frames'] == result['matched_sensor_map_path_status_frames'] == sweep['poses']
            == beams['frames'] == finish['frames'] == n and result['feedback_intervals'] == n-1
            and finish['stamp_ns'] == finish['nav_ack_ns'] == result['simulation_ns'] == stamps[-1]
            and sweep['checked_stamp_range_ns'] == [stamps[0], stamps[-1]]
            and result['finished'] == finish['reason'], f'{name} final receipt or frame count mismatch')
    topics = read_messages(raw['navigation.jsonl'], stamps)
    frames, actions = [], Counter()
    dxys, dxyzs = [], []
    max_error = 0.
    for i, t in enumerate(traj, 1):
        ns = t['stamp_ns']
        cloud, odom, elevation, ht, path, goal, status = (topics[k][ns] for k in TOPICS)
        tag = f'{name} frame {i}'
        x, y, z = t['map_x'], t['map_y'], t['z']
        pose = [x, y, t['yaw']]
        require(odom['xyz'] == t['odom_xyz'] and odom['xyzw'] == t['odom_xyzw']
                and dist(odom['xyz'], [x,y,z]) < 2e-7 and dist(t['odom_xyyaw'], pose) < 2e-7
                and dist([t['x'],t['y']], [x+40,y+39]) < 2e-7
                and dist(t['entity_xyzw'], quaternion(t)) < 1e-7
                and dist(t['entity_xyzw'], odom['xyzw']) < 1e-7
                and abs(t['roll']) < 1e-7 and close(t['yaw'], pi/2) and close(t['pitch'], traj[0]['pitch'])
                and abs(x) < 1e-7, f'{tag} grade pose mismatch')
        require(status['version'] == i and status['map_ns'] == status['plan_ns'] == ns
                and dist(status['measured_pose'][:3], pose) < 2e-7 and status['requested_goal'] == GOAL
                and dist([*goal['xyz'][:2],goal['yaw']], GOAL) < 1e-7
                and close(status['remaining_goal_m'], dist(pose[:2], GOAL[:2])), f'{tag} goal or clock')
        require(cloud['points'] == t['points'] and elevation['points'] > 0 and ht['resolution'] == .04
                and status['prior_cells'] == 17393 and ht['measured_union'] == status['measured_cells']
                and close(status['measured_m2'], ht['measured_union']*.04**2)
                and (not frames or status['measured_m2'] >= frames[-1]['measured_m2']), f'{tag} coverage')
        require(path['poses'] == status['path_poses'] and (status['ok'] or not path['poses'])
                and close(path.get('length_xy_m',0.), status['path_m']), f'{tag} path or revocation')
        if path['poses']:
            require(dist(path['start'][:2], pose[:2]) < 1e-7 and
                    dist(path['end'][:2], status['planned_end'][:2]) < 1e-7, f'{tag} path endpoints')
        require(status['executed_support_cells'] == status['executed_measured_cells']
                + status['executed_prior_cells'] + status['executed_unsupported_cells'], f'{tag} support')
        if i == 1:
            require(not t['signed_m'] and not t['turn_rad'] and hypot(x,y) < 1e-8
                    and t['source_plan_ns'] == t['nav_ack_ns'] == -1
                    and t['source_version'] is None, f'{tag} initial scan')
        else:
            prev = frames[-1]
            require(t['nav_ack_ns'] == t['source_plan_ns'] == prev['stamp_ns']
                    and t['source_version'] == prev['frame'], f'{tag} previous receipt')
            d = t['signed_m']
            require(t['turn_rad'] == 0 and 0 <= d <= .10000001, f'{tag} non-straight command')
            if d:
                require(prev['ok'] and prev['path_poses'] and t['state'] == 'tracking'
                        and t['cloud_sha256'] != prev['cloud_sha256'], f'{tag} unauthorized motion')
                actions['moves'] += 1
                for k in ('prior_gates', 'scored_gates'):
                    if prev[k]:
                        actions[f'moves_with_{k}_on_plan'] += 1
            if not prev['ok']:
                actions['stopped_after_rejection'] += 1
            step = [x-prev['map_x'], y-prev['map_y'], z-prev['z']]
            error = dist(step, [0., d*cos(prev['pitch']), -d*sin(prev['pitch'])])
            require(error < 2e-7, f'{tag} commanded distance and measured motion differ')
            max_error = max(max_error, error)
            dxys.append(hypot(*step[:2]))
            dxyzs.append(hypot(*step))
        # Along this +Y downhill section, the tilted volume's nearest edge
        # occurs at base height, with no outward clearance from its centre.
        minimum = max(0., y - .485*cos(t['pitch']) + min(0., sin(t['pitch'])))
        frames.append(dict(frame=i, **{k:t[k] for k in INPUTS+COMMAND+POSE},
                           **{k:status[k] for k in PLAN}, prism_min_xy_m=minimum,
                           ht_sha256=ht.get('ht_sha256'), ht_all_eight_valid=ht['all_eight_valid']))

    last = frames[-1]
    first = lambda pred: next((r['stamp_ns'] for r in frames if pred(r)), None)
    # 3.00 m is on the prior boundary. Ignore floating point roundoff there.
    centre = first(lambda r: r['map_y'] > 3.+1e-8)
    body = first(lambda r: r['prism_min_xy_m'] > 3.+1e-8)
    rejected = first(lambda r: not r['ok'])
    conflicts = [r['stamp_ns'] for r in frames if r['executed_hard_cells'] or r['executed_unsupported_cells']]
    dz = last['z'] - frames[0]['z']
    require(all(close(sum(dxyzs), v) for v in (sweep['distance_m'], result['distance_3d_m']))
            and all(close(dz, v) for v in (sweep['delta_z_m'], result['delta_z_m']))
            and result['target'] == GOAL and close(result['remaining_m'], last['remaining_goal_m'])
            and finish['map_xyz'] == result['final_map_xyz'] == last['odom_xyz']
            and result['states'] == Counter(r['status'] for r in frames)
            and result['actions'] == actions and result['executed_conflict_or_unsupported_ns'] == conflicts
            and (result['first_rejection'] or {}).get('stamp_ns') == rejected, f'{name} run summary')
    require(centre == result['centre_first_outside_ns'] and body == result['whole_prism_first_outside_ns']
            and close(last['prism_min_xy_m'], result['final_prism_min_xy_lower_bound_m'])
            and all(last[k] == v for k,v in result['final_support'].items() if k in last)
            and result['beam_samples_checked'] == beams['checked_hits'], f'{name} geometry summary')
    arrived = last['at_final_goal'] and finish['at_final_goal'] and last['remaining_goal_m'] < 1e-5
    passed = (arrived and not conflicts and sweep['ok'] and beams['ok']
              and last['prism_min_xy_m'] > 3. and not last['executed_prior_cells'])
    require(result['audit_complete'] and result['arrived'] == arrived and result['mission_passed'] == passed,
            f'{name} outcome mismatch')
    for f in sorted(root.glob('ht_*.cdr.gz')):
        data = f.read_bytes()
        ns = int(f.name.split('.')[0][3:])
        require(sha256(gzip.decompress(data)).hexdigest() == topics['ht'][ns]['ht_sha256'],
                f'{name} HT payload mismatch at {ns}')
        hashes[f.name] = sha256(data).hexdigest()
    if (root/'run.json').is_file():
        hashes['run.json'] = sha256((root/'run.json').read_bytes()).hexdigest()
    return dict(name=name, result=result, sweep=sweep, beams=beams, finish=finish, frames=frames,
                input_sha256=hashes, missing_required_files=missing, missing_required_stamps_ns={},
                missing_ht_hash_frames=[r['frame'] for r in frames if r['ht_sha256'] is None],
                retained_ht_frames=[r['frame'] for r in frames if f"ht_{r['stamp_ns']}.cdr.gz" in hashes],
                sample_frames=finish['sample_frames'], run_manifest_available='run.json' in hashes,
                checks=dict(xy_path_m=sum(dxys), xyz_path_m=sum(dxyzs), delta_z_m=dz,
                            max_step_error_m=max_error, centre_first_outside_ns=centre,
                            whole_prism_first_outside_ns=body, first_rejection_ns=rejected,
                            first_full_plan_ns=first(lambda r:r['ok'] and not r['intermediate']),
                            stopped_after_rejection=actions['stopped_after_rejection'],
                            mission_passed=passed))


def compare(a, b):
    pairs = list(zip(a['frames'], b['frames']))
    fields = INPUTS + COMMAND + ('status', 'ok', 'path_poses')
    differences = {k: next((x['frame'] for x,y in pairs if x[k] != y[k]), None) for k in fields}
    prefix = min((differences[k] for k in INPUTS if differences[k]), default=len(pairs)+1)-1
    return dict(compared_frames=len(pairs), identical_input_prefix_frames=prefix,
                first_difference_frame=differences)


def audit():
    runs = {name:load(name) for name in RUNS}
    a,b,c = runs.values()
    duplicates, changed = compare(a,b), compare(b,c)
    require(duplicates['identical_input_prefix_frames'] == len(b['frames']) == 20
            and not any(duplicates['first_difference_frame'].values()), '01/02 reproduction changed')
    split = changed['first_difference_frame']
    require(changed['identical_input_prefix_frames'] == 18 and split['status'] == split['ok'] == 18
            and split['signed_m'] == split['cloud_sha256'] == split['odom_xyz'] == 19,
            '02/03 feedback divergence changed')
    return dict(runs=runs, comparisons={'01_02':duplicates,'02_03':changed,'01_03':compare(a,c)},
                sensor_input_fields=INPUTS, native_minus_map_xyz_m=[40,39,0], tick_ns=TICK,
                scope='单坡面运动学闭环记录。按仿真戳配对，首帧仅扫描，本帧运动取自上一帧授权。'
                      '同输入比较点云载荷摘要及里程计位姿，不含完整里程计序列化字节。'
                      '几何及光束报告核对输入摘要，未重新求交。3 m 先验之外的整车判据包含水平 2 cm 余量。'
                      '不能由采样端点推断子步碰撞、接触动力学、实车性能或实时性。')


if __name__ == '__main__':
    report = audit()
    OUT.write_text(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2)+'\n')
    for key, run in report['runs'].items():
        print(key, len(run['frames']), run['checks'])
    print(OUT, sha256(OUT.read_bytes()).hexdigest())
