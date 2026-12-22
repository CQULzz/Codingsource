#!/usr/bin/env python3
"""Read-only, standard-library audit of frontier01. No archive modules are imported.

Run with python3 -B tools/inspect_scout/frontier_area.py from scout_ws.
The caller can import audit() without creating any output.
"""
from collections import Counter, defaultdict
from hashlib import sha256
import json
from math import cos, dist, fsum, hypot, remainder, sin, tau
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
SUMMARY = WS / 'evidence/sim/frontier01'
TRIAL = Path('/mnt/data/scout_research_20261219/sim77/frontier01')
STUDY = WS / 'evidence/exploration/frontier_study/study.json'
OUT = WS / 'evidence/visual/frontier_area.json'
POLICIES = ('frontier_nearest_ticks', 'pair_path_ticks')
TICK = 100_000_000
N = 390
MESH = '0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
# Cell centres on a 4 cm lattice. Require the farthest corner inside 300 cm.
PRIOR = sum((4*abs(i)+2)**2 + (4*abs(j)+2)**2 <= 300**2
            for i in range(-75, 76) for j in range(-75, 76))
HT_KEYS = dict(me='measured', all_eight_valid='scored', ob='obstacles',
               hard='hard', fresh='fresh', direction_varies='varying')
SHAPES = {'center': (0., 0.), 'whole_body': (.93, .70), 'planner_envelope': (.97, .74)}


def check(ok, *detail):
    if not ok:
        raise ValueError(detail)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    h = sha256()
    with path.open('rb') as fp:
        for block in iter(lambda: fp.read(1024**2), b''):
            h.update(block)
    return h.hexdigest()


def area(cells):
    return cells * 16 / 10_000


def integral(adjacent_cell_sum):
    # 0.0016 m²/cell × 0.1 s ÷ 2. Round only at final conversion.
    return adjacent_cell_sum * 8 / 100_000


def nearest(pose, length, width):
    x, y, yaw = pose
    return hypot(max(abs(x*cos(yaw)+y*sin(yaw))-length/2, 0),
                 max(abs(y*cos(yaw)-x*sin(yaw))-width/2, 0))


def close_pose(p, q):
    return dist(p[:2], q[:2]) < 1e-9 and abs(remainder(p[2]-q[2], tau)) < 1e-9


def motion(frames):
    signed = [f['signed_m'] for f in frames[1:]]
    turns = [abs(f['turn_rad']) for f in frames[1:]]
    xy = [dist(a['pose'][:2], b['pose'][:2]) for a, b in zip(frames, frames[1:])]
    path = fsum(xy)
    check(abs(path-fsum(map(abs, signed))) < 1e-9, 'path integral')
    reverse = fsum(-s for s in signed if s < 0)
    return dict(entity_v=[1, len(frames)], source_v=[1, len(frames)-1],
                path_m=path, reverse_m=reverse, forward_m=path-reverse,
                reverse_fraction=reverse/path, rotation_rad=fsum(turns),
                reverse_ticks=sum(s < 0 for s in signed), turn_ticks=sum(w > 0 for w in turns),
                max_speed_m_s=max(map(abs, signed))*10, max_turn_rad_s=max(turns)*10,
                last_pose=frames[-1]['pose'])


def summarize_topics(directory):
    topics = defaultdict(list)
    with (directory/'audit.jsonl').open('rb') as fp:
        for line in fp:
            event = json.loads(line)
            topics[event['topic']].append(event.get('result', event))
    index, missing = {}, {}
    for topic in ('odom', 'points', 'ht', 'navigation_status', 'elevation', 'path',
                  'goal', 'global_path', 'untraversed'):
        rows = topics[topic]
        by_v = {row['stamp_ns']//TICK: row for row in rows}
        check(len(by_v) == len(rows) and all(v*TICK == r['stamp_ns'] for v, r in by_v.items()),
              'duplicate or off-grid stamp', topic)
        expected = set(range(1, N+1 if topic in ('odom', 'points') else N))
        check(set(by_v) <= expected, 'unexpected stamp', topic)
        missing[topic] = sorted(expected-set(by_v))
        check(topic == 'ht' or not missing[topic], 'incomplete', topic, missing[topic])
        index[topic] = by_v
    received = [topic for topic, rows in topics.items()
                if any(row.get('stamp_ns') == N*TICK for row in rows)]
    return index, dict(counts={k: len(r) for k, r in sorted(topics.items())},
                       missing_by_v=missing, v390_stamped_topics=sorted(received),
                       unstamped_count_only=['roadmap', 'exploration_targets'])


def audit_run(policy, pre):
    directory = TRIAL / policy
    brief = read(SUMMARY/policy/'brief.json')
    check(read(directory/'build.json') == dict(pre['identity'], policy=policy), 'build', policy)
    cmd = read(directory/'cmd.json')
    check(cmd == pre['protocol']['launch']+[f'policy:={policy}', f'record:={directory}/audit.jsonl'],
          'launch', policy)
    result, sweep = read(directory/'result.json'), read(directory/'sweep.json')
    check((result['rc'], result['reason'], result['entity_frames_at_stop']) == (0, 'entity_budget', N),
          'stop', policy)
    files = ['feedback/trajectory.jsonl', 'cmd.json', 'build.json', 'sweep.json',
             'audit.jsonl', 'result.json']
    hashes = {name: digest(directory/name) for name in files}
    check(hashes == brief['hashes'], 'file digests', policy)
    for name in ('launch.log', 'feedback/gazebo_mesh.f64'):
        hashes[name] = digest(directory/name)
    check(sweep['trajectory_sha256'] == hashes[files[0]] and
          sweep['mesh_sha256'] == hashes['feedback/gazebo_mesh.f64'] == MESH and
          sweep['ok'] and sweep['poses'] == N and sweep['checked_stamp_range_ns'] == [TICK, N*TICK],
          'recorded sweep', policy)
    with (directory/files[0]).open('rb') as fp:
        tr = list(map(json.loads, fp))
    by_topic, side = summarize_topics(directory)
    with (directory/'launch.log').open() as fp:
        logs = [json.loads(line.split('[scout_perception]: ', 1)[1]) for line in fp
                if '[scout_perception]: {' in line]
    scans = [e for e in logs if 'process_publish_ms' in e]
    setup, = [e for e in logs if 'weight_sha256' in e]
    check(len(tr) == N and len(scans) == N-1 and tr[0]['source_status'] is None and
          tr[0]['odom_xyyaw'] == [0, 0, 0] and tr[0]['signed_m'] == tr[0]['turn_rad'] == 0,
          'initial conditions', policy)
    side['process_log_count'] = len(scans)
    frames, choices, cells = [], [], []
    outside, fully_measured, first_exit, units = [], [], {}, 0
    max_xy = max_yaw = 0.
    for v, t in enumerate(tr, 1):
        stamp, pose = v*TICK, t['odom_xyyaw']
        odom, points = by_topic['odom'][v], by_topic['points'][v]
        check(t['stamp_ns'] == stamp and points['points'] == t['points'] > 0 and
              odom['frame'] == points['frame'] == 'map' and
              close_pose(odom['xyz'][:2]+[odom['yaw']], pose) and
              close_pose([t['x'], t['y'], t['yaw']], pose) and len(t['cloud_sha256']) == 64,
              'entity', policy, v)
        f = dict(v=v, stamp_ns=stamp, pose=pose, state=t['state'], signed_m=t['signed_m'],
                 turn_rad=t['turn_rad'], source_version=t['source_version'], points=t['points'],
                 cloud_sha256=t['cloud_sha256'], measured_cells=None, measured_m2=None,
                 new_m2=None, measured_auc_m2s=None, decision_id=None, target=None, support=None,
                 ht=None, perception_log=None)
        frames.append(f)
        if v == N:
            break  # No v390 navigation receipt. The final movement used v389.
        q, a = tr[v], by_topic['navigation_status'][v]
        check(a == q['source_status'] and a['version'] == q['source_version'] == v and
              a['stamp_ns'] == q['source_plan_ns'] == q['nav_ack_ns'] == a['plan_ns'] == a['map_ns'] == stamp
              and a['ok'] and close_pose(a['measured_pose'], pose) and a['prior_cells'] == PRIOR,
              'receipt', policy, v)
        path = by_topic['path'][v]
        check(path['poses'] == a['path_poses'] > 0 and path['frame'] == 'map' and
              close_pose(path['start'][:2]+[path['start_yaw']], pose) and
              close_pose(path['end'][:2]+[path['end_yaw']], a['target']) and
              abs(path['length_xy_m']-a['path_m']) < .000006, 'path', policy, v)
        d, w = q['signed_m'], q['turn_rad']
        x, y, yaw = pose
        dest = q['odom_xyyaw']
        max_xy = max(max_xy, dist([x+d*cos(yaw), y+d*sin(yaw)], dest[:2]))
        max_yaw = max(max_yaw, abs(remainder(yaw+w-dest[2], tau)))
        check(abs(d) <= .06+1e-10 and abs(w) <= .12+1e-10 and not (d and w) and
              max_xy < 1e-9 and max_yaw < 1e-9 and q['state'] in ('tracking', 'reached'),
              'movement', policy, v)
        scan = scans[v-1]
        check(scan['frame'] == v and scan['ns'] == stamp and scan['points'] == t['points']
              and scan['source'] == 'sim', 'processing log', policy, v)
        f['perception_log'] = {k: scan[k] for k in HT_KEYS.values()}
        ht = by_topic['ht'].get(v)
        if ht is not None:
            check(ht['resolution'] == .04 and ht['frame'] == 'map' and
                  all(ht[k] == scan[name] for k, name in HT_KEYS.items()), 'local HT', policy, v)
            f['ht'] = {k: ht[k] for k in HT_KEYS}
        c = a['measured_cells']
        check(isinstance(c, int) and area(c) == a['measured_m2'] and
              (c >= cells[-1] if cells else c == ht['me']), 'cumulative area', policy, v)
        if cells:
            f['new_m2'] = area(c-cells[-1])
            units += c + cells[-1]
        cells.append(c)
        for prefix in ('executed_', 'swept_'):
            check(a[prefix+'support_cells'] == a[prefix+'prior_cells']+a[prefix+'measured_cells'] > 0
                  and all(a[prefix+k+'_cells'] == 0 for k in ('hard', 'unsupported', 'expired_prior')),
                  'support', policy, v, prefix)
        support = {k: a['executed_'+k+'_cells'] for k in
                   ('support', 'prior', 'measured', 'unsupported', 'hard', 'expired_prior')}
        f.update(measured_cells=c, measured_m2=area(c), measured_auc_m2s=integral(units),
                 decision_id=a['decision_id'], decision_version=a['decision_version'],
                 target=a['target'], word=a['word'], scored=a['scored'], grid_root=a['grid_root'],
                 support=support)
        for shape, size in SHAPES.items():
            near = nearest(pose, *size)
            if near > 3+1e-9:
                first_exit.setdefault(shape, dict(v=v, nearest_m=near, pose=pose))
                if shape == 'whole_body':
                    outside.append(v)
                    if support['measured'] == support['support']:
                        fully_measured.append(v)
        if a['decision_version'] == v:
            choice = a['exploration_choice']
            proof = choice.get('traditional_audit') or choice['route_audit']
            check(choice['policy'] == policy and a['decision_id'] == len(choices)+1 and
                  a['decision_status'] == 'selected' and a['status'] == 'verified', 'choice', policy, v)
            choices.append(dict(v=v, id=a['decision_id'], start=pose, target=a['target'], word=a['word'],
                                bootstrap=a['bootstrap'], successor=a['successor'],
                                evidence_sha256=proof['evidence_sha256'], menu_sha256=proof['menu_sha256'],
                                control_ticks=choice['control_ticks'], reached_v=None))
        current = choices[-1]
        check(current['id'] == a['decision_id'] and current['v'] == a['decision_version'] and
              current['target'] == a['target'], 'active decision', policy, v)
        if q['state'] == 'reached':
            check(close_pose(dest, a['target']) and v+1-current['v'] == current['control_ticks'],
                  'arrival', policy, v)
            current['reached_v'] = v+1
    first = by_topic['navigation_status'][1]
    initial = {key: first[key] for key in ('prior_cells', 'measured_cells', 'measured_m2', 'scored',
               'executed_support_cells', 'executed_prior_cells', 'executed_measured_cells',
               'directional_gates', 'prior_gates', 'scored_gates', 'swept_prior_cells',
               'swept_measured_cells', 'target', 'word', 'bootstrap')}
    check(initial['bootstrap'] and initial['target'] == [.8, 0, 0] and initial['word'] == 'F'*20 and
          initial['executed_prior_cells'] == initial['executed_support_cells'] == 475 and
          initial['prior_gates'] == initial['directional_gates'] == 21, 'bootstrap', policy)
    area_stats = dict(initial_m2=area(cells[0]), final_m2=area(cells[-1]),
                      new_m2=area(cells[-1]-cells[0]), measured_auc_m2s=integral(units),
                      since_start_auc_m2s=integral(units-2*cells[0]*(len(cells)-1)))
    same, whole = motion(frames[:-1]), motion(frames)
    check(abs(sweep['distance_m']-whole['path_m']) < 1e-9 and
          abs(sweep['absolute_turn_rad']-whole['rotation_rad']) < 1e-9, 'sweep motion', policy)
    for k, value in {**area_stats, **whole}.items():
        if k in brief['whole']:
            check(abs(value-brief['whole'][k]) < 5.1e-7, 'summary mismatch', policy, k)
    reached = sum(c['reached_v'] is not None for c in choices)
    check(reached == len(choices)-1 and choices[-1]['reached_v'] is None and
          [c['v'] for c in choices] == brief['decision_versions'] and
          first_exit['whole_body']['v'] == brief['first_full_body_outside'] and
          len(outside) == brief['outside_frames'] and outside == fully_measured, 'review', policy)
    return dict(hashes=hashes, launch=cmd, process_setup=setup, stop=result, side=side, initial=initial,
                area=area_stats, motion_common=same, motion_full=whole,
                max_xy_error_m=max_xy, max_yaw_error_rad=max_yaw,
                prior=dict(first_exit=first_exit, outside_frames=len(outside),
                           all_measured_outside=len(fully_measured),
                           frames_using_prior=sum(f['support']['prior'] > 0 for f in frames[:-1])),
                recorded_sweep=sweep, selected=len(choices), reached=reached, censored=len(choices)-reached,
                choices=choices, frames=frames)


def compare(runs):
    left, right = (runs[k] for k in POLICIES)
    check(left['initial'] == right['initial'] and left['process_setup'] == right['process_setup'],
          'start and profiles')
    a, b = left['frames'], right['frames']
    prefix = list(zip(a[:-1], b[:-1]))
    first = {}
    for key in ('word', 'target', 'pose', 'signed_m', 'turn_rad', 'state', 'points', 'cloud_sha256',
                'grid_root', 'measured_cells', 'scored', 'ht', 'perception_log'):
        first[key] = next((u['v'] for u, v in prefix
                           if u[key] is not None and v[key] is not None and u[key] != v[key]), None)
    first['control_source'] = min(first['signed_m'], first['turn_rad'])-1
    first['matching_pose_cloud_motion_through'] = min(first[k] for k in
        ('pose', 'signed_m', 'turn_rad', 'points', 'cloud_sha256'))-1
    first['shared_decisions'] = [dict(v=u['v'], equal_input=u['evidence_sha256']==v['evidence_sha256'],
                                      equal_menu=u['menu_sha256']==v['menu_sha256'],
                                      equal_target=u['target']==v['target'])
                                 for u in left['choices'] for v in right['choices'] if u['v']==v['v']]
    deltas = [v['measured_cells']-u['measured_cells'] for u, v in prefix]
    changes = [j-i for i, j in zip(deltas, deltas[1:])]
    series, peak, previous_sign, reversals, units = [], 0, 0, [], 0
    drop, start, end = 0, 0, 0
    for i, value in enumerate(deltas):
        if i:
            units += deltas[i-1]+value
        sign = (value > 0)-(value < 0)
        if sign and previous_sign and sign != previous_sign:
            reversals.append(i+1)
        previous_sign = sign or previous_sign
        if value > deltas[peak]:
            peak = i
        if deltas[peak]-value > drop:
            drop, start, end = deltas[peak]-value, peak, i
        series.append(dict(v=i+1, cells=value, m2=area(value), auc_m2s=integral(units),
                           increment_difference_m2=area(changes[i-1]) if i else None))
    changes_by_arm = {p: area(r['frames'][end]['measured_cells']-r['frames'][start]['measured_cells'])
                      for p, r in runs.items()}
    lead = dict(sign='pair_path_ticks - frontier_nearest_ticks',
                equal_frames=deltas.count(0), pair_ahead_frames=sum(d > 0 for d in deltas),
                frontier_ahead_frames=sum(d < 0 for d in deltas), reversals_v=reversals,
                increment_intervals=dict(pair_more=sum(d > 0 for d in changes),
                                         frontier_more=sum(d < 0 for d in changes),
                                         equal=changes.count(0)),
                first_nonzero=next(v for v in series if v['cells']), maximum=series[peak],
                largest_drawdown=dict(v=[start+1, end+1], from_m2=area(deltas[start]),
                                      to_m2=area(deltas[end]), decrease_m2=area(drop),
                                      increments_m2=changes_by_arm),
                strongest_frontier_interval=series[1+changes.index(min(changes))],
                strongest_pair_interval=series[1+changes.index(max(changes))], series=series)
    common = dict(v=[1, N-1], stamps_ns=[TICK, (N-1)*TICK], tick_ns=TICK, intervals=N-2,
                  duration_s=(N-2)/10, resolution_m=.04, cell_area_m2=area(1),
                  delta_final_m2=area(deltas[-1]), delta_auc_m2s=integral(units))
    for j in ('motion_common', 'motion_full'):
        common['delta_'+j] = {k: right[j][k]-left[j][k] for k in
                             ('path_m', 'reverse_m', 'forward_m', 'rotation_rad', 'reverse_ticks')}
    reference = read(SUMMARY/'comparison.json')
    check(reference['complete'] and first['target'] == reference['first_dispatch_fork'] and
          first['cloud_sha256'] == reference['first_observation_difference'] and
          first['measured_cells'] == reference['first_history_difference'] and
          common['delta_final_m2'] == reference['pair_minus_frontier']['final_m2'] and
          common['delta_auc_m2s'] == reference['pair_minus_frontier']['measured_auc_m2s'],
          'comparison')
    return common, first, lead


def audit():
    pre = read(SUMMARY.parent/'frontier_77/preflight.json')
    protocol, location = pre['protocol'], read(SUMMARY/'location.json')
    check(Path(location['trial']) == TRIAL and Path(location['study']) == STUDY.parent and
          all(location[k] == v for k, v in pre['identity'].items()) and
          digest(STUDY) == pre['identity']['study_sha256'] and protocol == read(STUDY)['protocol'],
          'study and location')
    check(tuple(protocol['order']) == POLICIES and protocol['tick_ns'] == TICK and
          protocol['entity_frames'] == N and protocol['prior_radius_m'] == 3 and PRIOR == 17393 and
          protocol['max_speed_m_s'] == .6 and protocol['max_turn_rad_s'] == 1.2 and
          protocol['primary'] == 'measured_auc_m2s', 'protocol')
    runs = {k: audit_run(k, pre) for k in POLICIES}
    common, first, lead = compare(runs)
    return dict(trial=str(TRIAL), identity=pre['identity'], protocol=protocol, runs=runs,
                common=common, first_difference=first, lead=lead,
                scope=[
                    'Indoor 两次独立仿真。只读日志和签名，未启动仿真、执行归档代码或重跑扫体。时间为仿真时间。',
                    '实体 v 对应同戳导航 v，控制器把该签收写在实体 v+1 的 source_status。signed_m、turn_rad 为抵达本帧的运动。',
                    '累计实测格数取同戳导航与控制器一致的 measured_cells，每格 0.0016 m²。固定原点 3 m 先验不另计入。无逐格历史，不能独立重建并集或估计覆盖率。',
                    'v1–389 的 388 个间隔按梯形积分，不假定 v0。v390 只保留真实实体回读及点云计数与散列，无该帧面积、支撑或新目标。',
                    'ht 为审计器的局部图摘要，perception_log 为感知端局部计数。缺项保持 null，不相互代填。没有全量 HT 或点云，不能证明原始图逐字节相等。',
                    '最近前沿 v321 未留 HT 摘要，实测格数有两份同戳记录。无时间戳的标记话题仅统计条数。差值为双段减最近前沿。',
                    '整车离开先验以原点到 0.93 × 0.70 m 有向矩形最近距离大于 3 m + 1e-9 m 判定。规划包络为 0.97 × 0.74 m。',
                    '候选生成与排序均不同，单场各一次，不能单独归因后继机制。轮下抽样和扫体结论引用已核对散列的报告，不证明接触动力学。'])


if __name__ == '__main__':
    report = audit()
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(OUT)
    print(report['common'])
    print(report['first_difference'])
    print({k: v for k, v in report['lead'].items() if k != 'series'})
