"""Independent offline check of the three frozen path_ticks runs.

From scout_ws: python3 -B tools/inspect_scout/ticks_run.py
The command writes ticks_run.json only after all three arm reviews close.
Import audit() for a read-only snapshot, including pending or failed arms.
Only the standard library is used. No simulation, ROS, GPU or installed Scout imports.
"""
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
from math import cos, dist, hypot, remainder, sin, tau
from pathlib import Path
import tarfile


EVIDENCE = Path(__file__).resolve().parents[2] / 'evidence'
TRIAL = EVIDENCE / 'sim/path_ticks.AQnGQM55'
STUDY = EVIDENCE / 'exploration/path_ticks_study'
OUT = EVIDENCE / 'visual/ticks_run.json'
NAMES = ('rate_path_ticks', 'approx_path_ticks', 'pair_path_ticks')
N, TICK = 390, 100_000_000
STUDY_SHA = '4db59a4d226bc5d0070ee395e6ffdd47747df1443f42914926627f809a8acf2e'
MESH_SHA = '0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
TRACE, MESH = 'feedback/trajectory.jsonl', 'feedback/gazebo_mesh.f64'
FILES = (TRACE, MESH, 'audit.jsonl', 'launch.log', 'cmd.json', 'build.json', 'result.json',
         'sweep.json', 'released.json', 'review.json', 'brief.json')
TOPICS = ('points', 'odom', 'elevation', 'ht', 'path', 'goal', 'navigation_status', 'untraversed')


def check(ok, why):
    if not ok:
        raise ValueError(why)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    h = sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def canonical(data):
    return sha256(json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def near(p, q):
    return dist(p[:2],q[:2]) < 1e-7 and abs(remainder(p[2]-q[2],tau)) < 1e-7


def frozen():
    study = read(STUDY/'study.json')
    pre = read(TRIAL/'preflight.json')
    protocol = study['protocol']
    check(digest(STUDY/'study.json') == pre['study_sha256'] == STUDY_SHA
          and pre == read(STUDY/'checked.json') and protocol['order'] == list(NAMES)
          and pre['frame_budget'] == protocol['entity_frames'] == N
          and pre['sim_tick_ns'] == protocol['tick_ns'] == TICK, 'frozen protocol changed')
    check(digest(STUDY/'sources.sha256') == pre['sources_manifest_sha256'] == study['sources_manifest_sha256']
          and digest(STUDY/'src.tar.gz') == study['archive_sha256'], 'snapshot digest mismatch')
    expected = {}
    for line in (STUDY/'sources.sha256').read_text().splitlines():
        h, name = line.split(None,1)
        check(name not in expected, 'duplicate manifest entry')
        expected[name] = h
    actual = {}
    with tarfile.open(STUDY/'src.tar.gz') as tar:
        for member in tar:
            check(member.isfile() and member.name not in actual, 'invalid frozen source member')
            actual[member.name] = sha256(tar.extractfile(member).read()).hexdigest()
    check(actual == expected and len(actual) == study['files'], 'source archive content differs')
    return dict(build=pre, protocol=protocol, archive_sha256=study['archive_sha256'],
                checked_source_files=len(actual), base_head=study['base_head'], assets=study['assets'],
                preflight_sha256=digest(TRIAL/'preflight.json'), checked_sha256=digest(STUDY/'checked.json'))


def observers(folder):
    samples = {k:{} for k in TOPICS}
    execution = set()
    with (folder/'audit.jsonl').open() as f:
        for event in map(json.loads, f):
            k = event['topic']
            r = event.get('result',event)
            check(k != 'goal_pose' and 'error' not in event, 'unexpected goal input or observer error')
            if k == 'execution_status' and r.get('sync_nav') and r['scene'] == 'indoor':
                execution.add(r['stamp_ns']//TICK)
            if k not in samples:
                continue
            i, rem = divmod(r['stamp_ns'],TICK)
            check(1 <= i <= N and not rem and i not in samples[k], f'{k} invalid or duplicate stamp')
            check(k == 'navigation_status' or r['frame'] == 'map', f'{k} wrong frame')
            samples[k][i] = r
    # The last readback is not part of the measurement horizon, even if the
    # observer happened to receive data during shutdown.
    missing = {k:sorted(set(range(1,N))-set(v)) for k,v in {**samples,'execution_status':execution}.items()}
    terminal = [k for k,v in samples.items() if N in v]
    return samples, missing, terminal


def launch(folder, frozen_info):
    log = (folder/'launch.log').read_text(errors='replace').splitlines()
    events = [json.loads(s.split('[scout_perception]: ',1)[1])
              for s in log if '[scout_perception]: {' in s]
    identity, = [r for r in events if 'weight_sha256' in r]
    check(identity['weight_sha256'] in frozen_info['assets'].values() and identity['device'] == 'Orin'
          and identity['variance_profile'] == 'cmu' and identity['terrain_profile'] == 'flat', 'perception identity')
    scans = {}
    for r in events:
        if 'process_publish_ms' not in r:
            continue
        i = r['frame']
        check(i not in scans and r['source'] == 'sim' and r['ns'] == i*TICK, 'perception stamp')
        scans[i] = r
    return identity, scans


def choice(v, name):
    c = v['exploration_choice']
    a = c['route_audit']
    menu = a['menu']
    check(c['policy'] == name and a['menu_sha256'] == canonical(menu)
          and menu['root'] == v['grid_root'] and menu['budget_ns'] == 150*TICK
          and len(menu['ports']) <= 8 and len(menu['proposed']) <= 6, 'decision or menu mismatch')
    index, nxt, ticks, gain, _ = a['ordered'][0]
    end, word, _, cost, _ = menu['first'][index]
    check(end == c['end'] and c['index'] == index and c['next_goal'] == nxt and c['ns'] == cost*TICK
          and c['total_ns'] == ticks*TICK and c['predicted_union'] == gain
          and v['word'] == v['ingress']+word and v['ok'], 'issued first leg differs from ranking')
    return dict(frame=v['version'], decision_id=v['decision_id'], target=v['target'], word=v['word'],
                menu_sha256=a['menu_sha256'], evidence_sha256=a['evidence_sha256'],
                single_order_sha256=canonical([r for r in a['ordered'] if not r[1]]),
                next_goal=nxt, continuation=c['continuation'], proposals=len(menu['proposed']),
                trials=v['continuation_trials'], verified=v['verified_continuations'])


def load(name, frozen_info=None):
    """Read one sealed arm. Frame i uses the receipt carried by readback i+1."""
    check(name in NAMES,'unknown arm')
    info = frozen_info if frozen_info is not None else frozen()
    folder = TRIAL/name
    hashes = {f:digest(folder/f) for f in FILES}
    cmd,build,result,sweep,release,review,brief = (read(folder/f) for f in FILES[4:])
    check(build == dict(info['build'],policy=name) and cmd == info['protocol']['launch']+
          ['policy:='+name, 'record:='+str(folder/'audit.jsonl')], 'build or command differs')
    check(result['reason'] == 'entity_budget' and result['rc'] == 0 and result['entity_frames_at_stop'] == N
          and release['domain'] == 77 and release['GPU_use_released'] and not release['owned_simulations_running']
          and len(release['confirmed_pids']) == 5 and brief['releases'] == release['confirmed_pids'],
          'budget or process close not confirmed')
    check(sweep['ok'] and sweep['trajectory_sha256'] == hashes[TRACE] and sweep['mesh_sha256'] == hashes[MESH] == MESH_SHA
          and sweep['poses'] == N and sweep['checked_stamp_range_ns'] == [TICK,N*TICK]
          and sweep['envelope']['intervals'] == brief['sweep_segments'] and sweep['ground']['probes'] == brief['wheel_probes']
          and set(review['hashes']) == {TRACE, 'cmd.json', 'build.json', 'sweep.json', 'audit.jsonl', 'result.json'}
          and all(hashes[k] == v for k,v in review['hashes'].items()), 'archived input hash or range')
    check(review['policy'] == brief['policy'] == name and review['whole'] == brief['whole']
          and brief['entities'] == N and brief['reports'] == brief['last_measured_version'] == N-1,
          'published review mismatch')
    with (folder/TRACE).open() as f:
        track = list(map(json.loads,f))
    check(len(track) == N and [t['stamp_ns'] for t in track] == [i*TICK for i in range(1,N+1)],
          'non-contiguous entity history')
    check(track[0]['source_status'] is None and near(track[0]['odom_xyyaw'],[0.,0.,0.])
          and not track[0]['signed_m'] and not track[0]['turn_rad'], 'wrong start')
    obs, missing, terminal = observers(folder)
    identity, scans = launch(folder,info)
    check(missing['navigation_status'] == review['observer_missing'] == brief['observer_missing'],
          'observer gaps do not match review')
    frames, decisions, arrivals, cells = [], [], [], []
    path = reverse = forward = turn = max_xy_error = max_yaw_error = 0.
    prior = sum((4*abs(i)+2)**2+(4*abs(j)+2)**2 <= 300**2
                for i in range(-75,76) for j in range(-75,76))
    for i,q in enumerate(track,1):
        ns, pose = q['stamp_ns'], [q[k] for k in ('x','y','yaw')]
        d,a = q['signed_m'],q['turn_rad']
        label = f'{name} v{i}'
        check(near(pose,q['odom_xyyaw']) and len(bytes.fromhex(q['cloud_sha256'])) == 32
              and q['points'] > 0, label+' measured pose or cloud')
        if i > 1:
            p = track[i-2]
            src = q['source_status']
            check(src and src['version'] == q['source_version'] == i-1 and
                  q['nav_ack_ns'] == p['stamp_ns'] == src['plan_ns'] and
                  (not (d or a) or (src['ok'] and src['path_poses'] and q['source_plan_ns'] == p['stamp_ns'])),
                  label+' missing prior command')
            expected_xy = [p['x']+d*cos(p['yaw']),p['y']+d*sin(p['yaw'])]
            max_xy_error = max(max_xy_error, dist(pose[:2],expected_xy))
            max_yaw_error = max(max_yaw_error, abs(remainder(p['yaw']+a-pose[2],tau)))
            check(not (a and d) and abs(d) <= .0600001 and abs(a) <= .1200001
                  and max_xy_error < 1e-7 and max_yaw_error < 1e-7,
                  label+' command/readback mismatch')
            path += hypot(q['x']-p['x'],q['y']-p['y'])
            reverse += max(0.,-d)
            forward += max(0.,d)
            turn += abs(a)
            if q['state'] == 'reached':
                check(not d and not a and near(pose,src['target']),label+' arrival')
                arrivals.append(dict(frame=i,decision_id=src['decision_id'],target=src['target']))
        v = track[i]['source_status'] if i < N else None
        if i < N:
            check(v and v['stamp_ns'] == v['plan_ns'] == v['map_ns'] == ns and v['version'] == i
                  and near(v['measured_pose'],pose) and v['search_profile'] == 'baseline'
                  and v['prior_cells'] == prior and obs['navigation_status'].get(i,v) == v,
                  label+' controller receipt or independent status')
            count = v['measured_cells']
            check((not cells or count >= cells[-1]) and abs(count*.0016-v['measured_m2']) < 1e-7
                  and v['untraversed_cells'] <= count and v['executed_support_cells'] ==
                  v['executed_prior_cells']+v['executed_measured_cells']+v['executed_unsupported_cells'],
                  label+' coverage accounting')
            cells.append(count)
            if i in obs['path']:
                check(obs['path'][i]['poses'] == v['path_poses'] and (v['ok'] or not v['path_poses']),
                      label+' path')
            if i in obs['untraversed']:
                check(obs['untraversed'][i]['marked_cells'] == v['untraversed_cells'],label+' undriven cells')
            if v.get('decision_version') == i and v.get('decision_status') == 'selected':
                decisions.append(choice(v,name))
        if i in obs['odom']:
            od = obs['odom'][i]
            check(near([*od['xyz'][:2],od['yaw']],pose) and abs(od['xyz'][2]-q['z']) < 1e-7,label+' odometry')
        if i in obs['points']:
            check(obs['points'][i]['points'] == q['points'],label+' point count')
        if i in scans:
            check(scans[i]['points'] == q['points'],label+' perception points')
            if i in obs['ht']:
                h = obs['ht'][i]
                check(h['resolution'] == .04 and h['me'] == scans[i]['measured']
                      and h['all_eight_valid'] == scans[i]['scored'],label+' HT summary')
        frames.append(dict(frame=i, **{k:q[k] for k in ('stamp_ns','x','y','yaw','signed_m','turn_rad',
                           'state','points','cloud_sha256','source_version','nav_ack_ns')},
                           cumulative_reverse_m=reverse, executed_m=path,
                           **{k:v.get(k) if v else None for k in ('measured_m2','measured_cells','status',
                              'target','word','decision_id','decision_version','executed_prior_cells',
                              'executed_measured_cells','executed_support_cells','executed_hard_cells',
                              'executed_unsupported_cells','executed_expired_prior_cells')}))
    # Twice the interior sum gives exact integer trapezoid weights in cell ticks.
    auc = (cells[0] + 2*sum(cells[1:-1]) + cells[-1]) * 8 / 100000
    totals = dict(initial_m2=cells[0]*.0016, final_m2=cells[-1]*.0016, new_m2=(cells[-1]-cells[0])*.0016,
                  measured_auc_m2s=auc, since_start_auc_m2s=auc-cells[0]*.0016*(N-2)*.1,
                  path_m=path, reverse_m=reverse, forward_m=forward, rotation_rad=turn,
                  reverse_fraction=reverse/path if path else None)
    check(abs(path-forward-reverse) < 1e-7 and abs(path-sweep['distance_m']) < 1e-7
          and abs(turn-sweep['absolute_turn_rad']) < 1e-7, 'motion integral')
    for k,val in totals.items():
        if k != 'forward_m':
            expected = review['whole'][k]
            check(val == expected or (val is not None and abs(val-expected) <= 5.1e-7), 'review mismatch '+k)
    check([d['frame'] for d in decisions] == brief['choices'] and len(arrivals) == review['reached']
          and brief['at_budget_pose'] == track[-1]['odom_xyyaw'], 'decision or endpoint review')
    rejected = [i for i,q in enumerate(track[1:],1) if not q['source_status']['ok']]
    check(rejected == brief['rejected'] and all(
          max(r['executed_'+k+'_cells'] for r in frames[:-1]) == brief[k]
          for k in ('hard','unsupported','expired_prior')), 'rejection or support review')
    totals.update(entities=N, receipts=N-1, measured_ticks=[1,N-1], motion_ticks=[2,N],
                  integration_s=(N-2)*TICK/1e9, selected=len(decisions), reached=len(arrivals),
                  max_xy_error_m=max_xy_error, max_yaw_error_rad=max_yaw_error,
                  states=dict(Counter(q['state'] for q in track[1:])), elapsed_wall_s=result['elapsed_wall_s'],
                  retraced_m_reported=review['whole']['retraced_m'])
    return dict(policy=name, frames=frames, totals=totals, decisions=decisions, arrivals=arrivals,
                input_sha256=hashes, build=build, perception=identity, sweep=sweep,
                observer_missing_frames=missing, observer_topics_at_entity_stop=terminal,
                missing_perception_log_frames=sorted(set(range(1,N))-set(scans)),
                rejected_frames=rejected,
                support_conflict_frames=[r['frame'] for r in frames[:-1] if r['executed_hard_cells'] or
                                         r['executed_unsupported_cells'] or r['executed_expired_prior_cells']])


def compare(left,right):
    rows = list(zip(left['frames'],right['frames'],strict=True))
    diff = {k:next((a['frame'] for a,b in rows if a[k] != b[k]),None)
            for k in ('target','word','measured_cells','signed_m','turn_rad','cloud_sha256','state')}
    diff['xy'] = next((a['frame'] for a,b in rows if hypot(a['x']-b['x'],a['y']-b['y']) > 1e-7),None)
    diff['yaw'] = next((a['frame'] for a,b in rows if abs(remainder(a['yaw']-b['yaw'],tau)) > 1e-7),None)
    fork = min((diff[k] for k in ('target','word') if diff[k]),default=None)
    a,b = ({r['frame']:r for r in run['decisions']} for run in (left,right))
    shared = []
    for i in sorted(set(a)|set(b)):
        if fork and i > fork:
            break
        same = i in a and i in b and all(a[i][k] == b[i][k] for k in
                                        ('menu_sha256','evidence_sha256','single_order_sha256'))
        shared.append(dict(frame=i,same_menu_and_evidence=same))
    return dict(first_difference_frame=diff, first_dispatch_fork=fork, prefix_decisions=shared,
                delta={k:round(left['totals'][k]-right['totals'][k],6)
                       for k in ('measured_auc_m2s','final_m2','path_m','reverse_m','rotation_rad')})


def audit():
    info = frozen()
    arms, pending, comparisons = {}, {}, {}
    for name in NAMES:
        folder = TRIAL/name
        absent = [f for f in FILES if not (folder/f).is_file() or not (folder/f).stat().st_size]
        if absent:
            pending[name] = dict(missing=absent)
            if (folder/'result.json').is_file() and (folder/'result.json').stat().st_size:
                pending[name]['result'] = read(folder/'result.json')
            continue
        arms[name] = load(name,info)
    for left,right in combinations(reversed(list(arms)),2):
        check(arms[left]['perception'] == arms[right]['perception'], 'different perception builds')
        comparisons[left+' minus '+right] = compare(arms[left],arms[right])
    return dict(complete=not pending, frozen=info, arms=arms, pending=pending, comparisons=comparisons,
                scope='同一 Indoor 起点各运行一次。以执行器保存的上一帧回执核验运动与面积，另列独立订阅缺项。'
                      '累计实测面积按唯一格数乘 0.0016 m²，v1 至 v389 梯形积分 38.8 s，v390 仅计运动。'
                      '面积来自回执计数，未从原始 HT 重建。安装版本依据冻结校验和运行清单，未重新读取安装。'
                      '核验源档案、场景和轨迹散列，未再次求交。共线重走值引自封存复核。')


if __name__ == '__main__':
    report = audit()
    for name,arm in report['arms'].items():
        print(name,arm['totals'])
    if report['complete']:
        OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
        print(OUT,digest(OUT))
    else:
        print('未完成封存，未写入结果',report['pending'])
