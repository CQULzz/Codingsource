"""Read-only cross-check of the closed Garage grade10_*_01 recordings.

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/grade_lane.py
audit() reads only. The CLI writes evidence/visual/grade_lane.json. No ROS,
planner, simulator or full-grid reconstruction. Indices j denote 4 cm cells.
"""
from collections import Counter
from hashlib import sha256
import json
from math import dist, pi
from pathlib import Path

import numpy as np

WS = Path(__file__).resolve().parents[2]
BASE = WS / 'evidence/garage'
OUT = WS / 'evidence/visual/grade_lane.json'
DT, S, THRESHOLD = 100_000_000, .04, .50
BITS = ('me', 'ph', 'v', 'ob', 'hard', 'fresh', 'plane_valid', 'expired')
BANDS = ('s2', 's6')
# Explicit archived wire layout. Rows x=-9..9, columns centre_y-120..centre_y+120.
RECORD = np.dtype([('stamp_ns', '<i8'), ('grid_sha256', 'u1', 32),
                   ('centre_ij', '<i4', 2), ('in_view', 'u1'), ('flags', 'u1', (19, 241)),
                   *((k, '<f4', 241) for k in ('h', 'slope_y', *BANDS))])


def check(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def metres(j):
    return round(int(j)*S, 2)


def finite(a):
    return [float(v) if np.isfinite(v) else None for v in a]


def bind(root, pair, lane, refusal):
    """Independently bind the compact refusal to the original logs and strip."""
    first = root/'first_rejection'
    check(read(first/'summary.json') == refusal, 'refusal differs from summary')
    check(pair['hashes'] == lane['hashes'], 'pair/lane file list')
    for name, value in pair['hashes'].items():
        check(digest(root/name) == value, f'pair hash {name}')
    for name, value in refusal['input_hashes'].items():
        check(digest(root/('process.log' if name == 'process_log' else name)) == value, name)
    for name, value in refusal['excerpt_hashes'].items():
        check(digest(first/name) == value, f'excerpt {name}')
    t = refusal['stamp_ns']
    for src, part in [('navigation.jsonl', 'wire.jsonl'), ('trajectory.jsonl', 'motion.jsonl')]:
        def near(line):
            event = json.loads(line)
            return abs(event.get('result', event).get('stamp_ns', -1)-t) <= DT
        lines = (root/src).read_bytes().splitlines(keepends=True)
        check(b''.join(filter(near, lines)) == (first/part).read_bytes(), part)
    log = (root/'process.log').read_bytes()
    excerpt = (first/'search.log').read_bytes()
    check(all(line in log for line in excerpt.splitlines()) and
          f' v145 t={t} edge_budget,'.encode() in excerpt, 'v145 planner log')


def inspect_prefix(row, mask, direct, veto, hard, low, state, sign, offset, ref, known):
    """Freeze v145. F and R use the same body heading and front sensor cells."""
    band = 's2' if sign == 1 else 's6'
    start, goal = state['grid_root'][1], round(state['requested_goal'][1]/S)
    centre = int(row['centre_ij'][1])
    first = centre-120
    n = sign*(goal-start)
    check(start == centre == 144*sign and n == 106, 'prefix endpoints')
    front = start+sign*(np.arange(n+1)+12)
    k = front-first
    body = start+sign*np.arange(-12, n+13)-first
    check(min(body) >= 0 and max(body) < 241, 'body out of crop')
    score = row[band][k].astype(float)
    mins = low[band][k].astype(float)
    valid = np.isfinite(score) & mask['me'][9, k]
    missing = [dict(local_j=int(j), metre_y=int(j)*S, offset_in_crop=int(j)-centre,
                    **{name: int(m[9, col]) for name, m in mask.items()})
               for j, col, ok in zip(front, k, valid) if not ok]

    def leg(steps):
        cells = body[:25+steps]
        idx = slice(0, steps+1)
        absent = sorted([[0, int(j)] for j in front[idx][~valid[idx]]])
        denied = sorted([[0, int(j)] for j in front[idx][mins[idx] < THRESHOLD]])
        values = score[idx][valid[idx]]
        unsupported = int((~direct[:, cells]).sum())
        return dict(steps=steps, target_y=(start+sign*steps)*S,
                    word='F'*steps, return_word='R'*steps, body_and_readers=19*len(cells),
                    unsupported=unsupported, veto=int(veto[:, cells].sum()), gates=steps+1,
                    missing=absent, low=denied,
                    margin=float(values.min())-THRESHOLD if len(values) else None,
                    feasible=not (unsupported or absent or denied))

    trials = [leg(i) for i in range(n+1)]
    longest = max(r['steps'] for r in trials if r['feasible'])
    check(all(t['feasible'] == (t['steps'] <= longest) for t in trials), 'non-prefix')
    checks = [trials[i] for i in [24, 40, longest, longest+1, n]]
    check(known['through_version'] == state['version'] and known['channel'] == band
          and known['issue_pose'] == state['measured_pose']
          and known['recorded_status'] == state['status'] and known['checks'] == checks,
          'independent checks disagree with grade_prefix')
    full = trials[-1]
    diag = dict(available=True, map_centre_j=centre, recorded_j=[first, first+240],
                root_j=start, goal_j=goal, travel_channel=band,
                required_body_j=[int(min(body))+first, int(max(body))+first],
                required_body_cells=full['body_and_readers'], out_of_crop_body_columns=[],
                direct=int(direct[:, body].sum()), veto=full['veto'], hard=int(hard[:, body].sum()),
                required_gate_j=[int(min(front)), int(max(front))], required_gates=n+1,
                out_of_crop_gates=[], scored=int(valid.sum()),
                min_current_valid_score=float(score[valid].min()),
                missing=sorted(missing, key=lambda g: g['local_j']),
                first_below_050_by_local_j={})
    check(not full['low'] and diag == ref['straight_centreline'], 'refusal strip')
    good = trials[longest]
    return dict(
        gates=dict(channel=band, threshold=THRESHOLD, required=n+1, scored=int(valid.sum()),
                   minimum=diag['min_current_valid_score'], historical_minimum=float(min(mins)),
                   below_threshold=full['low'], first_missing=missing[0], missing=missing,
                   last_valid_local_j=int(front[longest]), local_j=front.tolist(),
                   world_y_m=[39+metres(j+offset) for j in front],
                   valid=valid.tolist(), s2=finite(row['s2'][k]), s6=finite(row['s6'][k]),
                   travel_history_min=finite(mins)),
        body=dict(required=diag['required_body_cells'], direct=diag['direct'], veto=diag['veto'],
                  hard=diag['hard'], unsupported=full['unsupported'], local_j=diag['required_body_j'],
                  in_crop_local_j=diag['recorded_j']),
        longest=dict(steps=longest, one_way_xy_m=metres(longest), out_and_back_xy_m=metres(2*longest),
                     target_local_y_m=good['target_y'], target_world_y_m=round(39+offset*S+good['target_y'], 2),
                     return_local_y_m=metres(start), gates=good['gates'], direct=good['body_and_readers'],
                     first_failed_step=longest+1, first_failed_local_y_m=trials[longest+1]['target_y'],
                     heading_rad=sign*pi/2, commands=f'F × {longest}, S, R × {longest}, S', executed=False),
        checks=[{k: v for k, v in trial.items() if k not in ('word', 'return_word')} for trial in checks])


def audit_run(way, pair):
    sign, offset, channel = (1, 0, 's2') if way == 'down' else (-1, 250, 's6')
    root = BASE/f'grade10_{way}_01'
    baseline = WS/f'evidence/navigation/grade_{way}145.json'
    known, info, result = read(baseline), read(root/'run.json'), read(root/'result.json')
    lane = read(root/'lane.json')['runs'][0]
    refusal = read(root/'refusal.json')
    bind(root, pair, lane, refusal)
    check(root.name == pair['name'] == lane['run'] == known['source']
          and known['lane_sha256'] == pair['hashes']['lane.bin'], 'wrong evidence arm')
    sweep = read(root/'sweep.json')
    check(sweep['ok'] and sweep['trajectory_sha256'] == pair['hashes']['trajectory.jsonl']
          and sweep['mesh_sha256'] == info['assets_sha256']['garage_dae'], 'sweep source')
    traj = list(map(json.loads, (root/'trajectory.jsonl').read_bytes().splitlines()))
    events = list(map(json.loads, (root/'navigation.jsonl').read_bytes().splitlines()))
    ht, paths, nav = [[e.get('result', e) for e in events if e['topic'] == topic]
                      for topic in ('ht', 'path', 'navigation_status')]
    rows = np.fromfile(root/'lane.bin', RECORD)
    check(len(traj) == len(rows) == len(ht) == len(nav) == len(paths) == result['frames'] == 320,
          'incomplete recording')
    first = next(i for i, a in enumerate(nav) if not a['ok'])
    check(first+1 == refusal['frame'] == 145 and not result['arrived'] and
          result['finished'] == 'frame_limit', 'wrong first rejection')
    # Absolute workspace along the local y axis, indexed with an offset of 400.
    hard, veto = np.zeros((2, 19, 801), bool)
    low = {b: np.full(801, np.inf) for b in BANDS}
    verified, expected = {}, {s['j']: s for s in lane['steps']}
    observed, persisted, prior_versions, ingress_versions = set(), Counter(), [], []
    prism_exit, distance, start_y = None, 0., 39+offset*S
    for i, (p, a, event, path, row) in enumerate(zip(traj, nav, ht, paths, rows, strict=True)):
        t = (i+1)*DT
        check(t == p['stamp_ns'] == a['stamp_ns'] == event['stamp_ns'] == path['stamp_ns']
              == row['stamp_ns'] == a['plan_ns'] == a['map_ns'] and a['version'] == i+1,
              f'unmatched timestamp {t}')
        check(row['in_view'] == 1 and event['resolution'] == S
              and tuple(row['centre_ij']) == tuple(round(x/S) for x in event['center'][:2])
              and row['grid_sha256'].tobytes().hex() == event['ht_sha256']
              and sha256(row.tobytes()).hexdigest() == event['lane_sha256'], f'HT binding {t}')
        cy = int(row['centre_ij'][1])
        check(row['centre_ij'][0] == 0 and cy == sign*min(i, first)
              and dist([p['x'], p['y'], p['yaw']], [40., start_y+cy*S, sign*pi/2]) < 1.e-6
              and dist(p['odom_xyyaw'], [0., cy*S, sign*pi/2]) < 1.e-6
              and a['grid_root'][:3] == [0, cy, 4 if sign > 0 else 12]
              and a['requested_goal'] == [0., sign*10., sign*pi/2], f'geometry {t}')
        # Projection along this straight lane of the full 0.97 x 0.74 x 1 m tilted prism.
        x, y, z, w = p['entity_xyzw']
        along = (2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x))
        lower = abs(p['map_y']) - .485*abs(along[0]) - .37*abs(along[1]) + min(0., sign*along[2])
        if lower > 3 and prism_exit is None:
            prism_exit = t
        check(path['poses'] == a['path_poses'] and a['ok'] == (i < first)
              and not a['executed_hard_cells'] and not a['executed_unsupported_cells']
              and not a['swept_hard_cells'] and not a['swept_unsupported_cells'], 'path/support')
        if i:
            check(p['nav_ack_ns'] == p['source_plan_ns'] == t-DT and p['source_version'] == i
                  and not p['turn_rad'] and p['signed_m'] >= 0 and bool(p['signed_m']) == (i <= first),
                  f'execution dependency {t}')
            distance += dist([traj[i-1][c] for c in 'xyz'], [p[c] for c in 'xyz'])
        if i < first:
            check(dist(path['start'][:2], p['odom_xyz'][:2]) < 1.e-6 and path['poses'] > 0,
                  'wrong authorized start')
            if a['ingress']:
                # These archived paths expose a nearly coincident second pose, not the
                # subsequent moving waypoint. Never use them to certify a paired edge.
                ingress_versions.append(i+1)
            else:
                check(a['word'].startswith('F') and dist(path['next_xy'], traj[i+1]['odom_xyz'][:2]) < 1.e-6
                      and abs(path['next_yaw']-sign*pi/2) < 1.e-6, 'wrong executed edge')
            if a['prior_gates']:
                prior_versions.append(i+1)
        else:
            check(a['status'] == 'edge_budget' and not path['poses'] and not a['swept_support_cells']
                  and (i == first or p['state'] == 'stopped'), 'rejection or hold')
        m = {name: (row['flags'] & (1 << bit)) != 0 for bit, name in enumerate(BITS)}
        win = slice(cy-120+400, cy+121+400)
        hard[:, win] |= m['hard']
        veto[:, win] = (veto[:, win] & ~m['fresh']) | hard[:, win] | m['ob']
        direct = m['me'] & ~veto[:, win]
        valid = (m['ph'] & m['v'] & ~m['ob'])[9]
        for b in BANDS:
            check(np.array_equal(np.isfinite(row[b]), valid)
                  and np.all((row[b][valid] >= 0) & (row[b][valid] <= 1)), 'invalid score mask')
            low[b][win] = np.fmin(low[b][win], row[b])
        origin = offset+cy-120
        # Test all 64 middle edges on each single frame. Never stitch partial views.
        js = np.arange(max(93, origin+12), min(157, origin+228))
        ks = js-origin
        ok = np.lib.stride_tricks.sliding_window_view(direct.all(axis=0), 26)[ks-12].all(axis=1)
        for b, shift in [('s2', 12), ('s6', -12)]:
            for col in (ks+shift, ks+shift+1):
                ok &= valid[col] & (low[b][win][col] >= THRESHOLD)
        observed.update(js[ok].tolist())
        j = cy+offset-(sign < 0)
        if (i < first and 93 <= j < 157) or i == first:
            k = j-origin
            local = slice(k-12, k+14)
            check(direct[:, local].sum() == 494, 'incomplete adjacent sweep')
            fronts = {}
            for b, shift in [('s2', 12), ('s6', -12)]:
                cells = [k+shift, k+shift+1]
                check(valid[cells].all() and min(low[b][win][cells]) >= THRESHOLD, 'front gate')
                fronts[b] = [float(row[b][c]) for c in cells]
            match = (lane['first_rejection']['unexecuted_adjacent_segment'] if i == first else expected[j])
            check(match['j'] == j and all(
                [g['score'] for g in match['gates'][b]] == fronts[b] for b in BANDS), 'lane fronts')
            if i < first:
                after = nav[i+1]
                check(not a['ingress'] and not a['prior_gates'] and after['executed_support_cells'] ==
                      after['executed_measured_cells'] == 494 and not after['executed_prior_cells']
                      and match['authorized_ns'] == t and match['observed_ns'] == t+DT
                      and match['actual_supported'] and match['both_fronts_above_threshold'],
                      'unverified middle transit')
                verified[j] = dict(stamp_ns=t, s2=min(fronts['s2']), s6=min(fronts['s6']))
            else:
                check(row.tobytes() == (root/'first_rejection/strip.bin').read_bytes()
                      and event['ht_sha256'] == refusal['ht_cdr_sha256']
                      and event['lane_sha256'] == refusal['strip_sha256']
                      and not refusal['retained_complete_ht'] and not (root/f'ht_{t}.cdr.gz').exists()
                      and a['stats'] == refusal['stats'] and a['status'] == refusal['original_verdict']
                      and a['executed_support_cells'] == a['executed_measured_cells'] == 494,
                      'first rejection binding')
                out = inspect_prefix(row, m, direct, veto[:, win], hard[:, win],
                                     {b: low[b][win] for b in BANDS}, a, sign, offset, refusal, known)
                out['v145'] = {key: a[key] for key in ('stamp_ns', 'version', 'status', 'why', 'stats',
                    'target', 'measured_pose', 'grid_root', 'path_poses', 'remaining_goal_m', 'measured_m2',
                    'executed_support_cells', 'executed_measured_cells', 'swept_support_cells')}
                out['v145'].update(world_y_m=round(p['y'], 2), retained_complete_ht=False,
                    next_unexecuted_edge=dict(j=j, direct=494, veto=0, **fronts))
                absent = [r['local_j'] for r in out['gates']['missing']]
        if i >= first:
            # Only a persistence check. The already materialised v145 values are immutable.
            cols = np.array(absent)-cy+120
            check(min(cols) >= 0 and max(cols) < 241, 'later gate outside crop')
            count = int(valid[cols].sum())
            persisted['all_unavailable' if count == 0 else 'all_available' if count == len(cols)
                      else 'partial'] += 1
    check(prism_exit == result['whole_prism_first_outside_ns'] == pair['whole_prism_first_outside_ns']
          and abs(distance-sweep['distance_m']) < 1.e-6 and result['final_support']['executed_measured_cells']
          == nav[-1]['executed_measured_cells'] == nav[-1]['executed_support_cells'] == 475
          and len(prior_versions) == result['actions']['moves_with_prior_gates_on_plan']
          and result['actions']['moves'] == first and len(rows)-first-1 == refusal['subsequent_stopped']
          and persisted == pair['first_rejection']['later_observations_including_first']
          and sorted(observed) == lane['observed_segments']['four_allowed']
          and sorted(verified) == sorted(expected) and len(verified) == pair['scored_and_direct_actual_edges'],
          'run summary differs from raw evidence')
    out.update(source=root.name, channel=channel, hashes={**pair['hashes'],
               'grade_prefix_json': digest(baseline), 'refusal.json': digest(root/'refusal.json'),
               'lane.json': digest(root/'lane.json'), 'strip_v145': refusal['strip_sha256'],
               'ht_cdr_v145_recorded': refusal['ht_cdr_sha256']},
               actual=dict(frames=len(rows), arrived=False, moves=first, distance_xy_m=metres(first),
                           distance_3d_m=distance, delta_z_m=traj[-1]['z']-traj[0]['z'],
                           world_y_m=[start_y, round(traj[-1]['y'], 2)], prior_plan_versions=prior_versions,
                           ingress_plan_versions_outside_middle=ingress_versions,
                           whole_prism_first_outside_s=prism_exit/1.e9, middle_verified_j=sorted(verified),
                           middle_count=len(verified), rejected_frames=len(rows)-first,
                           subsequent_stops=len(rows)-first-1, final_support=result['final_support'],
                           missing_gate_persistence_v145_to_end=dict(persisted),
                           archived_3d_sweep=sweep['envelope']))
    return out, verified, observed, info


def audit():
    pair = read(BASE/'pair10_report.json')
    runs, edges, observed, info = {}, {}, {}, {}
    for way in ('down', 'up'):
        item = next(r for r in pair['runs'] if r['direction'] == way)
        runs[way], edges[way], observed[way], info[way] = audit_run(way, item)
    check(all(info['down'][k] == info['up'][k] for k in ('assets_sha256', 'code_sha256'))
          and all(all(r['arguments'][k] == v for k, v in pair['common_arguments'].items())
                  for r in info.values()), 'different archives')
    shared = sorted(edges['down'].keys() & edges['up'].keys())
    seen = sorted(observed['down'] & observed['up'])
    check(shared == list(range(min(shared), max(shared)+1)) == pair['common_verified_edges']
          and len(seen) == pair['observed_both']['four_allowed']
          and metres(len(shared)) == pair['common_length_xy_m'], 'shared edge range')
    scores = []
    for j in shared:
        record = dict(j=j, world_y_m=[round(39+metres(k), 2) for k in (j, j+1)])
        for way in edges:
            record[way+'_ns'] = edges[way][j]['stamp_ns']
            for band in BANDS:
                record[f'{way}_map_{band}'] = edges[way][j][band]
        scores.append(record)
    check(scores == pair['gate_minima'], 'contemporaneous scores or stamps')
    common = dict(world_x_m=40., world_y_m=[scores[0]['world_y_m'][0], scores[-1]['world_y_m'][1]],
                  verified_j=shared, count=len(shared), length_xy_m=metres(len(shared)),
                  observed_both_j=seen, observed_count=len(seen), gate_minima=scores)
    return dict(runs=runs, common=common, pair_sha256=digest(BASE/'pair10_report.json'),
                scope=['两次独立对向闭环。共同已驶路段按两轮各自获准时刻的 HT 与下一帧位姿核对，未执行同次往返。',
                       '共用 j 从世界 (40, 39) 沿 +y 每格 0.04 m。局部 j 从各自起点沿 +y 计，s2 朝 +y，s6 朝 −y。',
                       'v145 离线直行按同一车头前进、停车、倒回、停车。前缘偏移 12 格，平移阈值 0.50。缺分留空。',
                       '车道只存 19×241 格掩码及中心线两向评分。仅用截至 v145 的帧检查往返，后帧单列。',
                       '实录拒绝为 edge_budget。直行至目标缺少方向分，不能据此唯一归因，无法复原其他路径或扩大搜索预算的结果。',
                       '计划先验门计整条计划。三维扫体为封存复核结果，二维离线支撑不验证未来运动或实际接触。'])


if __name__ == '__main__':
    report = audit()
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(OUT)
