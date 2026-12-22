"""Evidence-only audit of the pinned Garage four-arm study.

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/grade_pair.py
audit() is read-only. The CLI updates only evidence/visual/grade_pair.json.
No ROS, planner, inference, simulation or repair of missing data.
"""
from collections import Counter
from datetime import datetime
import gzip
from hashlib import sha256
import json
from math import ceil, cos, dist, hypot, isfinite, pi, remainder, sin, tau
from pathlib import Path

import numpy as np

if __package__:
    from .garage_hits import CDR, check, digest
    from .grade_lane import BITS, RECORD
else:
    from garage_hits import CDR, check, digest
    from grade_lane import BITS, RECORD

ROOT = Path(__file__).resolve().parents[2]/'evidence/garage'
P = ROOT/'probe_protocol_01'
OUT = ROOT.parent/'visual/grade_pair.json'
PLAN = P/'four_arm_plan.json'
DT, S, EPS = 100_000_000, .04, 1.e-6
MID = range(93, 157)
LOW, HIGH = 42.72, 45.28
BANDS = ('s2', 's6')
FILES = ('protocol_check.json', 'result.json', 'finish.log', 'run.json', 'navigation.jsonl',
         'trajectory.jsonl', 'lane.bin', 'lane.json', 'direction.json', 'sweep.json', 'beams.json',
         'process.log', *(f'ht_{v*DT}.cdr.gz' for v in (144, 145, 146)))


def read(path):
    return json.loads(path.read_bytes())


def ym(j):
    return round(39+S*j, 2)


def spans(items):
    """Keep disjoint runs disjoint, including a genuine empty set."""
    out = []
    for k in sorted(set(items)):
        if not out or k != out[-1][1]+1:
            out.append([k, k])
        else:
            out[-1][1] = k
    return out


def edge_summary(indices):
    ix = sorted(set(indices))
    return dict(j=ix, count=len(ix), length_xy_m=round(len(ix)*S, 2),
                segments_y_m=[[ym(a), ym(b+1)] for a, b in spans(ix)])


def margins(p):
    # Signed clearance along y to the two tangent lines of the end disks.
    # This is a lower bound to the Euclidean clearance, even off the centre line.
    y, roll, pitch, yaw = p
    u = sin(yaw)*cos(pitch)
    v = sin(yaw)*sin(pitch)*sin(roll)+cos(yaw)*cos(roll)
    w = sin(yaw)*sin(pitch)*cos(roll)-cos(yaw)*sin(roll)
    span = .485*abs(u)+.37*abs(v)
    return y-span+min(0., w)-42., 46.-y-span-max(0., w)


def sweep(a, b):
    """Continuous under linear XYZ, unwrapped RPY. Bound corner chord error."""
    p = [a[k] for k in ('y', 'roll', 'pitch', 'yaw')]
    delta = [b[k]-a[k] for k in ('y', 'roll', 'pitch', 'yaw')]
    delta[3] = remainder(delta[3], tau)
    angle = sum(map(abs, delta[1:]))
    parts = max(1, ceil(angle/.01))
    pad = hypot(.485, .37, 1.)*(angle/parts)**2/8+1.e-10
    samples = [margins([x+d*step/parts for x, d in zip(p, delta)]) for step in range(parts+1)]
    return [min(side)-pad for side in zip(*samples)]


def retained(root, event, row, nav, context):
    """Bind the v144–146 CDR to every strip mask and centre-line value."""
    t = event['stamp_ns']
    path = root/f'ht_{t}.cdr.gz'
    blob = gzip.decompress(path.read_bytes())
    check(sha256(blob).hexdigest() == event['ht_sha256'], 'retained CDR hash')
    c = CDR(blob, t)
    header = [c.number('d') for _ in range(10)]
    check(header == [S, 9.64, 9.64, *event['center'], 0., 0., 0., 1.], 'CDR origin')
    keys = [c.string() for _ in range(c.number('I'))]
    basic = [c.string() for _ in range(c.number('I'))]
    check(keys == event['layers'] and basic == ['h'] and c.number('I') == len(keys), 'layers')
    mid = 120+int(row['centre_ij'][0])
    for key in keys:
        dims = [(c.string(), c.number('I'), c.number('I')) for _ in range(c.number('I'))]
        check(dims == [('column_index', 241, 58081), ('row_index', 241, 241)]
              and c.number('I') == 0 and c.number('I') == 58081, 'CDR layout')
        layer = np.frombuffer(c.take(58081*4), '<f4').reshape(241, 241).T
        if key in BITS:
            check(np.array_equal(layer[mid-9:mid+10, :][::-1, ::-1],
                                 (row['flags'] >> BITS.index(key)) & 1), 'CDR mask '+key)
        if key in ('h', 'slope_y', *BANDS):
            check(layer[mid, ::-1].tobytes() == row[key].tobytes(), 'CDR band '+key)
    check(c.number('H') == c.number('H') == 0 and c.at == len(c.data), 'CDR tail')
    summary = dict(version=nav['version'], stamp_ns=t, source=nav['prefix_source'], status=nav['status'],
                   ok=nav['ok'], centre=row['centre_ij'].tolist(), grid_cdr_sha256=event['ht_sha256'],
                   archive_sha256=digest(path), strip_sha256=event['lane_sha256'])
    if context is not None:
        check(all(context[k] == v for k, v in summary.items()), 'upstream CDR summary')
    return summary


def reader(row, origin, offset, j, band, low):
    """Read exactly one measured front cell. j is registered to world (40,39)."""
    k = j-origin
    if not row['in_view'] or not 0 <= k < 241:
        return None
    flags = {name: bool(row['flags'][9, k] & (1 << bit)) for bit, name in enumerate(BITS)}
    val = float(row[band][k])
    minimum = float(low[band][k])
    return dict(j=j, local_j=j-offset, world_y_m=ym(j), channel=band,
                score=val if isfinite(val) else None, history_min=minimum if isfinite(minimum) else None,
                **flags)


def edge(row, origin, offset, j, direct, low, a, b, bounds, band):
    k = j-origin
    check(12 <= k <= 227 and row['in_view'], 'edge outside archived strip')
    fronts = {}
    for name, delta in [('s2', 12), ('s6', -12)]:
        fronts[name] = [reader(row, origin, offset, j+delta+u, name, low) for u in (0, 1)]
    def allowed(group):
        return all(v['me'] and v['score'] is not None and v['history_min'] >= .50 for v in group)
    count = int(direct[:, k-12:k+14].sum())
    post = (b['executed_support_cells'] == b['executed_measured_cells'] == 494
            and not any(b['executed_'+f+'_cells'] for f in ('hard', 'unsupported', 'prior')))
    supported = count == 494 and post and not a['prior_gates'] and allowed(fronts[band])
    return dict(j=j, world_y_m=[ym(j), ym(j+1)], authorized_v=a['version'], observed_v=b['version'],
                authorized_ns=a['stamp_ns'], observed_ns=b['stamp_ns'], source=a['prefix_source'],
                direct=count, feedback_direct_494=post, channel=band, clearance_lower_m=bounds,
                travel_supported=supported, both_allowed=supported and all(map(allowed, fronts.values())),
                fronts=fronts)


def check_lane(edges, lane, observed):
    expected = lane['steps']
    check(len(expected) == len(edges) and sorted(observed) == lane['observed_segments']['four_allowed'],
          'middle edge extent')
    for item, ref in zip(edges, expected):
        check(item['j'] == ref['j'] and item['authorized_ns'] == ref['authorized_ns']
              and item['observed_ns'] == ref['observed_ns'] and item['direct'] == ref['body_direct']
              and item['feedback_direct_494'] == ref['after_494_direct']
              and item['travel_supported'] == ref['actual_supported']
              and item['both_allowed'] == (ref['actual_supported'] and ref['both_fronts_above_threshold']),
              'official lane execution')
        for key in BANDS:
            for g, r in zip(item['fronts'][key], ref['gates'][key], strict=True):
                check((g['j'], g['score'], g['fresh']) == (r['y'], r['score'], r['fresh']), 'gate detail')


def window(traj, nav, boundaries, middle, sign, direction, edges):
    # The fixed study interval is indexed by centre position. Endpoint contact,
    # crossing beyond it, and clearance of the tilted prism are separate facts.
    y = [p['y'] for p in traj]
    entry, exit_ = (LOW, HIGH) if sign > 0 else (HIGH, LOW)
    first = lambda pred: next((i+1 for i, v in enumerate(y) if pred(sign*v)), None)
    enter = first(lambda v: v >= sign*entry-EPS)
    at_exit = first(lambda v: v >= sign*exit_-EPS)
    beyond = first(lambda v: v > sign*exit_+EPS)
    clear = []
    for i, gap in enumerate(boundaries):
        if min(gap) > 0:
            clear.append(i+1)
    sections = []
    for start, end in spans(clear):
        steps = boundaries[start-1:end]
        section = y[start-1:end+1]
        sections.append(dict(from_v=start, to_v=end+1, intervals=len(steps),
                             y_from_to_m=[section[0], section[-1]], range_y_m=[min(section), max(section)],
                             min_lower_m=list(map(min, zip(*steps)))))
    selected = [k for k in middle if k in clear]
    moving = [k for k in middle if traj[k]['signed_m'] or traj[k]['turn_rad']]
    def direct(s, kind):
        return (s[kind+'_support_cells'] == s[kind+'_measured_cells'] > 0 and
                all(s[kind+'_'+f+'_cells'] == 0 for f in ('prior','unsupported','hard')))
    measured = [k for k in middle if direct(nav[k], 'executed')]
    plans = [k for k in moving if direct(nav[k-1], 'swept')]
    scored = [k for k in moving if nav[k-1]['scored_gates'] > 0 and not nav[k-1]['prior_gates']]
    orig = direction['region_summaries']['middle']
    lower = list(map(min, zip(*(boundaries[k-1] for k in middle)))) if middle else None
    if middle:
        check(len(middle) == orig['intervals'] and len(moving) == orig['moving_intervals']
              and len(measured) == orig['measured_feedback_sources'].get('direct_only', 0)
              and len(plans) == orig['authorizing_plan_support'].get('direct_only', 0)
              and len(scored) == orig['authorizing_plan_gates'].get('scored_only', 0)
              and all(u <= v+1.e-7 for u, v in zip(lower, orig['swept_min_margin_lower_m'])),
              'middle geometry/support summary')
    complete = any(end-start+1 >= 64 and abs(y[start-1]-entry) < EPS and abs(y[end]-exit_) < EPS
                   for start, end in spans(middle))
    check(complete == direction['criteria']['complete_middle_pass'], 'middle passage mismatch')
    return dict(entry_v=enter, exit_boundary_v=at_exit, beyond_exit_v=beyond,
                first_inside_v=first(lambda v: sign*entry+EPS < v < sign*exit_-EPS),
                through=complete, intervals=len(middle), moving=len(moving), feedback_direct=len(measured),
                plans_direct=len(plans), plans_scored_only=len(scored), clear_intervals=len(selected),
                min_clearance_lower_m=lower, upstream_min_clearance_m=orig.get('swept_min_margin_lower_m'),
                verified=edge_summary(e['j'] for e in edges if e['travel_supported']),
                both_fronts=edge_summary(e['j'] for e in edges if e['both_allowed'])), sections


def audit_arm(root, way, profile, manifest):
    sign, offset, band = (1, 0, 's2') if way == 'down' else (-1, 250, 's6')
    seal, cfg, result, mesh, beams = (read(root/k) for k in
        ('protocol_check.json','run.json','result.json','sweep.json','beams.json'))
    finish = json.loads((root/'finish.log').read_text().strip().removeprefix('GARAGE_DONE '))
    check(seal['run'] == root.name and seal['returncode'] == 0 and seal['profile_check']['matches_preparation']
          and seal['profile_check']['prefix_profile'] == profile and seal['profile_check']['direction'] == way
          and datetime.fromisoformat(seal['finished_utc']) > datetime.fromisoformat(seal['started_utc'])
          and seal['run_sha256'] == digest(root/'run.json') and seal['finish_sha256'] == digest(root/'finish.log')
          and seal['process_log_sha256'] == digest(root/'process.log') and result['audit_complete'],
          'missing or altered closure')
    check(cfg['arguments'] == read(P/f'{way}_{profile}.json')['arguments']
          and cfg['assets_sha256'] == manifest['assets_sha256']
          and mesh['mesh_sha256'] == beams['mesh_sha256'] == cfg['assets_sha256']['garage_dae']
          and beams['table_sha256'] == cfg['assets_sha256']['rays'] and mesh['triangles'] == 84313
          and mesh['ok'] == result['sweep_ok'] and beams['ok'] == result['beams_ok'], 'native evidence')
    direction = read(root/'direction.json')['runs'][0]
    lane = read(root/'lane.json')['runs'][0]
    check(lane['direction'] == way and lane['run'] == root.name and
          all(digest(root/k) == v for k, v in lane['hashes'].items()) and
          all(lane['hashes'][k] == v for k, v in direction['raw_sha256'].items()) and
          lane['hashes']['trajectory.jsonl'] == mesh['trajectory_sha256'] == beams['trajectory_sha256']
          == result['trajectory_sha256'] and lane['hashes']['navigation.jsonl'] == result['navigation_sha256']
          == seal['profile_check']['navigation_sha256'], 'upstream raw hashes')
    context = root/'context_cdr.json'
    contexts = {v['version']: v for v in read(context)['frames']} if context.is_file() else {}
    traj = list(map(json.loads, (root/'trajectory.jsonl').read_bytes().splitlines()))
    events = list(map(json.loads, (root/'navigation.jsonl').read_bytes().splitlines()))
    ht, nav, paths = [[r.get('result',r) for r in events if r['topic'] == key]
                      for key in ('ht','navigation_status','path')]
    strips = np.fromfile(root/'lane.bin', RECORD)
    count = len(traj)
    check(count == len(strips) == len(nav) == len(paths) == len(ht) == seal['frames'] == finish['frames']
          == result['frames'] == mesh['poses'] == beams['frames'] and count*DT == finish['stamp_ns']
          == finish['nav_ack_ns'] and mesh['checked_stamp_range_ns'] == [DT, count*DT]
          and result['arrived'] == finish['at_final_goal'] and count-1 == len(direction['steps']), 'extent')
    old = read(ROOT/f'grade10_{way}_01/refusal.json')
    cells = sorted([r['local_j'] for r in old['straight_centreline']['missing']], key=abs)
    stop = sign*old['measured_pose'][1]
    check(old['frame'] == 145 and old['original_verdict'] == 'edge_budget' and abs(stop-5.76) < EPS
          and cells == [sign*j for j in range(256, 263)], 'wrong historical diagnostic')
    # A current window replaces soft evidence only there. No later values are used.
    hard, veto = np.zeros((2, 19, 1201), bool)
    low = {b: np.full(1201, np.inf) for b in BANDS}
    observed, edges, clear_edges, bounds, middle, archived = set(), [], [], [], [], []
    selections, proof_events, proof_moves, carried, motion_sources = Counter(), [], [], Counter(), Counter()
    first_scores, first_used, invalid_uses = {}, {}, []
    first_all = first_beyond = first_route = v145 = None
    for i, (p, a, event, row, path) in enumerate(zip(traj, nav, ht, strips, paths, strict=True)):
        v, t = i+1, (i+1)*DT
        check(t == p['stamp_ns'] == event['stamp_ns'] == row['stamp_ns'] == a['stamp_ns']
              == a['map_ns'] == a['plan_ns'] == path['stamp_ns'] and v == a['version']
              and a['prefix_profile'] == profile and a['search_profile'] == 'baseline'
              and path['poses'] == a['path_poses'] and (a['ok'] or not path['poses'])
              and a['requested_goal'] == [0., 10.*sign, sign*pi/2]
              and dist([p['x'],p['y']], [40+p['map_x'],ym(offset)+p['map_y']]) < EPS
              and dist(a['measured_pose'][:2], [p['map_x'],p['map_y']]) < EPS
              and abs(remainder(p['yaw']-a['measured_pose'][2], tau)) < EPS, f'pose or clock v{v}')
        check(row['in_view'] and event['resolution'] == S
              and row['centre_ij'].tolist() == [round(x/S) for x in event['center'][:2]]
              and sha256(row.tobytes()).hexdigest() == event['lane_sha256']
              and row['grid_sha256'].tobytes().hex() == event['ht_sha256'], f'strip v{v}')
        if 144 <= v <= 146:
            archived.append(retained(root, event, row, a, contexts.get(v)))
        origin = int(row['centre_ij'][1])+offset-120
        check(-400 <= origin <= 560, 'strip outside diagnostic range')
        win = slice(origin+400, origin+641)
        m = {key: (row['flags'] & (1 << j)) != 0 for j, key in enumerate(BITS)}
        hard[:, win] |= m['hard']
        veto[:, win] = (veto[:, win] & ~m['fresh']) | hard[:, win] | m['ob']
        direct = m['me'] & ~veto[:, win]
        valid = (m['v'] & m['ph'] & ~m['ob'])[9]
        for key in BANDS:
            check(np.array_equal(np.isfinite(row[key]), valid)
                  and ((row[key][valid] >= 0) & (row[key][valid] <= 1)).all(), 'direction score mask')
            low[key][win] = np.fmin(low[key][win], row[key])
        history = {k: low[k][win] for k in BANDS}
        ix = np.arange(max(93, origin+12), min(157, origin+228))
        ks = ix-origin
        eligible = np.lib.stride_tricks.sliding_window_view(direct.all(axis=0), 26)[ks-12].all(axis=1)
        for key, shift in [('s2', 12), ('s6', -12)]:
            for col in (ks+shift, ks+shift+1):
                eligible &= valid[col] & (history[key][col] >= .50)
        observed.update(ix[eligible].tolist())
        samples = [reader(row, origin, offset, j+offset, band, history) for j in cells]
        for sample in samples:
            if sample and sample['score'] is not None:
                first_scores.setdefault(str(sample['local_j']), dict(v=v, score=sample['score'],
                    me=sample['me'], fresh=sample['fresh']))
        if v >= 145 and first_all is None and all(q and q['me'] and q['score'] is not None
                                                 and q['history_min'] >= .50 for q in samples):
            first_all = v
        if v >= 145 and first_route is None and a['ok'] and not a['intermediate'] and not a['at_final_goal'] \
                and a['planned_end'] and dist(a['planned_end'], a['requested_goal']) < EPS:
            first_route = v
        if v == 145:
            v145 = {key: a[key] for key in ('stamp_ns','status','why','prefix_source','intermediate',
                'planned_end','path_m','word','prior_gates','scored_gates','swept_measured_cells')}
            v145.update(world_y_m=p['y'], tracked=samples, ht_sha256=event['ht_sha256'])
        choice = a['status'] == 'verified_prefix' and a['ok'] and not a['revalidated']
        source = a['prefix_source']
        if choice:
            selections[source] += 1
        if a['revalidated']:
            carried[source or 'final_goal'] += 1
        if choice and source == 'direction_probe':
            proof = a.get('probe_proof')
            check(proof and proof['version'] == v and proof['root'] == a['grid_root']
                  and proof['return_end'][:3] == proof['root'][:3] and proof['return_word']
                  and dist(proof['measured_start'][:3], a['measured_pose'][:3]) < EPS
                  and dist(proof['return_pose'][:2], a['measured_pose'][:2]) < EPS
                  and abs(remainder(proof['return_pose'][2]-a['measured_pose'][2], tau)) < EPS,
                  'unbound probe proof')
            proof_events.append(dict(version=v, missing_reader=proof['missing_reader'],
                                     proposal_end=a['planned_end'], return_word=proof['return_word']))
        if v == count:
            continue
        q, b = traj[i+1], nav[i+1]
        action = ('forward' if q['signed_m'] > 0 else 'reverse' if q['signed_m'] < 0
                  else 'pivot' if q['turn_rad'] else 'hold')
        check(q['source_version'] == v and q['nav_ack_ns'] == t and not (q['turn_rad'] and q['signed_m'])
              and (action == 'hold' or (a['ok'] and q['source_plan_ns'] == t and path['poses'] > 0)),
              f'feedback v{v+1}')
        if action != 'hold':
            motion_sources[source or 'final_goal'] += 1
            if choice and source == 'direction_probe':
                proof_moves.append(dict(authorized_v=v, observed_v=v+1, action=action,
                                        signed_m=q['signed_m'], turn_rad=q['turn_rad']))
        gap = sweep(p, q)
        bounds.append(gap)
        official = direction['steps'][i]
        check(official['stamp_ns'] == [t, t+DT] and official['version_before'] == v
              and official['map_feedback_version'] == v+1, 'upstream timing')
        if LOW-1.e-9 <= (p['y']+q['y'])/2 <= HIGH+1.e-9:
            check(min(p['y'],q['y']) >= LOW-EPS and max(p['y'],q['y']) <= HIGH+EPS,
                  'step straddles study boundary, clipping required')
            middle.append(v)
        j = round((min(p['y'],q['y'])-39)/S)
        endpoints = (j, j+1) if sign > 0 else (j+1, j)
        exact = action == 'forward' and all(
            dist([r['x'],r['y']], [40.,ym(k)]) < EPS and abs(remainder(r['yaw']-sign*pi/2,tau)) < EPS
            for r,k in zip((p,q), endpoints))
        matched = exact and a['word'].startswith('F') and dist(path['start'][:2], p['odom_xyz'][:2]) < EPS \
            and dist(path['next_xy'], q['odom_xyz'][:2]) < EPS and abs(path['next_yaw']-sign*pi/2) < EPS
        current = None
        if matched and (j in MID or min(gap) > 0 or sign*p['map_y'] <= stop+EPS < sign*q['map_y']):
            current = edge(row, origin, offset, j, direct, history, a, b, gap, band)
            if j in MID:
                edges.append(current)
            if min(gap) > 0 and current['both_allowed']:
                clear_edges.append(j)
        if exact:
            for sample in samples:
                if sample and sample['local_j'] in (round(p['map_y']/S)+12*sign, round(p['map_y']/S)+13*sign):
                    key = str(sample['local_j'])
                    first_used.setdefault(key, dict(authorized_v=v, observed_v=v+1))
                    if not sample['me'] or sample['score'] is None or sample['history_min'] < .50:
                        invalid_uses.append(dict(v=v, local_j=sample['local_j']))
        if first_beyond is None and sign*q['map_y'] > stop+EPS:
            first_beyond = dict(authorized_v=v, observed_v=v+1, authorized_ns=t, observed_ns=t+DT,
                action=action, source=source, status=a['status'], world_y_m=[p['y'], q['y']],
                map_y_m=[p['map_y'], q['map_y']], feedback_signed_m=q['signed_m'],
                prior_gates_on_plan=a['prior_gates'], new_direction_probe=choice and source == 'direction_probe',
                front_readers=current['fronts'][band] if current else None,
                edge_verified=current['travel_supported'] if current else None, ht_sha256=event['ht_sha256'])
    check_lane(edges, lane, observed)
    region, clear = window(traj, nav, bounds, middle, sign, direction, edges)
    return dict(name=root.name, profile=profile, way=way, channel=band, frames=count,
                archive_utc=[seal['started_utc'], seal['finished_utc']], hashes=lane['hashes'],
                native=dict(mesh_sha256=mesh['mesh_sha256'], sweep_ok=mesh['ok'], beams_ok=beams['ok'],
                            flagged_intervals=mesh['envelope']['flagged_intervals'], flagged_hits=beams['flagged_hits']),
                mission_passed=result['mission_passed'], arrived=result['arrived'], remaining_m=result['remaining_m'],
                world_y_m=[traj[0]['y'],traj[-1]['y']], middle=region, clear=clear,
                clear_verified_both_fronts=edge_summary(clear_edges), observed_middle=edge_summary(observed),
                edges=edges, retained=archived, context_checked=bool(contexts), v145=v145,
                first_beyond=first_beyond, first_final_plan_after_anchor_v=first_route,
                tracked=dict(local_j=cells, first_valid=first_scores, all_scored_v=first_all,
                             matched_forward_use=first_used, unavailable_matched_uses=invalid_uses),
                probe=dict(new_choices=dict(selections), proof_choices=proof_events,
                           proof_choices_with_motion=proof_moves, revalidations=dict(carried),
                           motions_by_source=dict(motion_sources)))


def paired(a, b):
    """Intersect verified edges by world index, with each leg's own prior HT."""
    idx = [{r['j']: r for r in arm['edges'] if r['travel_supported']} for arm in (a,b)]
    shared = sorted(idx[0].keys() & idx[1].keys())
    gates = []
    for j in shared:
        q = dict(j=j, world_y_m=[ym(j), ym(j+1)])
        for way, records in zip(('down','up'), idx):
            q[way+'_ns'] = records[j]['authorized_ns']
            for band in BANDS:
                values = [v['score'] for v in records[j]['fronts'][band]]
                q[way+'_map_'+band] = None if None in values else min(values)
        gates.append(q)
    allowed = [j for j in shared if all(m[j]['both_allowed'] for m in idx)]
    def intersection(key):
        return edge_summary(set(a[key]['j']) & set(b[key]['j']))
    return dict(verified=edge_summary(shared), both_fronts=edge_summary(allowed),
                full_middle_both=all(r['middle']['through'] for r in (a,b)) and allowed == list(MID),
                both_beyond_exit=all(r['middle']['beyond_exit_v'] is not None for r in (a,b)),
                both_arrived=all(r['arrived'] for r in (a,b)),
                observed=intersection('observed_middle'),
                wider_clear_verified=intersection('clear_verified_both_fronts'), gate_minima=gates)


def official_run(ref, arm):
    tracked = arm['tracked']
    beyond = arm['first_beyond']
    check(ref['run'] == arm['name'] and ref['profile'] == arm['profile']
          and ref['channel'] == arm['channel'] and ref['frames'] == arm['frames']
          and ref['mission'] == arm['mission_passed'] and ref['remaining_m'] == arm['remaining_m']
          and ref['first_position_beyond_old_stop_v'] == (beyond and beyond['observed_v'])
          and ref['first_final_route_at_or_after_reference_v'] == arm['first_final_plan_after_anchor_v']
          and ref['first_valid_score'] == tracked['first_valid']
          and ref['all_tracked_measured_and_scored_at_or_after_reference_v'] == tracked['all_scored_v']
          and ref['unavailable_matched_uses'] == tracked['unavailable_matched_uses']
          and {k: {u: v[u] for u in ('authorized_v','observed_v')}
               for k,v in ref['first_matched_forward_use'].items()} == tracked['matched_forward_use']
          and ref['new_prefix_choices'] == arm['probe']['new_choices']
          and ref['motions_by_authorizing_source'] == arm['probe']['motions_by_source']
          and ref['revalidations'] == arm['probe']['revalidations']
          and ref['proof_backed_probe_choices_with_immediate_movement']
          == len(arm['probe']['proof_choices_with_motion'])
          and all(ref['hashes'][k] == v for k,v in arm['hashes'].items()), 'official prefix comparison')
    for item in arm['retained']:
        check(item['grid_cdr_sha256'] == ref['reference_window'][str(item['version'])]['ht_sha256'],
              'official HT archive version')


def references(runs, pairs):
    verified = {}
    for way in ('down','up'):
        historical = f'grade10_{way}_01'
        progress, probe = (f'grade10_{way}_{pf}_01' for pf in ('progress','probe'))
        for suffix, names in [('historical_to_progress', {'candidate':progress}),
                              ('same_version', {'reference':progress, 'candidate':probe})]:
            path = P/f'{way}_{suffix}.json'
            if not path.is_file() or not all(k in runs for k in names.values()):
                continue
            r = read(path)
            check(r['reference_v'] == 145 and r['diagnostic_anchor'] == historical
                  and r['anchor_refusal_sha256'] == digest(ROOT/historical/'refusal.json'), 'diagnostic anchor')
            for role, name in names.items():
                official_run(r[role], runs[name])
            verified[path.name] = dict(sha256=digest(path), checked_runs=list(names.values()))
    if pairs:
        # Find optional upstream pair_report/audit_lane outputs by schema, not by outcome.
        for path in sorted(set(P.glob('*.json')) | set(ROOT.glob('*pair*.json'))):
            r = read(path)
            if not isinstance(r, dict) or not isinstance(r.get('runs'), list) or len(r['runs']) != 2:
                continue
            names = [v.get('name', v.get('run')) for v in r['runs'] if isinstance(v, dict)]
            if len(names) != 2 or not all(k in runs for k in names):
                continue
            if len({runs[k]['profile'] for k in names}) != 1:
                continue
            pair = pairs[runs[names[0]]['profile']]
            if 'common_verified_edges' in r:
                check(r['common_verified_edges'] == pair['verified']['j']
                      and abs(r['common_length_xy_m']-pair['verified']['length_xy_m']) < EPS
                      and r['gate_minima'] == pair['gate_minima'], 'official pair_report')
            elif isinstance(r.get('pair'), dict) and 'verified_actual' in r['pair']:
                check(r['pair']['verified_actual'] == pair['verified']['j']
                      and r['pair']['both_fronts_above_threshold_in_both_maps'] == pair['both_fronts']['j'],
                      'official audit_lane')
            else:
                continue
            verified[str(path.relative_to(ROOT))] = dict(sha256=digest(path), checked_runs=names)
    return verified


def audit():
    plan, manifest = read(PLAN), read(P/'manifest.json')
    check(plan['protocol_sha256'] == digest(P/'manifest.json')
          and plan['identity_sha256'] == digest(P/'pinned/identity.json')
          and digest(ROOT/'pair10_report.json') == manifest['preparations']['previous_report'],
          'study protocol or reference changed')
    names = [q['run'] for q in plan['arms']]
    check(names == [f'grade10_{way}_{pf}_01' for way in ('down','up') for pf in ('progress','probe')],
          'wrong arm list')
    pending, invalid, runs, pairs, refs = {}, {}, {}, {}, {}
    identity = None
    for name in names:
        root = ROOT/name
        missing = [k for k in FILES if not (root/k).is_file() or not (root/k).stat().st_size]
        if missing:
            pending[name] = dict(state='awaiting_archive' if root.is_dir() else 'plan_only', missing=missing)
            continue
        try:
            _, way, profile, _ = name.split('_')
            code = read(root/'run.json')['code_sha256']
            if identity is None:
                identity = code
            check(identity == code, 'different builds')
            runs[name] = audit_arm(root, way, profile, manifest)
        except (ValueError, KeyError, IndexError, OSError, TypeError) as exc:
            invalid[name] = str(exc)
    release = P/'released.json'
    released = None
    if release.is_file():
        r = read(release)
        check(r['plan_sha256'] == digest(PLAN) and r['GPU_use_released']
              and [v['run'] for v in r['runs']] == names, 'wrong release record')
        for item in r['runs']:
            if item['run'] in runs:
                seal = read(ROOT/item['run']/'protocol_check.json')
                check(all(seal[k] == v for k, v in item.items()), 'release differs from closure')
        released = dict(sha256=digest(release), observed_utc=r['observed_utc'])
    if len(runs) == 4 and released:
        for profile in ('progress','probe'):
            pairs[profile] = paired(*(runs[f'grade10_{way}_{profile}_01'] for way in ('down','up')))
    try:
        refs = references(runs, pairs)
    except (ValueError, KeyError, IndexError, OSError, TypeError) as exc:
        invalid['official'] = str(exc)
        pairs = {}
    return dict(complete=bool(pairs) and not invalid, pending=pending, invalid=invalid, runs=runs,
                pairs=pairs, official=refs, release=released, plan_sha256=digest(PLAN),
                middle_world_y_m=[LOW, HIGH], prior_centres_xy_m=[[40.,39.],[40.,49.]], radius_m=3.,
                scope=['四臂均封存且具备释放记录后才输出同版双向配对。历史停车位置和缺分读格只用于离线定位。',
                       '物理轨迹按原生世界坐标。j 从 (40,39) 沿 +y 计，每条边从 j 到 j+1，投影长 0.04 m。',
                       '固定中央区间用车心界定，记录触及入口、到达出口、越过出口。净空另核对整车，两个起点圆盘仅作比较。',
                       '净空为 0.97×0.74×1 m 倾斜棱柱到两条圆盘切线的保守下界，顺序南、北。相邻回读间按线性 XYZ 和展开欧拉角插值，包含弦误差。',
                       '仅认前帧授权路径首步和后帧实体严格对齐的整格直行边。双前缘含相反朝向诊断，实际方向为下坡 s2、上坡 s6。无分不按低分。',
                       '整车 494 格支撑与方向门按当帧条带及此前否决史复核。先验门计整条在用计划。已看见、执行、回程提案和实际到达分开。',
                       '原生网格扫体和激光抽样沿用已封存报告，核对其资产与轨迹散列。未重新求交，也不推断采样间的真实接触。'])


if __name__ == '__main__':
    report = audit()
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(OUT, 'checked', list(report['runs']), 'pending', list(report['pending']),
          'invalid', report['invalid'], 'complete', report['complete'])
    if report['invalid']:
        raise SystemExit(1)
