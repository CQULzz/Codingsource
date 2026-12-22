"""Audit only closed ingress trials. No ROS, planner, simulation or GPU.

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/ingress_lane.py
audit() and load_grid(way, n) are read-only. The CLI writes only ingress_lane.json.
"""
import gzip
from hashlib import sha256
import json
from math import dist, isfinite, pi, remainder, tau
from pathlib import Path

import numpy as np

if __package__:
    from . import grade_pair as gp
else:
    import grade_pair as gp

ROOT, DT, S, EPS = gp.ROOT, gp.DT, gp.S, gp.EPS
P = ROOT/'ingress_protocol_01'
OUT = ROOT.parent/'visual/ingress_lane.json'
WINDOW = range(167, 174)
check, digest, read = gp.check, gp.digest, gp.read


def inputs(way):
    check(way in ('down', 'up'), 'direction')
    root = ROOT/f'grade10_{way}_ingress_01'
    folder = P/f'{way}_capture'
    required = [root/name for name in (*gp.FILES, 'context_cdr.json', 'ingress.json')]
    required += [P/f'{way}_{name}.json' for name in ('exit','cdr','comparison')]
    required += [folder/name for name in ('records.jsonl','summary.json')]
    missing = [str(path.relative_to(ROOT)) for path in required if not path.is_file() or not path.stat().st_size]
    return root, folder, missing


def bind_window(way, root, folder):
    seal, closed = read(root/'protocol_check.json'), read(P/f'{way}_exit.json')
    summary, report = read(folder/'summary.json'), read(P/f'{way}_cdr.json')
    check(seal['receipt_sha256'] == digest(P/f'{way}_exit.json') and seal['observer_window_complete']
          and closed['closed'] and closed['run'] == seal['run'] == root.name
          and seal['observer_exit'] == closed['observer_exit'] == closed['exit'] == 0
          and seal['profile']['matches_preparation'] and seal['profile']['direction'] == way
          and seal['profile']['prefix_profile'] == 'probe' and seal['profile']['frames'] == seal['frames']
          and seal['process_log_sha256'] == digest(root/'process.log')
          and seal['run_sha256'] == digest(root/'run.json') and seal['finish_sha256'] == digest(root/'finish.log')
          and closed['observer_summary'] == summary, 'archive seal')
    check(summary['ok'] and report['ok'] and digest(folder/'records.jsonl') == summary['records_sha256']
          == report['records_sha256'] and summary['samples'] == report['samples'] == 42
          and all(digest(root/k) == v for k,v in report['original_sha256'].items()), 'observer binding')
    records = list(map(json.loads, (folder/'records.jsonl').read_bytes().splitlines()))
    ht = [r for r in records if r['topic'] == 'ht']
    check(len(records) == 42 and [r['version'] for r in ht] == list(WINDOW)
          and [r['version'] for r in report['frames']] == list(WINDOW), 'observer coverage')
    return {v:(r, w) for v, r, w in zip(WINDOW, ht, report['frames'], strict=True)}


def decode(way, folder, pair, event, row):
    r, wire = pair
    v, t = r['version'], r['stamp_ns']
    check(t == v*DT == wire['stamp_ns'] == event['stamp_ns'] == row['stamp_ns']
          and r['file'] == f'v{v}_ht_01.cdr.gz', 'observer timestamp')
    path = folder/r['file']
    raw = gzip.decompress(path.read_bytes())
    check(digest(path) == r['gzip_sha256'] and len(raw) == r['cdr_bytes']
          and sha256(raw).hexdigest() == r['cdr_sha256'] == event['ht_sha256']
          == wire['raw_ht_sha256'] == wire['ht_sha256'] == row['grid_sha256'].tobytes().hex()
          and sha256(row.tobytes()).hexdigest() == event['lane_sha256'], 'observer/raw HT hash')
    c = gp.CDR(raw, t)
    check([c.number('d') for _ in range(10)] == [S,9.64,9.64,*event['center'],0.,0.,0.,1.], 'CDR geometry')
    keys = [c.string() for _ in range(c.number('I'))]
    basic = [c.string() for _ in range(c.number('I'))]
    check(keys == event['layers'] and len(keys) == len(set(keys)) == c.number('I') == 20
          and basic == ['h'], 'CDR layers')
    x0, y0 = (round(k/S)-120 for k in event['center'][:2])
    check([x0+120,y0+120] == row['centre_ij'].tolist() and row['in_view'], 'strip origin')
    a = {}
    for name in keys:
        dims = [(c.string(), c.number('I'), c.number('I')) for _ in range(c.number('I'))]
        check(dims == [('column_index',241,58081),('row_index',241,241)] and
              c.number('I') == 0 and c.number('I') == 58081, 'CDR data layout')
        data = np.frombuffer(c.take(58081*4), '<f4').reshape(241,241)[::-1,::-1]
        if name in gp.BITS:
            check(np.all((data == 0) | (data == 1)), 'nonbinary '+name)
            data = data.astype(bool)
            check(np.array_equal(data[:, -x0-9:-x0+10].T, (row['flags'] >> gp.BITS.index(name)) & 1),
                  'observer/strip mask '+name)
        elif name in ('h','slope_y',*gp.BANDS):
            check(data[:, -x0].tobytes() == row[name].tobytes(), 'observer/strip centre line '+name)
        a[name] = data
    check(c.number('H') == c.number('H') == 0 and c.at == len(c.data), 'CDR tail')
    valid = a['v'] & a['ph'] & ~a['ob']
    for k in range(8):
        q = a[f's{k}']
        check(np.array_equal(np.isfinite(q), valid) and np.all((q[valid] >= 0) & (q[valid] <= 1)),
              'invalid score mask')
    a['valid'] = valid
    counts = {key: int(a[key].sum()) for key in (*gp.BITS, 'valid')}
    check(counts['valid'] == event['all_eight_valid'] and all(counts[k] == event[k] for k in gp.BITS if k in event),
          'observer HT counts')
    extent = [round((z+off)*S, 2) for z in (x0,y0) for off in (-.5,240.5)]
    anchor = 39. if way == 'down' else 49.
    world = [round(q+d, 2) for q,d in zip(extent,(40.,40.,anchor,anchor))]
    return a, (x0,y0), dict(version=v, stamp_ns=t, extent_m=extent, world_extent_m=world,
        origin_ij=[x0,y0], center=event['center'], resolution_m=S, counts=counts, ht_sha256=r['cdr_sha256'],
        gzip_sha256=r['gzip_sha256'], lane_sha256=event['lane_sha256'], file=str(path.relative_to(ROOT)))


def load_grid(way, n):
    """Return arrays, (x0,y0), metadata. Integer origin is the lower-left cell centre.

    a[key][iy,ix] uses increasing local y and x. Coordinates are .04*(x0+ix,y0+iy).
    For imshow use origin='lower', interpolation='nearest', extent=meta['world_extent_m']
    or meta['extent_m'] for the local map. Masks are boolean. s0..s7 retain NaN.
    """
    root, folder, missing = inputs(way)
    check(n in WINDOW and not missing, 'only closed v167–173 available')
    records = bind_window(way, root, folder)
    event, = [e for e in map(json.loads, (root/'navigation.jsonl').read_bytes().splitlines())
              if e['topic'] == 'ht' and e['stamp_ns'] == n*DT]
    row, = np.fromfile(root/'lane.bin', gp.RECORD, count=1, offset=(n-1)*gp.RECORD.itemsize)
    return decode(way, folder, records[n], event, row)


def raw_run(root):
    lane = read(root/'lane.json')['runs'][0]
    check(lane['run'] == root.name and all(digest(root/k) == v for k,v in lane['hashes'].items()), 'lane ledger')
    tr = list(map(json.loads, (root/'trajectory.jsonl').read_bytes().splitlines()))
    ev = list(map(json.loads, (root/'navigation.jsonl').read_bytes().splitlines()))
    ht, nav, path = [[r.get('result',r) for r in ev if r['topic'] == topic]
                     for topic in ('ht','navigation_status','path')]
    strips = np.fromfile(root/'lane.bin', gp.RECORD)
    check(len(tr) == len(ht) == len(nav) == len(path) == len(strips) == lane['frames'], 'frame count')
    for v, (t,h,n,p,row) in enumerate(zip(tr,ht,nav,path,strips),1):
        check(v*DT == t['stamp_ns'] == h['stamp_ns'] == p['stamp_ns'] == n['stamp_ns'] == n['map_ns']
              == n['plan_ns'] == row['stamp_ns'] and n['version'] == v and n['path_poses'] == p['poses']
              and h['ht_sha256'] == row['grid_sha256'].tobytes().hex()
              and h['lane_sha256'] == sha256(row.tobytes()).hexdigest()
              and row['centre_ij'].tolist() == [round(x/S) for x in h['center'][:2]]
              and row['in_view'] and h['resolution'] == S, f'clock/strip v{v}')
    return tr, ht, nav, path, strips, lane


def compare(way, data, protocol):
    old_root = ROOT/f'grade10_{way}_probe_01'
    old = raw_run(old_root)
    cmp = read(P/f'{way}_comparison.json')['directions'][way]
    check(cmp['probe']['run'] == old_root.name and cmp['candidate']['run'] == data[-1]['run']
          and cmp['probe']['engine_sha256'] == protocol['old_engine_sha256']
          and cmp['candidate']['engine_sha256'] == protocol['new_engine_sha256']
          and cmp['changed_runtime_files'] == ['scout_navigation/engine.py'], 'opposed revision')
    for trial, key in [(old,'probe'),(data,'candidate')]:
        check(all(cmp[key]['file_sha256'][k] == v for k,v in trial[-1]['hashes'].items()), 'comparison hashes')
    keys = dict(cloud=(0,('cloud_sha256','points')), odometry=(0,('odom_xyz','odom_xyzw','odom_xyyaw')),
                command=(0,('signed_m','turn_rad')), ht_cdr=(1,('ht_sha256',)), grid_root=(2,('grid_root',)),
                route=(2,('status','ok','revalidated','intermediate','prefix_source','planned_end',
                          'path_poses','ingress','word','terminal_word','why','at_final_goal')))
    first = {}
    paired = min(len(old[0]), len(data[0]))
    for key,(k,fields) in keys.items():
        diff = [i+1 for i,(left,right) in enumerate(zip(old[k],data[k]))
                if any(left[f] != right[f] for f in fields)]
        first[key] = diff[0] if diff else None
        stage = cmp['stages'][key]
        check(stage['first_difference_v'] == first[key] and stage['different_v_ranges'] == gp.spans(diff)
              and paired == cmp['paired_frames'], 'official stage '+key)
    def focus(d, v):
        q, h, a = d[0][v-1], d[1][v-1], d[2][v-1]
        return dict(ht_sha256=h['ht_sha256'], lane_sha256=h['lane_sha256'], grid_root=a['grid_root'],
                    status=a['status'], ingress=a['ingress'], word=a['word'], poses=a['path_poses'],
                    command_into_frame=[q['signed_m'],q['turn_rad']], map_y_m=q['map_y'])
    ix = set(WINDOW) | {v for v in first.values() if v is not None}
    rows = {str(v): dict(old=focus(old,v), new=focus(data,v),
            same_ht=old[1][v-1]['ht_sha256'] == data[1][v-1]['ht_sha256']) for v in sorted(ix)}
    return dict(old=old_root.name, new=data[-1]['run'], paired_frames=paired,
                ht_identical_through_v=(first['ht_cdr']-1 if first['ht_cdr'] else paired),
                first_difference_v=first, focus=rows, comparison_sha256=digest(P/f'{way}_comparison.json'))


def at_169(a, origin, row, state, sign, direct, veto, history):
    """Straight route check at the *measured centre*, not the snapped ingress root."""
    x0,y0 = origin
    start = round(state['measured_pose'][1]/S)
    end = round(state['requested_goal'][1]/S)
    band = 's2' if sign > 0 else 's6'
    check(start == sign*168 and end == sign*250, 'v169 centre differs')
    cells = sign*np.arange(156,263)-y0
    gates = sign*np.arange(180,263)-y0
    cover = np.ix_(cells, np.arange(-9,10)-x0)
    measured = int(a['me'][cover].sum())
    available = int(direct[:,cells].sum())
    score = a[band][gates, -x0]
    check(np.array_equal(score,row[band][gates],equal_nan=True), 'steering reader')
    valid = a['valid'][gates,-x0] & a['me'][gates,-x0]
    signed = sign*np.arange(180,263)
    out = dict(local_body_y_j=[sign*156, sign*262], centre_local_j=start, channel=band,
               world_y_m=gp.ym((0 if sign == 1 else 250)+start), required=19*len(cells),
               measured=measured, direct=available, veto=int(veto[:,cells].sum()),
               hard=int(a['hard'][cover].sum()), fresh=int(a['fresh'][cover].sum()),
               plane_valid=int(a['plane_valid'][cover].sum()), readers=len(gates),
               valid=int(valid.sum()), local_j=signed.tolist(),
               score=[float(v) if ok else None for v,ok in zip(score,valid)],
               minimum=float(score[valid].min()) if valid.any() else None,
               below_050_history=signed[history[band][gates] < .50].tolist(),
               previous_executed_cells=state['executed_support_cells'], measured_pose=state['measured_pose'],
               grid_root=state['grid_root'], word=state['word'], ingress=state['ingress'],
               receipt={key:state[key] for key in ('status','path_m','path_poses','planned_end','prior_gates',
                   'scored_gates','gate_margin','swept_support_cells','swept_measured_cells','swept_prior_cells')})
    if state['word'] == 'F'*82:
        check(out['required'] == available == measured == state['swept_measured_cells'] == 2033
              and out['valid'] == state['scored_gates'] == 83 and not state['prior_gates']
              and not out['below_050_history'] and abs(out['minimum']-.50-state['gate_margin']) < 1.e-7,
              'v169 recorded straight plan')
    return out


def examine(way, root, folder, protocol):
    sign, offset, band = (1,0,'s2') if way == 'down' else (-1,250,'s6')
    config = read(root/'run.json')
    result, sweep, beams, direction = [read(root/f'{k}.json') for k in ('result','sweep','beams','direction')]
    proposed = protocol['proposed'][way]
    check(config['arguments'] == proposed['arguments'] and proposed['run'] == root.name
          and config['code_sha256'] == protocol['runtime_sha256']
          and config['assets_sha256'] == protocol['assets_sha256']
          and config['assets_sha256']['garage_dae'] == sweep['mesh_sha256'] == beams['mesh_sha256']
          and config['assets_sha256']['rays'] == beams['table_sha256'], 'frozen inputs')
    archive = bind_window(way, root, folder)
    data = raw_run(root)
    traj, ht, nav, paths, rows, lane = data
    count = len(nav)
    seal = read(root/'protocol_check.json')
    check(count == result['frames'] == seal['frames'] == sweep['poses'] == beams['frames']
          and result['audit_complete'] and result['independent_measured_union_matches']
          and seal['profile']['navigation_sha256'] == result['navigation_sha256'] == lane['hashes']['navigation.jsonl']
          and result['trajectory_sha256'] == lane['hashes']['trajectory.jsonl'] == sweep['trajectory_sha256']
          == beams['trajectory_sha256'] and all(lane['hashes'][k] == v for k,v in direction['runs'][0]['raw_sha256'].items())
          and result['sweep_ok'] == sweep['ok'] and result['beams_ok'] == beams['ok'], 'native audit')
    old = read(ROOT/f'grade10_{way}_01/refusal.json')
    missing = sorted([q['local_j'] for q in old['straight_centreline']['missing']], key=abs)
    check(old['frame'] == 145 and old['original_verdict'] == 'edge_budget' and
          missing == [sign*k for k in range(256,263)], 'old diagnostic anchor')
    history = {key:np.full(801,np.inf) for key in gp.BANDS}
    hard, veto = np.zeros((2,19,801),bool)
    boundaries, edges, clear_j, raw, area, middle = [], [], [], {}, [], []
    all_moves, supported, measured_after, prior_after, prior_plan = [], [], [], [], []
    tracked = {str(j):dict(first_valid=None, first_use=None, all_uses=[]) for j in missing}
    first_all = first_beyond = None
    context = {q['version']:q for q in read(root/'context_cdr.json')['frames']}
    for i,(p,h,a,path,row) in enumerate(zip(traj, ht, nav, paths, rows, strict=True)):
        v = i+1
        check(h['measured_union'] == a['measured_cells'] and a['prior_cells'] == 17393
              and abs(a['measured_m2']-h['measured_union']*S*S) < 1.e-7
              and (not area or a['measured_m2'] >= area[-1]) and a['prefix_profile'] == 'probe'
              and a['requested_goal'] == [0.,sign*10.,sign*pi/2]
              and dist([p['x'],p['y']], [40+p['map_x'],gp.ym(offset)+p['map_y']]) < EPS
              and dist(a['measured_pose'][:2],p['odom_xyz'][:2]) < EPS
              and abs(remainder(a['measured_pose'][2]-p['yaw'],tau)) < EPS, f'area or pose v{v}')
        area.append(a['measured_m2'])
        if 144 <= v <= 146:
            gp.retained(root,h,row,a,context[v])
        origin = int(row['centre_ij'][1])+offset-120
        win = slice(200+origin,441+origin)
        check(0 <= win.start and win.stop <= 801, 'lane bounds')
        masks = {name:(row['flags'] & (1 << bit)) != 0 for bit,name in enumerate(gp.BITS)}
        hard[:,win] |= masks['hard']
        veto[:,win] = (veto[:,win] & ~masks['fresh']) | hard[:,win] | masks['ob']
        direct = masks['me'] & ~veto[:,win]
        valid = (masks['v'] & masks['ph'] & ~masks['ob'])[9]
        for key in gp.BANDS:
            check(np.array_equal(np.isfinite(row[key]),valid)
                  and np.all((row[key][valid] >= 0) & (row[key][valid] <= 1)), 'strip validity')
            history[key][win] = np.fmin(history[key][win],row[key])
        current = {k:history[k][win] for k in gp.BANDS}
        samples = [gp.reader(row,origin,offset,j+offset,band,current) for j in missing]
        for j,sample in zip(missing,samples):
            record = tracked[str(j)]
            if v == 145:
                record['v145'] = sample
            if v == 169:
                record['v169'] = sample
            if sample and sample['me'] and sample['score'] is not None and record['first_valid'] is None:
                record['first_valid'] = dict(v=v,score=sample['score'],fresh=sample['fresh'])
        if v >= 145 and first_all is None and all(s and s['me'] and s['score'] is not None
                                                  and s['history_min'] >= .50 for s in samples):
            first_all = v
        if v in WINDOW:
            grid, xy0, meta = decode(way,folder,archive[v],h,row)
            wire = archive[v][1]
            check(wire['path']['poses'] == a['path_poses'] and wire['word'] == a['word']
                  and wire['ingress'] == a['ingress'] and wire['status'] == a['status']
                  and wire['next_signed_m'] == traj[i+1]['signed_m'] and wire['next_turn_rad'] == traj[i+1]['turn_rad'],
                  'observer plan or feedback mismatch')
            raw[str(v)] = meta
            if v == 169:
                anchor = at_169(grid,xy0,row,a,sign,direct,veto[:,win],current)
        if i+1 == count:
            continue
        nxt, b = traj[i+1], nav[i+1]
        check(nxt['source_version'] == v and nxt['nav_ack_ns'] == v*DT
              and (not (nxt['signed_m'] or nxt['turn_rad']) or
                   (a['ok'] and nxt['source_plan_ns'] == v*DT and path['poses'])), 'feedback provenance')
        gap = gp.sweep(p,nxt)
        boundaries.append(gap)
        if gp.LOW-1.e-9 <= (p['y']+nxt['y'])/2 <= gp.HIGH+1.e-9:
            middle.append(v)
        j = round((min(p['y'],nxt['y'])-39)/S)
        ends = (j,j+1) if sign == 1 else (j+1,j)
        exact = (nxt['signed_m'] > 0 and not nxt['turn_rad'] and a['word'].startswith('F')
                 and dist(path['start'][:2],p['odom_xyz'][:2]) < EPS and dist(path['next_xy'],nxt['odom_xyz'][:2]) < EPS
                 and abs(path['next_yaw']-sign*pi/2) < EPS
                 and all(dist([q['x'],q['y']], [40.,gp.ym(k)]) < EPS and
                         abs(remainder(q['yaw']-sign*pi/2,tau)) < EPS for q,k in zip((p,nxt),ends)))
        if not exact:
            continue
        item = gp.edge(row,origin,offset,j,direct,current,a,b,gap,band)
        all_moves.append(j)
        if item['travel_supported']:
            supported.append(j)
        if item['feedback_direct_494']:
            measured_after.append(v+1)
        if b['executed_prior_cells']:
            prior_after.append(v+1)
        if a['prior_gates']:
            prior_plan.append(v)
        if j in gp.MID:
            edges.append(item)
        if item['both_allowed'] and min(gap) > 0:
            clear_j.append(j)
        if v == 169:
            anchor['first_confirmed_edge'] = item
        if first_beyond is None and sign*nxt['map_y'] > 5.76+EPS:
            first_beyond = item
        for s in item['fronts'][band]:
            key = str(s['local_j'])
            if key not in tracked:
                continue
            evidence = dict(authorized_v=v,observed_v=v+1,score=s['score'],history_min=s['history_min'],
                            direct=item['direct'],after_494=item['feedback_direct_494'],
                            travel_supported=item['travel_supported'],fresh=s['fresh'])
            entry = tracked[key]
            entry['all_uses'].append(evidence)
            if entry['first_use'] is None:
                entry['first_use'] = evidence
    check(area[0] == result['initial_measured_m2'] and area[-1] == result['final_measured_m2']
          and result['fixed_prior_cells'] == 17393 and nav[-1]['at_final_goal'] == result['arrived'],
          'terminal evidence')
    # Every fully verified actual edge also gives a single-frame observation witness.
    # If the execution misses an edge, retain the observation-only official count separately.
    check(set(e['j'] for e in edges if e['both_allowed']) <= set(lane['observed_segments']['four_allowed']),
          'actual edge absent from observations')
    gp.check_lane(edges,lane,lane['observed_segments']['four_allowed'])
    region, clear = gp.window(traj,nav,boundaries,middle,sign,direction['runs'][0],edges)
    return dict(name=root.name, frames=count, hashes=lane['hashes'], channel=band, arrived=result['arrived'],
                mission_passed=result['mission_passed'], native_sweep_ok=sweep['ok'], sample_beams_ok=beams['ok'],
                world_y_m=[traj[0]['y'],traj[-1]['y']], distance_3d_m=result['distance_3d_m'],
                first_beyond=first_beyond, edges=edges, middle=region, clear=clear,
                clear_verified_both_fronts=gp.edge_summary(clear_j),
                observed_middle=gp.edge_summary(lane['observed_segments']['four_allowed']),
                exact_forward=gp.edge_summary(all_moves), verified_forward=gp.edge_summary(supported),
                prior=dict(fixed_cells=17393, plan_with_prior_gates_v=gp.spans(prior_plan),
                           moving_feedback_with_prior_v=gp.spans(prior_after),
                           moving_feedback_494_measured_v=gp.spans(measured_after),
                           initial_pose_prior_cells=nav[0]['executed_prior_cells'],
                           whole_prism_first_outside_s=result['whole_prism_first_outside_ns']/1.e9),
                area=dict(first_m2=area[0],last_m2=area[-1],gain_m2=round(area[-1]-area[0],4),
                          at_v169_m2=area[168],measured_m2=area),
                tracked=dict(local_j=missing,all_scored_v=first_all,readers=tracked),
                v169=anchor, capture=raw, fork=compare(way,data,protocol))


def audit():
    preflight = read(P/'preflight.json')
    protocol = preflight['protocol']
    check(preflight['baseline_release_sha256'] == digest(ROOT/'probe_protocol_01/released.json'),
          'old probe closure')
    runs, pending, invalid = {}, {}, {}
    common = None
    for way in ('down','up'):
        root, folder, missing = inputs(way)
        if missing:
            pending[way] = missing
            continue
        try:
            runs[way] = examine(way,root,folder,protocol)
        except (ValueError, KeyError, TypeError, OSError, IndexError) as exc:
            invalid[way] = str(exc)
    if len(runs) == 2:
        if not (P/'released.json').is_file():
            pending['release'] = ['ingress_protocol_01/released.json']
        else:
            release = read(P/'released.json')
            check(release['GPU_use_released'] and release['preflight_sha256'] == digest(P/'preflight.json')
                  and release['runs'] == [read(ROOT/runs[k]['name']/'protocol_check.json') for k in ('down','up')],
                  'release receipt')
            common = gp.paired(runs['down'],runs['up'])
            for name in ('exact_forward','verified_forward'):
                common[name] = gp.edge_summary(set(runs['down'][name]['j']) & set(runs['up'][name]['j']))
            opposed = P/'ingress_opposed.json'
            if opposed.is_file():
                r = read(opposed)
                check(r['common_verified_edges'] == common['verified']['j']
                      and r['gate_minima'] == common['gate_minima']
                      and r['both_completed'] == all(x['mission_passed'] for x in runs.values())
                      and abs(r['common_length_xy_m']-common['verified']['length_xy_m']) < EPS,
                      'official opposed comparison')
                common['opposed_sha256'] = digest(opposed)
    return dict(complete=common is not None and not invalid, pending=pending, invalid=invalid,
                runs=runs, common=common, preflight_sha256=digest(P/'preflight.json'),
                scope=['两次独立原生坡面闭环。中央区为世界 x=40 m、y=42.72 至 45.28 m。j 从世界 y=39 m 起计，局部格号从各自起点沿 +y 递增。',
                       '每条直行边由前帧路径、同帧条带、此前否决史与下一帧实车模型位姿共同核对。实际方向下坡 s2、上坡 s6。另一方向仅为同期诊断。',
                       '中央净空为带余量的倾斜棱柱至两端 3 m 圆盘切线的连续下界。原生网格扫体和光束引用封存报告，未重算碰撞。',
                       '累计实测面积按逐帧 HT 实测并集计数与回执互证，数组下标 0 对应 v1。未从局部条带重建全图并集，未加入先验。',
                       '旧缺分七格只按历史记录定位。首次获分与首次获准实驶的前缘读取分别记录。历史低分和空值分开。',
                       '仅新组 v167–173 的完整 HT 来自独立归档。旧组同期 HT 使用原日志散列和条带，不由新组回填。',
                       '每组传感与控制按各自仿真时钟对齐。v 帧回执对应 v+1 帧控制反馈。未对未观测区域补分。'])


if __name__ == '__main__':
    result = audit()
    OUT.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(OUT,'complete',result['complete'],'pending',result['pending'],'invalid',result['invalid'])
    if result['invalid']:
        raise SystemExit(1)
