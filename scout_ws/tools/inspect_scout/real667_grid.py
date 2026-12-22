"""Decode only the four retained GridMaps of real_second_full.vX2DyW3E.

From scout_ws:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/real667_grid.py

audit() and load_grid(n) are read-only. Only the CLI writes JSON. No ROS,
planner, history reconstruction, inferred observations or score interpolation.
"""
from collections import Counter, defaultdict
from functools import lru_cache
import gzip
from hashlib import sha256
import json
from math import atan2, dist, isfinite
from pathlib import Path

import numpy as np

if __package__:
    from .garage_hits import CDR, check, digest
else:
    from garage_hits import CDR, check, digest

WS = Path(__file__).resolve().parents[2]
ROOT = WS/'evidence/perception/real_second_full.vX2DyW3E'
OUT = WS/'evidence/visual/real667_grid.json'
FRAMES = (1, 198, 199, 667)
FLAGS = ('ph', 'me', 'v', 'ob', 'hard', 'fresh')
SCORES = tuple('s'+str(i) for i in range(8))
SIZE, S = 241, .04


def read(name):
    return json.loads((ROOT/name).read_bytes())


def metres(cell):
    return [round(i*S, 2) for i in cell]


def bounds(origin, size=(SIZE, SIZE)):
    return [round((v+d)*S, 2) for v, n in zip(origin, size) for d in (-.5, n-.5)]


def number(v):
    return float(v) if isfinite(v) else None


@lru_cache(maxsize=1)
def ledger():
    """Group four snapshots by sensor timestamps, never by callback order."""
    complete = read('completed.json')
    check(complete['run'] == ROOT.name, 'wrong replay')
    for name, value in complete['raw_transcript_sha256'].items():
        check(digest(ROOT/name) == value, 'source mismatch '+name)
    head, *cap = map(json.loads, (ROOT/'capture.jsonl').read_bytes().splitlines())
    check(head['ready'] and len(cap) == head['count'] == 667 and
          [r['frame'] for r in cap if r['snapshot']] == list(FRAMES), 'snapshot list')
    check(sorted(f.name for f in ROOT.glob('grid_*.cdr.gz')) ==
          [f'grid_{n:04}.cdr.gz' for n in FRAMES], 'retained map list')
    by_t = {cap[n-1]['ns']: {'capture': cap[n-1]} for n in FRAMES}
    for line in (ROOT/'replay.jsonl').read_bytes().splitlines():
        event = json.loads(line)
        key = event['topic']
        if key not in ('ht', 'navigation_status', 'odom', 'path', 'global_path', 'elevation'):
            continue
        r = event.get('result', event)
        if r['stamp_ns'] in by_t:
            bundle = by_t[r['stamp_ns']]
            check(key not in bundle, 'duplicate '+key)
            bundle[key] = r
    for line in (ROOT/'replay.log').read_text().splitlines():
        if '[scout_perception]: {' not in line:
            continue
        r = json.loads(line.split('[scout_perception]: ', 1)[1])
        if r.get('frame') not in FRAMES:
            continue
        if 'process_publish_ms' in r or 'ack_ns' in r:
            key = 'ack' if 'ack_ns' in r else 'gpu'
            bundle = by_t[r['ack_ns' if key == 'ack' else 'ns']]
            check(key not in bundle, key)
            bundle[key] = r
    return {r['capture']['frame']: r for r in by_t.values()}


def load_grid(n):
    """Return (arrays, (x0, y0), meta). x0,y0 are signed *integer map cells*.

    arrays[key][iy,ix] is centred at ((x0+ix)*.04,(y0+iy)*.04) metres.
    For plotting use origin='lower', extent=meta['extent_m'], interpolation='nearest'.
    h and s0..s7 are float32 with original NaNs. ph,me,v,ob,hard,fresh and
    derived valid are boolean. v alone does not imply a finite score.
    """
    if n not in FRAMES:
        raise ValueError(f'No archived grid at v{n}. Available frames: {FRAMES}')
    r = ledger()[n]
    ht, cap, nav, od = (r[k] for k in ('ht', 'capture', 'navigation_status', 'odom'))
    t = cap['ns']
    payload = gzip.decompress((ROOT/f'grid_{n:04}.cdr.gz').read_bytes())
    check(sha256(payload).hexdigest() == cap['sha256'], f'CDR hash v{n}')
    c = CDR(payload, t)
    res, lx, ly, x, y, z, qx, qy, qz, qw = [c.number('d') for _ in range(10)]
    check((res, lx, ly, qx, qy, qz, qw) == (S, S*SIZE, S*SIZE, 0., 0., 0., 1.)
          and ht['resolution'] == S and [x, y, z] == ht['center'] and ht['frame'] == 'map',
          'map geometry')
    center_ij = [round(x/S), round(y/S)]
    check(dist(metres(center_ij), [x, y]) < 1.e-10, 'unsnapped map')
    origin = tuple(j-120 for j in center_ij)
    keys = [c.string() for _ in range(c.number('I'))]
    basic = [c.string() for _ in range(c.number('I'))]
    check(keys == ht['layers'] == ['h', *FLAGS, *SCORES] and basic == ['h']
          and c.number('I') == len(keys), 'layer names')
    arrays = {}
    for name in keys:
        dims = [(c.string(), c.number('I'), c.number('I')) for _ in range(c.number('I'))]
        check(dims == [('column_index', SIZE, SIZE**2), ('row_index', SIZE, SIZE)]
              and c.number('I') == 0 and c.number('I') == SIZE**2, 'GridMap layout')
        # CDR stores y-major rows at decreasing y, x decreasing within a row.
        a = np.frombuffer(c.take(SIZE**2*4), '<f4').reshape(SIZE, SIZE)[::-1, ::-1]
        if name in FLAGS:
            check(np.all((a == 0) | (a == 1)), 'nonbinary '+name)
            a = a.astype(bool)
        check(not np.isinf(a).any(), 'infinite '+name)
        arrays[name] = a
    check(c.number('H') == c.number('H') == 0 and c.at == len(c.data), 'circular layout or trailer')
    a = arrays
    good = a['me'] & a['ph'] & a['v'] & ~a['ob']
    check(np.array_equal(a['me'], a['ph']) and not (a['me'] & a['ob']).any()
          and not (a['hard'] & ~a['ob']).any() and not (a['fresh'] & ~a['me']).any()
          and np.array_equal(np.isfinite(a['h']), a['me'] | a['ob']), 'support masks')
    a['valid'] = good
    for k in SCORES:
        check(np.array_equal(np.isfinite(a[k]), good) and ((a[k][good] >= 0) & (a[k][good] <= 1)).all(),
              'score mask or range '+k)
    counts = {k: int(a[k].sum()) for k in FLAGS}
    scores = np.stack([a[k][good] for k in SCORES])
    counts.update(all_eight_valid=int(good.sum()), direction_varies=int((np.ptp(scores, axis=0) > 1.e-5).sum()))
    check(all(ht[k] == v for k, v in counts.items()), 'primary HT counts')
    check(all(counts[k] == r['gpu'][g] for k, g in [('me','measured'), ('all_eight_valid','scored'),
              ('ob','obstacles'), ('hard','hard'), ('fresh','fresh'), ('direction_varies','varying')])
          and cap['measured'] == counts['me'] and cap['scored'] == counts['all_eight_valid'],
          'GPU/capture counts')
    counts.update(height_finite=int(np.isfinite(a['h']).sum()), measured_unscored=int((a['me'] & ~good).sum()),
                  unknown=int((~a['me'] & ~a['ob']).sum()), quality_only=int((a['ob'] & ~a['hard']).sum()))
    check(counts['height_finite'] == r['elevation']['points'] and
          counts['unknown']+counts['me']+counts['ob'] == SIZE**2, 'height or class counts')
    check(t == nav['map_ns'] == nav['plan_ns'] == nav['stamp_ns'] == r['ack']['ack_ns']
          and n == nav['version'] == r['gpu']['frame'] == r['ack']['frame']
          and r['gpu']['source'] == 'bag' and not nav['prior_cells']
          and nav['status'] == cap['state'] and nav['why'] == cap['why']
          and nav['path_poses'] == cap['poses'] == r['path']['poses'] and nav['ok'] == cap['ok']
          and nav['auto_locked'] == cap['locked'] and nav.get('requested_goal') == cap['target'],
          'receipt/independent listener')
    base = np.asarray(cap['base'])
    check(dist(od['xyz'], base[:3, 3]) < 1.e-9 and abs(atan2(base[1, 0], base[0, 0])-od['yaw']) < 1.e-9
          and dist([*od['xyz'][:2], od['yaw']], nav['measured_pose'][:3]) < 1.e-9, 'odometry')
    meta = dict(frame=n, stamp_ns=t, sha256=cap['sha256'], center=ht['center'], center_ij=center_ij,
                origin_ij=list(origin), extent_m=bounds(origin), resolution_m=S, counts=counts, layers=keys,
                odom=od, nav=nav, path=r['path'], global_path=r['global_path'], snapshot=cap['snapshot'],
                capture_body=cap['body'], capture_missing=cap['missing'])
    return a, origin, meta


def cell(grid, xy):
    a, (x0, y0), _ = grid
    ix, iy = xy[0]-x0, xy[1]-y0
    check(0 <= ix < SIZE and 0 <= iy < SIZE, 'cell outside retained grid')
    return dict(cell=list(xy), xy_m=metres(xy), ij_xy=[ix, iy], height=number(a['h'][iy, ix]),
                **{k: bool(a[k][iy, ix]) for k in (*FLAGS, 'valid')},
                s0_s7=[number(a[k][iy, ix]) for k in SCORES])


def aligned(before, after):
    """Compare the intersection only. Every difference uses matching map cells."""
    origins = np.array([g[1] for g in (before, after)])
    lo = origins.max(axis=0)
    hi = origins.min(axis=0)+SIZE
    dims = hi-lo
    check(np.all(dims > 0), 'no common window')
    cropped = []
    for a, start, _ in (before, after):
        x, y = lo-start
        cropped.append({k: v[y:y+dims[1], x:x+dims[0]] for k, v in a.items()})
    a, b = cropped
    flags = {}
    for k in (*FLAGS, 'valid'):
        u, v = a[k], b[k]
        flags[k] = dict(both=int((u & v).sum()), lost=int((u & ~v).sum()),
                        gained=int((~u & v).sum()), neither=int((~u & ~v).sum()))
    both = a['valid'] & b['valid']
    direction = {}
    for k in SCORES:
        x, y = a[k][both].astype(float), b[k][both].astype(float)
        delta = y-x
        direction[k] = dict(min_delta=float(delta.min()), median_delta=float(np.median(delta)),
                            max_delta=float(delta.max()), abs_delta_over_010=int((np.abs(delta) > .10).sum()),
                            crossings={str(z): dict(fell_below=int(((x >= z) & (y < z)).sum()),
                                                    rose_to_or_above=int(((x < z) & (y >= z)).sum()))
                                       for z in (.50, .65)})
    return dict(origin_ij=lo.tolist(), size_xy=dims.tolist(), cells=int(dims.prod()),
                extent_m=bounds(lo.tolist(), dims.tolist()), shift_ij=(origins[1]-origins[0]).tolist(),
                excluded_each=SIZE**2-int(dims.prod()), flags=flags, direction=direction)


def withdrawal(before, after):
    """Verify the archived diagnostic's explicit failed reads. No missing gate is invented."""
    source = read('withdrawal.json')
    old, new = (g[2]['nav'] for g in (before, after))
    check(source['frames'] == [198, 199] and old['word'] == source['old_word'] and
          old['target'] == new['target'] == source['goal'] and old['status'] == 'verified'
          and new['status'] == source['after_state'] == 'hybrid_budget' and new['why'] is None
          and new['changes'] == source['changes'] == {'rechecked': 1, 'withdrawn': 1}
          and old['directional_gates'] == source['gate_count'] and old['gate_margin'] == source['min_old_margin']
          and old['swept_measured_cells'] == source['old_swept'] and new['stats'] == source['search'],
          'archive mismatch')
    for k in ('path', 'global_path'):
        check(source['wire'][k] == [g[2][k] for g in (before, after)]
              and before[2][k]['poses'] > 0 and not after[2][k]['poses'], 'path withdrawal')
    actions = defaultdict(list)
    for r in source['failed_old_actions']:
        idx = r['index_1based']
        check(old['word'][idx-1] == r['command'], 'archived action')
        for q in r['failed_gates']:
            check(q[3] == (65 if r['command'] in '+-' else 50), 'action threshold')
            actions[tuple(q)].append(idx)
    gates, unique = [], set()
    for loss in source['gate_losses']:
        q = loss['before']
        x, y = q['cell']
        k, z = q['k'], q['threshold']
        key = (x, y, k, round(100*z))
        check(key in actions and key not in unique and 0 <= k < 8, 'nonunique or unbound read')
        unique.add(key)
        record = dict(cell=[x, y], xy_m=metres([x, y]), k=k, threshold=z, actions=actions[key])
        for when, grid in [('before', before), ('after', after)]:
            p = cell(grid, [x, y])
            v = p['s0_s7'][k]
            check(p['valid'] and v is not None and p['me'] and not p['hard'] and not p['ob'],
                  'missing score or support at listed gate')
            sample = dict(cell=p['cell'], height=p['height'], **{f: p[f] for f in ('me','v','hard','ob','fresh')},
                          k=k, threshold=z, score=v, margin=v-z)
            check(sample == loss[when], 'raw CDR and archived read differ')
            record[when] = v
            record[when+'_height_m'] = p['height']
            record[when+'_fresh'] = p['fresh']
        check(record['before'] >= z > record['after'], 'not a downward crossing')
        gates.append(record)
    check(unique == set(actions) and len(gates) == source['failing_gate_count'], 'listed gates')
    later = source['unsupported_goal']
    later_cells = [p['cell'] for p in later['support_at_lock']]
    check(all(cell(grid, xy)['me'] and not cell(grid, xy)['ob'] for xy in later_cells
              for grid in (before, after)), 'later denial cell already blocked')
    return dict(elapsed_ms=(new['stamp_ns']-old['stamp_ns'])/1.e6,
                measured_motion_xy_m=dist(old['measured_pose'][:2], new['measured_pose'][:2]),
                status=new['status'], why=new['why'], explicit_receipt_cell=None,
                changes=new['changes'], goal=new['target'], search=new['stats'],
                reported_old_gates=old['directional_gates'], reported_old_sweep=old['swept_measured_cells'],
                checked_gates=len(gates), unique_xy=len({q[:2] for q in unique}),
                action_indices=sorted(set(i for v in actions.values() for i in v)),
                channels=dict(Counter('s'+str(g['k']) for g in gates)),
                threshold_counts=dict(Counter(str(g['threshold']) for g in gates)),
                after_fresh_count=sum(g['after_fresh'] for g in gates), gates=gates,
                later_denial_cells_not_blocked_in_these_two_maps=later_cells)


def audit():
    ledger.cache_clear()
    grids = {n: load_grid(n) for n in FRAMES}
    frames = {}
    for n, g in grids.items():
        a, _, meta = g
        why = meta['nav']['why']
        detail = cell(g, why[1]) if why else None
        frames[str(n)] = dict(**meta, receipt_cell=detail,
            score_range={k: [float(a[k][a['valid']].min()), float(a[k][a['valid']].max())] for k in SCORES})
    return dict(source=ROOT.name, snapshots=list(FRAMES), resolution_m=S,
                input_sha256={k: digest(ROOT/k) for k in ('completed.json', 'capture.jsonl', 'replay.jsonl',
                                                           'replay.log', 'withdrawal.json')},
                frames=frames, common=aligned(grids[198], grids[199]),
                withdrawal=withdrawal(grids[198], grids[199]),
                scope=['真实固定轨迹回放，仅解码实际封存的四张地图。未新增规划、执行或历史地图。',
                       '地图以整数格对齐。原点是左下格中心的格号，列向右为 +x，行向上为 +y。s0 为 +x，按逆时针每 45° 递增。',
                       '有限高度包括 ob 格。方向分仅在 me、ph、v 有效且无 ob、八向均有限时统计。空值不作低分。',
                       '共同窗口仅比较两帧交集。全窗跨阈统计与路径读点分开，地图计数不等于任务累计量。',
                       'v199 回执 why 为空，未提供具体拒绝格。逐项复核撤回报告列出的旧路径失效读点，未推断撤回边端点或唯一原因。',
                       '旧路径总读点及扫体总数来自 v198 回执。只复核报告列出的失败集合，未重建其余读点或历史支撑。'])


if __name__ == '__main__':
    OUT.write_text(json.dumps(audit(), ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(OUT)
