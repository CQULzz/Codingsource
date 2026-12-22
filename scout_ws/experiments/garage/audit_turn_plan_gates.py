#!/usr/bin/env python3
"""Offline replay of all authorized turn32x24_01 plans. Print JSON. No ROS init or publishers.

From the workspace parent source /opt/ros/humble/setup.bash then scout_ws/install/setup.bash.
PYTHONPATH="$PWD/scout_ws/evidence/garage/ingress_protocol_01/pinned:$PYTHONPATH" \
  OPENBLAS_NUM_THREADS=1 nice -n 15 python3 -B scout_ws/experiments/garage/audit_turn_plan_gates.py
"""
from collections import Counter
from pathlib import Path
import gzip
import json
import math

from rclpy.serialization import deserialize_message, serialize_message
from scout_navigation import engine, lattice, messages, motion, prior, storage, terrain
from capture_ingress import (NAV, STEP, check_path, digest, filename, interfaces, pose_values,
                             require, stamp_of)

WS = Path(__file__).resolve().parents[2]
E = WS / 'evidence/garage'
RUN = E / 'turn32x24_01'
CAP = Path('/mnt/data/scout_research_20261219/garage') / RUN.name
IND = E / 'turn_protocol_01/independent'


def sha(path):
    return digest(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines()]


def sensed_gear(odom, p, previous):
    v = odom.twist.twist.linear.x
    if math.isfinite(v) and abs(v) > .025:
        return (1 if v > 0 else -1), 'odometry_twist'
    if previous is not None:
        d = (p[0]-previous[0])*math.cos(p[2]) + (p[1]-previous[1])*math.sin(p[2])
        if abs(d) > max(.003, .025*STEP*1e-9):
            return (1 if d > 0 else -1), 'measured_displacement'
    return 0, 'unknown'


def packets():
    ledger = CAP/'records.jsonl'
    closure = json.loads((CAP/'summary.json').read_bytes())
    require(closure['ok'] and closure['frames'] == 95 and closure['records_sha256'] == sha(ledger),
            'ledger changed')
    kinds = interfaces()
    wanted = ('ht', 'odom', 'path', NAV)
    by_key = {}
    for item in rows(ledger):
        v, topic = item['version'], item['topic']
        if topic not in wanted:
            continue
        require((v, topic) not in by_key and item['index'] == 1 and item['file'] == filename(v, topic, 1)
                and item['stamp_ns'] == v*STEP, 'unexpected independent CDR index')
        by_key[v, topic] = item
    require(set(by_key) == {(v,t) for v in range(1,96) for t in wanted}, 'incomplete CDR coverage')
    for v in range(1,96):
        records, data = {}, {}
        for t in wanted:
            r = by_key[v,t]
            packed = (CAP/r['file']).read_bytes()
            raw = gzip.decompress(packed)
            require(digest(packed) == r['gzip_sha256'] and digest(raw) == r['cdr_sha256']
                    and len(raw) == r['cdr_bytes'], 'CDR integrity '+r['file'])
            data[t] = deserialize_message(raw, kinds[t])
            require(stamp_of(t,data[t]) == v*STEP, 'CDR stamp '+r['file'])
            records[t] = r['cdr_sha256']
        yield v, data, records


def plan(m, points, word):
    readers = set()
    cells = engine.swept_cells(points, word, readers)
    gates = sorted(readers)
    reason, detail, margin = m.layer.gates(gates)
    counts, scored, unsupported, errors, raw = Counter(), [], [], [], []
    for key in gates:
        i, j, k, z = key
        q = (i,j)
        origin = motion.centre(key)
        if q not in m.layer.support or origin not in m.layer.support:
            unsupported.append(key)
        kind, why, gap = m.layer.gates([key])
        if kind != 'ok':
            errors.append([key, kind, why])
        value = m.scores.get(q)
        score = None if value is None else float(value[k])
        if score is not None:
            scored.append((score-z/100, key, score))
        source = 'prior' if value is None else 'scored'
        counts[f'{z}_s{k}_{source}'] += 1
        raw.append([*key,score,kind,gap])
    stats = dict(directional_gates=len(gates), prior_gates=len(gates)-len(scored),
                 scored_gates=len(scored), gate_margin=margin if gates else None,
                 **engine.support_counts(m,cells,'swept_'))
    mins = {str(z):min((a for a in scored if a[1][3]==z),default=None) for z in (50,65)}
    return stats, dict(gate_result=reason, detail=detail, gate_errors=errors, unsupported_readers=unsupported,
                       unsupported_body=len(cells-m.layer.support), by_threshold_bin_source=dict(counts),
                       min_scored_by_threshold=mins, min_scored=min(scored,default=None),
                       ordered_readers_sha256=digest(json.dumps(raw,separators=(',',':')).encode()),
                       sorted_body_sha256=digest(json.dumps(sorted(cells),separators=(',',':')).encode()))


def audit():
    meta = json.loads((RUN/'run.json').read_bytes())
    modules = {}
    for module in (engine,lattice,messages,motion,prior,storage,terrain):
        f = Path(module.__file__).resolve()
        key = str(f.relative_to(WS))
        modules[key] = sha(f)
        require(modules[key] == meta['code_sha256'][key], 'wrong pinned code '+key)
    receipts = {}
    for row in rows(RUN/'navigation.jsonl'):
        t = row['topic']
        if t in (NAV,'path','ht'):
            r = row.get('result',row)
            key = (r['stamp_ns'],t)
            require(key not in receipts,'duplicate monitor record')
            receipts[key] = r
    trace = rows(RUN/'trajectory.jsonl')
    require(len(trace) == 95, 'trajectory length changed')
    m = previous = None
    frames, missing, bad = [], [], []
    for v, data, ids in packets():
        ns = v*STEP
        nav = json.loads(data[NAV].data)
        path, od, grid = data['path'], data['odom'], data['ht']
        p = messages.xytheta(od.pose.pose)
        xyz, quat, _ = pose_values(od.pose.pose)
        source = trace[v-1]
        require(nav == receipts[ns,NAV] and nav['map_ns'] == ns == source['stamp_ns']
                and od.child_frame_id == 'base_footprint' and xyz == source['odom_xyz']
                and quat == source['odom_xyzw'] and nav['ok'], f'v{v} pose/status mismatch')
        canonical = digest(serialize_message(grid))
        if (ns,'ht') in receipts:
            require(receipts[ns,'ht']['ht_sha256'] == canonical, f'v{v} HT mismatch')
            monitor = canonical
        else:
            monitor = None
            missing.append(v)
        check_path(path,receipts[ns,'path'],nav,xyz)
        points = [messages.xytheta(q.pose) for q in path.poses]
        word = nav['word']
        gear, gear_source = sensed_gear(od,p,previous)
        previous = p
        root = (*engine.quantize(p),gear)
        if m is None:
            m = terrain.Mission('scout',root,sim_prior=True,start_xy=(0.,0.))
            require(len(m.prior)==17393, 'prior changed')
        packet = messages.decode_grid(grid)
        require(len(grid.layers)==20 and all(abs(a-b)<=lattice.S/2 + 1.e-5 for a,b in zip(p[:2],packet['xy'])),
                'misaligned grid')
        m.ingest_ht(packet,task=m.task,parent=v-1,root=root)
        plan_stats, checks = plan(m,points,word)
        replay = dict(version=m.version,stamp_ns=m.ns,measured_pose=[*p,gear],gear_source=gear_source,
                      measured_cells=len(m.measured_seen),direct=len(m.direct),observed_cells=len(m.seen),
                      prior_cells=len(m.prior),scored=len(m.scores),veto=len(m.veto),**plan_stats)
        mismatches = {k:dict(replayed=value,reported=nav.get(k)) for k,value in replay.items()
                      if k not in nav or nav[k]!=value}
        xy_err = math.dist(p[:2],points[0][:2])
        yaw_err = abs(motion.angle(p[2]-points[0][2]))
        if xy_err >= 1.e-10 or yaw_err >= 1.e-10:
            mismatches['plan_start'] = dict(measured=p,decoded=points[0])
        if (mismatches or checks['gate_result']!='ok' or checks['unsupported_body']
                or checks['unsupported_readers'] or checks['gate_errors']):
            bad.append(v)
        frames.append(dict(v=v,cdr_sha256=ids,monitor_ht_sha256=monitor,word=word,poses=len(points),
                    revalidated=nav['revalidated'],status=nav['status'],start_xy_error_m=xy_err,
                    start_yaw_error_rad=yaw_err,replayed=replay,mismatches=mismatches,**checks))
    require(missing==[37], 'missing HT evidence changed')
    all_counts = Counter()
    for f in frames:
        all_counts.update(f['by_threshold_bin_source'])
    totals = {k:sum(row['replayed'][k] for row in frames) for k in
              ('directional_gates','scored_gates','prior_gates','swept_unsupported_cells','swept_hard_cells')}
    return dict(ok=not bad, mismatch_versions=bad, missing_monitor_ht=missing, versions=[1,95],
        totals=totals, bins=dict(all_counts), plans_using_prior_gates=[r['v'] for r in frames if r['replayed']['prior_gates']],
        plans_using_prior_body=[r['v'] for r in frames if r['replayed']['swept_prior_cells']],
        plans_without_gates=[r['v'] for r in frames if not r['replayed']['directional_gates']],
        minimum_scored_by_threshold={str(z):min(((*f['min_scored_by_threshold'][str(z)],f['v']) for f in frames
                     if f['min_scored_by_threshold'][str(z)] is not None),default=None) for z in (50,65)},
        max_start_yaw_error_rad=max(r['start_yaw_error_rad'] for r in frames),
        sources={str(f):sha(f) for f in (RUN/'run.json',RUN/'navigation.jsonl',RUN/'trajectory.jsonl',
                 CAP/'records.jsonl',CAP/'summary.json',Path(__file__),Path(__file__).with_name('capture_ingress.py'))},
        pinned_sha256=modules,heading_rad=lattice.TH,front_offsets_cells=lattice.OFF,
        scope='Offline same-code check of each nominal authorized plan, not executed motion, search, or timing. '
        'All 95 HT inputs come from independent CDR. No v37 monitor digest or receipt inferred. '
        'No proof of bytes internal to planner. Counts are unique (front x,y,heading,threshold) within each plan '
        'then summed across versions, not unique locations. The prior is never treated as a score. '
        'Scored minima are [margin, key, score, version] with the last element only in aggregate. '
        'XY is transmitted as double, yaw is decoded from the transmitted quaternion. Nearest 16 lattice angles '
        'are used for root addressing and exact lattice segments only (1e-10 geometry tolerance). '
        'HT uses floor(wrapped_yaw*4/pi+0.5) mod 8; pivots include intermediate bins. '
        'Translation threshold 0.50, pivot 0.65. The stop pose has body support but no gate. '
        'No snapped path or synthetic angle correction. All status field comparisons use exact equality.',
        frames=frames)


if __name__=='__main__':
    result=audit()
    print(json.dumps(result,indent=2,allow_nan=False))
    raise SystemExit(0 if result['ok'] else 2)
