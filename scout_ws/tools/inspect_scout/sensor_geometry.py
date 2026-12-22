"""Finite Indoor constriction, offline readback and HT coverage audit.

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/sensor_geometry.py
No ROS, control, planner or simulation. audit() only reads. The CLI writes the JSON.
"""
from hashlib import sha256
import json
from math import ceil, cos, dist, hypot, isclose, pi, remainder, sin, tau
from pathlib import Path
from zipfile import ZipFile

import numpy as np

if __package__:
    from .garage_hits import CDR, check, digest
else:
    from garage_hits import CDR, check, digest

WS = Path(__file__).resolve().parents[2]
ROOT = Path('/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01')
FIXTURE = WS/'evidence/sim/door_preflight/geometry.json'
OUT = WS/'evidence/visual/sensor_geometry.json'
DT, S = 100_000_000, .04
BODY, PLAN = (.465,.35), (.485,.37)


def read(name):
    return json.loads((ROOT/name).read_bytes())


def close(x, y):
    return isclose(x, y, abs_tol=1.e-9, rel_tol=0.)


def segments(indices):
    seq = []
    for v in indices:
        if not seq or seq[-1][1]+1 != v:
            seq.append([v,v])
        else:
            seq[-1][1] = v
    return seq


def fixture(scene, sweep, location):
    """Check the actual Indoor triangle snapshot, using registered face IDs."""
    mesh = Path(location['mesh'])
    check(digest(mesh) == scene['mesh_sha256'] == sweep['mesh_sha256'] and
          digest(mesh.parent/'trajectory.jsonl') == sweep['trajectory_sha256'], 'runner snapshot mismatch')
    tri = np.fromfile(mesh, '<f8').reshape(-1,3,3)
    check(len(tri) == scene['triangle_count'] == sweep['triangles'] and np.isfinite(tri).all(), 'mesh size')
    opening = scene['opening']
    lo, hi = opening['checked_z_m']
    def face(label, axis):
        pts = tri[opening[label+'_triangles']].reshape(-1,3)
        check(np.ptp(pts[:,axis]) < 1.e-10 and min(pts[:,2]) < lo < hi <= max(pts[:,2]), 'face '+label)
        return float(pts[0,axis]), float(min(pts[:,1-axis])), float(max(pts[:,1-axis]))
    left, south, north = face('wall',0)
    right, begin, end = face('block',0)
    back, x0, x1 = face('back_wall',1)
    check(south < begin < end < north and x0 <= left < right <= x1 and [left,right] == opening['x_m']
          and [begin,end] == opening['y_m'] and back == opening['back_wall_y_m'], 'opening bounds')
    # Even the triangle AABBs miss the open volume after the registered 1 micrometre inset.
    low, high = [left+1.e-6,begin,lo], [right-1.e-6,end,hi]
    candidates = np.flatnonzero((tri.max(1) >= low).all(1) & (tri.min(1) <= high).all(1))
    check(not len(candidates) and not opening['interior_blockers'], 'unexpected aperture blocker')
    return opening


def clip(poly, axis, level, direction):
    points = []
    for p, q in zip(poly[-1:]+poly[:-1], poly):
        a, b = direction*(p[axis]-level), direction*(q[axis]-level)
        if (a >= 0) != (b >= 0):
            points.append(tuple(x+(y-x)*a/(a-b) for x,y in zip(p,q)))
        if b >= 0:
            points.append(q)
    return points


def hull(points):
    def chain(seq):
        out = []
        for q in seq:
            while len(out) >= 2:
                a,b = out[-2:]
                if (b[0]-a[0])*(q[1]-a[1]) > (b[1]-a[1])*(q[0]-a[0]):
                    break
                out.pop()
            out.append(q)
        return out[:-1]
    p = sorted(set(points))
    return chain(p)+chain(p[::-1])


def corners(pose, half):
    x,y,t = pose
    a,b = half
    return [(x+u*cos(t)-v*sin(t),y+u*sin(t)+v*cos(t)) for u,v in ((a,b),(-a,b),(-a,-b),(a,-b))]


def section(poly, opening):
    (left,right),(enter,exit_) = opening['x_m'],opening['y_m']
    band = clip(clip(poly,1,enter,1),1,exit_,-1)
    inside = clip(clip(band,0,left,1),0,right,-1)
    # Translate before shoelace to avoid cancellation near a tangency.
    area = abs(sum((u-left)*(y-enter)-(v-enter)*(x-left)
                   for (u,v),(x,y) in zip(inside,inside[1:]+inside[:1])))/2
    clearance = [min(x for x,y in band)-left, right-max(x for x,y in band)] if inside else None
    return inside, area, clearance, max((y-enter for x,y in inside),default=0.)


def geometry(pose, half, opening):
    """Clip one (x,y,yaw) using half=(half_length,half_width). Positive travel axis is +y."""
    if isinstance(pose,dict):
        pose = [pose[k] for k in ('x','y','yaw')]
    p = corners(pose,half)
    poly, area, clearance, depth = section(p,opening)
    y_min, y_max = min(y for x,y in p), max(y for x,y in p)
    entry, end = opening['y_m']
    left, right = opening['x_m']
    front, rear = [pose[1]+z*half[0]*sin(pose[2]) for z in (1.,-1.)]
    return dict(pose=list(pose), corners=[list(q) for q in p], inside_polygon=[list(q) for q in poly], overlap_m2=area,
                section_clearance_m=min(clearance) if clearance else None, left_right_m=clearance,
                full_projection_margin_m=min(min(x-left,right-x) for x,y in p),
                front_mid_y_m=front, rear_mid_y_m=rear, y_min_m=y_min, y_max_m=y_max,
                penetration_m=depth, leading_to_exit_m=end-y_max, full_clearance_shortfall_m=end-y_min,
                centre_inside=left < pose[0] < right and entry < pose[1] < end)


def continuous(poses, half, opening):
    """Translation is an exact convex sweep. Rotation uses a corner chord bound.

    For a pivot lasting one subinterval the maximum distance from a rotating
    corner to its linearly interpolated chord is at most radius * dtheta² / 8.
    A Minkowski sum with a square of that radius encloses the entire sweep.
    """
    radius = hypot(*half)
    (l,r),(low,high) = opening['x_m'],opening['y_m']
    bounds = {}
    for v,(p,q) in enumerate(zip(poses,poses[1:]),1):
        if (max(p[1],q[1])+radius < low or min(p[1],q[1])-radius > high or
                max(p[0],q[0])+radius < l or min(p[0],q[0])-radius > r):
            continue
        delta = remainder(q[2]-p[2],tau)
        steps = max(1,ceil(abs(delta)/.0002))
        pad = radius*(delta/steps)**2/8+1.e-12
        prev = corners(p,half)
        found = []
        for k in range(1,steps+1):
            u = k/steps
            this = corners((p[0]+(q[0]-p[0])*u,p[1]+(q[1]-p[1])*u,p[2]+delta*u),half)
            outer = hull([(x+dx,y+dy) for x,y in prev+this for dx in (-pad,pad) for dy in (-pad,pad)])
            _,_,c,depth = section(outer,opening)
            if c is not None:
                _,_,before,z0 = section(prev,opening)
                _,_,after,z1 = section(this,opening)
                witnesses = [min(t) for t in (before,after) if t is not None]
                found.append((min(c),min(witnesses,default=float('inf')),max(z0,z1),depth))
            prev = this
        if found:
            bounds[v] = [min(u[0] for u in found), min(u[1] for u in found),
                         max(u[2] for u in found),max(u[3] for u in found)]
    def extrema(indices):
        a = [bounds[k] for k in indices]
        return dict(minimum_lateral_clearance_interval_m=[min(t[0] for t in a),min(t[1] for t in a)],
                    greatest_depth_interval_m=[max(t[2] for t in a),max(t[3] for t in a)])
    groups = segments(bounds)
    return dict(segment_starts=list(bounds), ranges=groups, **extrema(bounds),
                events=[dict(first_segment=i,last_segment=j,**extrema(range(i,j+1))) for i,j in groups])


def overlap(a,b):
    return max(a[0],b[0]) <= min(a[1],b[1])+1.e-9


def linear_contact(rows, i, j, opening):
    """The observed event boundary is crossed in a straight segment with x inside the aperture."""
    a,b = rows[i-1],rows[j-1]
    entry = opening['y_m'][0]
    check(abs(remainder(a['pose'][2]-b['pose'][2],tau)) < 1.e-9, 'contact during a pivot')
    u = (entry-a['y_max_m'])/(b['y_max_m']-a['y_max_m'])
    check(0 <= u <= 1, 'contact bracket')
    contact = [(x+u*(xx-x),y+u*(yy-y)) for (x,y),(xx,yy) in zip(a['corners'],b['corners'])]
    left,right = opening['x_m']
    check(any(left < x < right and close(y,entry) for x,y in contact), 'outside finite entrance')
    return dict(from_frame=i,to_frame=j,fraction=u,sim_s=(i+u)/10)


def footprint(name, half, poses, opening, finite, interval, review, passage, nav):
    rows = [dict(frame=v,**geometry(p,half,opening)) for v,p in enumerate(poses,1)]
    indices = [q['frame'] for q in rows if q['overlap_m2'] > 1.e-10]
    groups = segments(indices)
    continuous_data = continuous(poses,half,opening)
    check(continuous_data['segment_starts'] == interval['tick_intervals'] and
          overlap(continuous_data['minimum_lateral_clearance_interval_m'],interval['minimum_lateral_clearance_interval_m'])
          and overlap(continuous_data['greatest_depth_interval_m'],interval['greatest_depth_interval_m']),
          'continuous finite clipping '+name)
    events = []
    for (i,j), ref, gt, cont in zip(groups, finite, review['positive_area_events'], continuous_data['events'], strict=True):
        part = rows[i-1:j]
        deepest = max(part,key=lambda r:r['penetration_m'])
        narrowest = min(part,key=lambda r:r['section_clearance_m'])
        before = linear_contact(rows,i-1,i,opening)
        after = linear_contact(rows,j,j+1,opening) if j < len(rows) else None
        for label, row in [('first',part[0]),('last',part[-1]),('max_depth',deepest)]:
            q = ref[label]
            check(row['frame'] == q['frame'] and close(row['overlap_m2'],q['intersection_m2'])
                  and close(row['penetration_m'],q['depth_m'])
                  and close(row['section_clearance_m'],q['min_section_side_clearance_m']), 'finite '+label)
        check(gt['first'] == i and gt['last'] == j and close(gt['max_sampled_depth_m'],deepest['penetration_m'])
              and close(narrowest['section_clearance_m'],ref['minimum_sampled_side_clearance_m'])
              and sum(t['centre_inside'] for t in part) == ref['centre_inside_frames'], 'event summary')
        support = gt['support_including_bracketing_readbacks']
        bracket = list(range(i-1,min(len(rows),j+1)+1))
        missing = [v for v in bracket if v > len(nav)]
        measured = [v for v in bracket if v <= len(nav) and nav[v-1]['executed_support_cells'] ==
                    nav[v-1]['executed_measured_cells'] > 0 and not any(nav[v-1][f'executed_{k}_cells']
                    for k in ('hard','unsupported','prior'))]
        check(missing == support['missing'] and len(measured)+len(missing) == len(bracket)
              and not support['not_entirely_measured'] and support['first'] == i-1 and support['last'] == bracket[-1],
              'executed support')
        events.append(dict(first=i,last=j,entry_contact=before,withdrawal_contact=after,
                           end=ref['end'],peak_frame=deepest['frame'],depth_m=deepest['penetration_m'],
                           min_side_m=narrowest['section_clearance_m'],min_side_frame=narrowest['frame'],
                           center_frames=ref['centre_inside_frames'],continuous=cont,
                           support_bracket=[bracket[0],bracket[-1]],fully_measured_frames=len(measured),
                           missing_support_frames=missing))
    last = rows[-1]
    check(close(last['full_clearance_shortfall_m'],-passage['final_rear_beyond_exit_m'])
          and dist(last['left_right_m'],passage['final_side_clearance_m']) < 1.e-9
          and not passage['passed'] and not review['registered_passage'] and not review['finite_section_passage']
          and not review['independently_verified_finite_passage'] and
          continuous_data['greatest_depth_interval_m'][1] < opening['length_m'], 'passage verdict')
    selected = sorted(set(indices) | {v for i,j in groups for v in (i-1,j+1) if v <= len(rows)})
    return dict(half_m=list(half), first_overlap=indices[0], events=events, final=last,
                sampled=dict(ranges=groups,maximum_depth_m=max(e['depth_m'] for e in events),
                             minimum_side_m=min(e['min_side_m'] for e in events)),
                continuous=continuous_data, registered_entry_v=passage['first_entry_ns']//DT,
                passed=False, keyframes={str(k):rows[k-1] for k in selected})


def coverage(records, nav, ht, traj, opening):
    """Decode the direct layer of each archived HT and union by integer map cell."""
    check(records['count'] == len(nav) == len(ht) and records['tick_ns'] == DT, 'map extent')
    centers = np.rint(np.array([h['center'][:2] for h in ht])/S).astype(int)
    lo, hi = centers.min(0)-120, centers.max(0)+120
    seen = np.zeros(tuple(hi-lo+1),bool)
    (left,right),(south,north) = opening['x_m'],opening['y_m']
    xs, ys = [np.arange(i,j+1)*S for i,j in zip(lo,hi)]
    inside = ((xs > left) & (xs < right))[:,None] & ((ys > south) & (ys < north))[None,:]
    values, gate, gain, measured = [], [], [], 0
    with ZipFile(ROOT/'rejection_cdr.zip') as archive:
        for v,(h,n,xy,p) in enumerate(zip(ht,nav,centers,traj),1):
            t = DT*v
            info = records['frames'][str(t)]['/scout/ht']
            blob = archive.read(info['name'])
            check(len(blob) == info['bytes'] and sha256(blob).hexdigest() == info['sha256'], 'HT hash')
            c = CDR(blob,t)
            check([c.number('d') for _ in range(10)] == [S,9.64,9.64,*h['center'],0.,0.,0.,1.]
                  and np.allclose(xy*S,h['center'][:2],atol=1.e-9,rtol=0)
                  and np.max(abs(xy*S-p[:2])) <= S/2+1.e-7, 'map registration')
            keys = [c.string() for _ in range(c.number('I'))]
            basic = [c.string() for _ in range(c.number('I'))]
            check(keys == h['layers'] and basic == ['h'] and c.number('I') == len(keys) and 'me' in keys,
                  'HT layers')
            for k in keys:
                dims = [(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
                check(dims == [('column_index',241,58081),('row_index',241,241)] and
                      c.number('I') == 0 and c.number('I') == 58081, 'layer stride')
                payload = c.take(58081*4)
                if k == 'me':
                    a = np.frombuffer(payload,'<f4').reshape(241,241).T[::-1,::-1]
                    check(np.all((a == 0)|(a == 1)) and int(a.sum()) == h['me'], 'nonbinary measured layer')
                    break
            x,y = xy-lo-120
            crop = seen[x:x+241,y:y+241]
            new = int(np.count_nonzero((a == 1) & ~crop))
            crop |= a == 1
            measured += new
            check(measured == n['measured_cells'] and close(measured*S*S,n['measured_m2'])
                  and n['prior_cells'] == 17393, f'union v{v}')
            values.append(n['measured_m2'])
            gain.append(new)
            gate.append(int(np.count_nonzero(seen & inside)))
    check(int(seen.sum()) == measured, 'union accounting')
    return dict(frames=len(values),last_measured_frame=len(values),last_measured_m2=values[-1],
                union_cells=measured, measured_m2=values, new_cells=gain, missing_frames=list(range(len(values)+1,len(traj)+1)),
                aperture_cell_center_union=gate, aperture_final_measured_cell_centers=gate[-1],
                fixed_prior_cells=nav[0]['prior_cells'])


def audit():
    history, sweep, finite, cont, passage, review, verdict, result, release = [read(k+'.json') for k in
        ('history','sweep','finite_overlap','continuous_overlap','passage','gate_review','verdict','result','released')]
    check(release['GPU_use_released'] and not release['owned_simulations_running'], 'archive unfinished')
    for k,v in history['sha256'].items():
        check(digest(ROOT/k) == v, 'input hash '+k)
    scene = read(FIXTURE)
    opening = fixture(scene,sweep,read('location.json'))
    check(all(r['trajectory_sha256'] == history['sha256']['trajectory.jsonl'] for r in
              (sweep,finite,cont,passage,review)) and cont['opening'] == opening
          and cont['mesh_sha256'] == review['mesh_sha256'] == sweep['mesh_sha256']
          and passage['audit_sha256'] == history['sha256']['audit.jsonl'] and sweep['ok'], 'GT bindings')
    traj = list(map(json.loads,(ROOT/'trajectory.jsonl').read_bytes().splitlines()))
    audit_rows = list(map(json.loads,(ROOT/'audit.jsonl').read_bytes().splitlines()))
    nav = [r['result'] for r in map(json.loads,(ROOT/'receipts.jsonl').read_bytes().splitlines())]
    ht = [r for r in audit_rows if r['topic'] == 'ht']
    check(nav == [r['result'] for r in audit_rows if r['topic'] == 'navigation_status']
          and len(traj) == history['entities'] == sweep['poses'] == passage['poses'] == finite['records']
          and len(nav) == history['reports'] == len(traj)-1 == result['actual_navigation_reports']
          and history['unacknowledged_entity_ns'] == [len(traj)*DT], 'readbacks and approvals')
    poses = [[q[k] for k in ('x','y','yaw')] for q in traj]
    for v,(p,r) in enumerate(zip(poses,traj),1):
        check(r['stamp_ns'] == v*DT and dist(p,r['odom_xyyaw']) < 1.e-7
              and close(r['z'],scene['floor_z_m']), 'entity pose')
        if v <= len(nav):
            n = nav[v-1]
            check(n['version'] == v and n['stamp_ns'] == n['map_ns'] == n['plan_ns'] == ht[v-1]['stamp_ns'] == v*DT
                  and dist(n['measured_pose'][:2],p[:2]) < 1.e-7
                  and abs(remainder(n['measured_pose'][2]-p[2],tau)) < 1.e-7, 'receipt pose')
        if v > 1:
            a = poses[v-2]
            ds,turn = r['signed_m'],r['turn_rad']
            check(not (ds and turn) and dist([a[0]+ds*cos(a[2]),a[1]+ds*sin(a[2])],p[:2]) < 1.e-7
                  and abs(remainder(a[2]+turn-p[2],tau)) < 1.e-7
                  and (not (ds or turn) or (nav[v-2]['ok'] and r['source_version'] == v-1
                       and r['source_plan_ns'] == r['nav_ack_ns'] == (v-1)*DT)), 'motion replay')
    (left,right),(entrance,exit_) = opening['x_m'],opening['y_m']
    center = [v for v,(x,y,_) in enumerate(poses,1) if left < x < right and entrance < y < exit_]
    hits = []
    for v,(p,q) in enumerate(zip(poses,poses[1:]),1):
        lower, upper = 0.,1.
        for k,(l,r) in enumerate((opening['x_m'],opening['y_m'])):
            z = q[k]-p[k]
            if abs(z) < 1.e-12:
                if not l <= p[k] <= r:
                    lower = 2.
            else:
                a,b = sorted(((l-p[k])/z,(r-p[k])/z))
                lower,upper = max(lower,a),min(upper,b)
        if lower <= upper:
            hits.append(dict(segment_start=v,from_fraction=lower,to_fraction=upper))
    first, last = center[0], poses[-1]
    check(first == review['first_strict_centre'] and len(center) == review['centre_frames']
          and [s['segment_start'] for s in hits] == cont['centre_inside_segment_starts']
          and all(q['first_centre_inside_ns'] == first*DT for q in passage['passage'].values())
          and dist(last,review['end_pose']) < 1.e-9 and max(p[1] for p in poses) < exit_
          and not verdict['arrival']['confirmed'] and verdict['terminal_readback_stationary'], 'centre crossing')
    target = result['goal_xyyaw']
    center_report = dict(first_inside=first,first_pose=poses[first-1],ranges=segments(center),inside_count=len(center),
        crossing_segment=hits[0], crossing_sim_s=(hits[0]['segment_start']+hits[0]['from_fraction'])/10,
        maximum_y_m=max(p[1] for p in poses),first_max_frame=1+max(range(len(poses)),key=lambda i:poses[i][1]),
        final=last,final_depth_m=last[1]-entrance,to_exit_m=exit_-last[1],goal=target,
        to_goal_xy_m=dist(last[:2],target[:2]),goal_yaw_error_rad=abs(remainder(last[2]-target[2],tau)),
        first_rejection_v=result['first_rejected_ns']//DT,arrived=verdict['arrival']['confirmed'])
    boxes = {k:footprint(k,half,poses,opening,finite['events'][k],cont['envelopes'][k],
                         review['aperture'][k],passage['passage'][k],nav) for k,half in [('body',BODY),('planning',PLAN)]}
    records = read('rejection_cdr.json')
    check(records['sha256'] == history['sha256']['rejection_cdr.zip'], 'HT archive metadata')
    direct = coverage(records,nav,ht,poses,opening)
    source = dict(history['sha256'],geometry_json=digest(FIXTURE),mesh_sha256=sweep['mesh_sha256'])
    source.update({f:digest(ROOT/f) for f in ('finite_overlap.json','continuous_overlap.json','passage.json',
                                             'gate_review.json','verdict.json','sweep.json','history.json','result.json')})
    return dict(source=str(ROOT),sources=source,opening=opening,frames=len(poses),tick_ns=DT,center=center_report,
                **boxes,coverage=direct,gt=dict(mesh_triangles=sweep['triangles'],raw_opening_checked=True,
                    body_sweep=sweep['envelope'],sampled_ground=sweep['ground']),
                scope=['离线核验同档室内仿真实体与网格。车心、车身正面积重叠、完全穿过和到达目标为不同判据。',
                       '进入方向为 +y，末姿朝 −y 倒驶，车尾在高 y 一侧。完全通过的差值是保持末姿沿 +y 平移至低 y 边缘碰到出口，还需越过边界。',
                       '侧余量只取狭口两端之间的有限截面。连续界用相邻 100 ms 端点直线平移或原地转动，转角分段凸包计入弦误差，不验证接触动力学。',
                       '末次实体回读无同戳地形和导航状态。实测面积逐张解码 me，按整数地图格去重，不加入先验。狭口内部另按中心落入开区间计格，不推算覆盖率。'])


if __name__ == '__main__':
    r = audit()
    OUT.write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(OUT,r['frames'],r['center'],r['coverage']['last_measured_m2'])
