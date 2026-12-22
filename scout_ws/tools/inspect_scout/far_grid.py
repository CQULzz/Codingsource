"""Reproduce the Indoor 3.2 m comparison directly from two read-only CDR bags.
From scout_ws with Humble Python libraries: OPENBLAS_NUM_THREADS=1 python3 -B tools/inspect_scout/far_grid.py
No ROS nodes, planner, GPU, simulated inputs or replay of future observations.
"""
import hashlib
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from PIL import Image
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from rclpy.serialization import deserialize_message

from draw import WS, OUT, S, INK, MUTED, TRACK, GOAL, ACCENT, UNKNOWN, Page, rgb, sha, require
from sim_grid import crop, digest, stamp, NS, SCORED, GROUND, OLD, BLOCK, PRIOR, ring

RUNS = ('indoor_farwire01', 'indoor_farwirecmu01')
FRAMES = (22, 23, 53, 54, 55, 62, 64, 81, 82)
WINDOW = (-40, 173, -81, 81)
GOAL_POSE = (3.2, 0., 0.)
# Half extents of the navigation model, not the smaller post-run mesh audit box.
A, B = .485, .370
NAME = 'far_grid'


def footprint(x, y, pose):
    """SAT overlap between closed map cells and a static oriented body rectangle."""
    px, py, theta = pose
    dx, dy = x*S-px, y*S-py
    u, v = math.cos(theta), math.sin(theta)
    q = S/2+1e-12
    pad = q*(abs(u)+abs(v))
    return ((abs(dx) <= A*abs(u)+B*abs(v)+q) & (abs(dy) <= A*abs(v)+B*abs(u)+q)
            & (abs(u*dx+v*dy) <= A+pad) & (abs(-v*dx+u*dy) <= B+pad))


def inspect(msg, frame, audit, nav):
    q, c = msg.info.pose.orientation, msg.info.pose.position
    cx, cy = round(c.x/S), round(c.y/S)
    require((q.x, q.y, q.z, q.w) == (0., 0., 0., 1.) and msg.header.frame_id == 'map'
            and not msg.outer_start_index and not msg.inner_start_index and msg.info.resolution == S
            and math.isclose(msg.info.length_x, 241*S) and math.isclose(msg.info.length_y, 241*S)
            and np.allclose([cx*S, cy*S], [c.x, c.y], atol=1e-9, rtol=0), 'unaligned grid')
    require(len(set(msg.layers)) == len(msg.layers) == len(msg.data), 'layer names')
    d = {}
    for k, layer in zip(msg.layers, msg.data):
        layout = [(t.label, t.size, t.stride) for t in layer.layout.dim]
        require(not layer.layout.data_offset and layout == [('column_index', 241, 58081),
                ('row_index', 241, 241)], 'unexpected CDR layout')
        d[k] = np.asarray(layer.data, dtype=np.float32).reshape((241, 241), order='F')
    masks = {}
    for k in ('me', 'ph', 'fresh', 'hard', 'ob', 'expired', 'v'):
        require(np.all((d[k] == 0) | (d[k] == 1)), k)
        masks[k] = d[k].astype(bool)
    me, ph, fresh, hard, ob, old, v = masks.values()
    ok = me & v
    require(np.array_equal(me, ph) and not np.any((fresh & ~me) | (hard & ~ob)
            | (ob & me) | (old & (me | ob))), 'invalid classes')
    require(np.array_equal(np.isfinite(d['h']), me | ob | old), 'height provenance')
    for k in range(8):
        score = d[f's{k}']
        require(np.array_equal(np.isfinite(score), ok) and np.isnan(score[~ok]).all()
                and (score[ok] >= 0).all() and (score[ok] <= 1).all(), 'score validity')
    masks.update(scored=ok, unknown=~(me | ob | old))
    i, j = np.indices(me.shape)
    x, y = 120+cx-i, 120+cy-j
    # Unit is centimetres. All four corners must be in the fixed disk.
    prior = (4*abs(x)+2)**2 + (4*abs(y)+2)**2 <= 300**2
    goal = footprint(x, y, GOAL_POSE)
    require(np.array_equal(goal, (x >= 68) & (x <= 92) & (abs(y) <= 9))
            and int(goal.sum()) == 475 and int((goal & prior).sum()) == 131, 'goal footprint')
    def summary(region):
        return {**{k: int(a[region].sum()) for k,a in masks.items()}, 'total': int(me[region].size),
                'inside_prior': int(prior[region].sum())}
    all_cells = summary(np.s_[:,:])
    require(audit['center'][:2] == [c.x, c.y] and audit['all_eight_valid'] == all_cells['scored']
            and all(audit[k] == all_cells[k] for k in ('me','ob','v','hard','fresh','ph')), 'HT audit')
    pos = nav['measured_pose'][:3]
    require(abs(pos[0]-c.x) < .02001 and abs(pos[1]-c.y) < .02001, 'odometry registration')
    report = dict(frame=frame, ns=stamp(msg), center_xy_m=[c.x,c.y], pose_xyyaw=pos,
                  full_grid=all_cells, goal_footprint=summary(goal), current_footprint=summary(footprint(x,y,pos)),
                  nav_status=nav['status'], nav_target=nav['final_goal'], prior_cells=nav['prior_cells'],
                  executed_sweep={k:v for k,v in nav.items() if k.startswith('executed_')})
    require(nav['prior_cells'] == 17393 and nav['final_goal'] == list(GOAL_POSE), 'wrong mission')
    if frame >= 54:
        report['common_window'] = summary(crop(cx, cy, WINDOW))
    raw = np.full((*me.shape, 3), rgb(UNKNOWN), dtype=np.uint8)
    raw[me], raw[ok], raw[old], raw[ob] = rgb(GROUND), rgb(SCORED), rgb(OLD), rgb(BLOCK)
    return report, raw


def read(name):
    root = WS/'evidence/sim'/name
    path = root/'observations/observations_0.db3'
    audit = {}
    for line in (root/'audit.jsonl').read_text().splitlines():
        r = json.loads(line)
        if r['topic'] == 'ht':
            audit[r['stamp_ns']] = r
    trace = [json.loads(s) for s in (root/'trajectory.jsonl').read_text().splitlines()]
    tag = next(s for s in (root/'launch.log').read_text().splitlines() if 'variance_tick_ns' in s)
    meta = json.loads(tag[tag.index('{'):])
    db = sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)
    nav, frames, rasters, hashes, poses = {}, {}, {}, [], []
    counts = {}
    try:
        sql = ('SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
               'WHERE t.name=? AND t.serialization_format="cdr" ORDER BY m.id')
        for topic, cls in [('odom', Odometry), ('points', PointCloud2),
                           ('navigation_status', String), ('ht', GridMap)]:
            n = 0
            for n, (blob,) in enumerate(db.execute(sql, ('/scout/'+topic,)), 1):
                ns = n*NS
                if cls == GridMap and n not in FRAMES:
                    # Check the header of every grid, but retain no extra rasters.
                    header = deserialize_message(blob, cls).header
                    require(header.stamp.sec*10**9+header.stamp.nanosec == ns, 'grid time')
                    continue
                msg = deserialize_message(blob, cls)
                if cls == String:
                    row = json.loads(msg.data)
                    require(row['stamp_ns'] == row['map_ns'] == row['plan_ns'] == ns
                            and row['version'] == n and np.allclose(poses[n-1], row['measured_pose'][:3],
                            rtol=0, atol=1e-9), 'navigation sync')
                    nav[n] = row
                    continue
                require(stamp(msg) == ns and msg.header.frame_id == 'map', 'sensor sync')
                tr = trace[n-1]
                if cls == Odometry:
                    p, q = msg.pose.pose.position, msg.pose.pose.orientation
                    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    pose = (p.x, p.y, yaw)
                    require(tr['stamp_ns'] == ns and np.allclose(pose, [tr[k] for k in ('x','y','yaw')],
                            atol=2e-7, rtol=0), 'entity mismatch')
                    poses.append(pose)
                elif cls == PointCloud2:
                    h = hashlib.sha256(msg.data).hexdigest()
                    require(msg.width*msg.height == tr['points'] and h == tr['cloud_sha256'], 'raw scan hash')
                    hashes.append(h)
                else:
                    r, raw = inspect(msg, n, audit[ns], nav[n])
                    r.update(cdr_sha256=hashlib.sha256(blob).hexdigest(), execution=tr['state'])
                    frames[n] = r
                    if n in (54, len(nav)):
                        rasters[n] = raw
            counts[topic] = n
    finally:
        db.close()
    last = len(nav)
    require(last == counts['ht'] == len(trace)-1 and counts['points'] == counts['odom'] == len(trace)
            and poses[0] == (0., 0., 0.) and poses[last-1] == poses[last-2], 'recording boundary')
    stop = frames[last]['current_footprint']
    require(stop['total'] == nav[last]['executed_support_cells']
            and stop['me'] == nav[last]['executed_measured_cells']
            and stop['expired'] == nav[last]['executed_expired_prior_cells'], 'stationary body audit')
    return dict(run=name, source=str(path.relative_to(WS)), db_sha256=digest(path),
                trajectory_sha256=sha(root/'trajectory.jsonl'), counts=counts, metadata=meta,
                frames=frames, last_grid=last), rasters, poses, hashes


def panel(p, left, top, data, raw, poses, n):
    r = data['frames'][n]
    cx, cy = (round(a/S) for a in r['center_xy_m'])
    lo, hi, bottom, upper = WINDOW
    grid = raw[crop(cx,cy,WINDOW)][::-1].transpose(1,0,2)
    scale = 5
    w, h = (hi-lo+1)*scale, (upper-bottom+1)*scale
    canvas = Image.fromarray(grid).resize((w,h), getattr(Image, 'Resampling', Image).NEAREST)
    def pt(x,y):
        return round((x/S-lo+.5)*scale-.5), round((upper-y/S+.5)*scale-.5)
    from PIL import ImageDraw
    d = ImageDraw.Draw(canvas)
    box = (*pt(-3, 3), *pt(3, -3))
    for a in range(0,360,6):
        d.arc(box, start=a, end=a+3.5, fill=PRIOR, width=5)
    a,b = pt(3.2,0.)
    # Outline the union of the actual 25 x 19 goal cells. No synthetic terrain fills.
    for pad, color, width in [(5,'white',6), (3,GOAL,4)]:
        d.rectangle((a-62-pad,b-47-pad,a+62+pad,b+47+pad), outline=color, width=width)
    p.im.paste(canvas, (left,top))
    p.d.rectangle((left-1,top-1,left+w,top+h), outline='#91A7B1', width=2)
    def xy(x,y):
        a,b = pt(x,y)
        return left+a, top+b
    pts = [xy(*z[:2]) for z in poses[:n]]
    for color, width in [('white',13), (TRACK,7)]:
        p.d.line(pts, fill=color, width=width)
    p.dot(pts[0], 9, TRACK, 'white', 3)
    ring(p, xy(3.2,0.), 16, GOAL, 4)
    x,y = pts[-1]
    theta = poses[n-1][2]
    for radius, color in ((20,'white'), (15,TRACK)):
        p.d.polygon([(x+radius*k*math.cos(theta+a), y-radius*k*math.sin(theta+a))
                     for a,k in [(0,1.2),(2.45,1.),(math.pi,.44),(-2.45,1.)]],fill=color)
    for t in (-1,0,1,2,3,4,5,6):
        x,y = xy(t,0)
        p.d.line((x,top+h,x,top+h+7), fill=MUTED, width=2)
        p.label(x,top+h+26,str(t),24,MUTED,anchor='mm')
    for t in (-3,-2,-1,0,1,2,3):
        x,y = xy(0,t)
        p.d.line((left-7,y,left,y), fill=MUTED, width=2)
        p.label(left-15,y,str(t),24,MUTED,anchor='rm')
    p.label(left-14,top-21,'y / m',22,MUTED,'Medium','rm')
    p.label(left+w,top+h+26,'x / m',23,MUTED,'Medium','rm')
    counts, at = r['full_grid'], r['goal_footprint']
    p.label(left,top+h+79,f"全图    直测 {counts['me']:,}     有效评分 {counts['scored']:,}     过期 {counts['expired']:,}     障碍 {counts['ob']:,}",28,INK,'Medium')
    p.label(left,top+h+133,f"目标区    直测 {at['me']}     有效评分 {at['scored']}     本帧直测 {at['fresh']}",29,ACCENT,'Bold')


def draw(results):
    p = Page(2450, 2740)
    p.label(74,64,'Indoor  |  目标停车区的直测支撑与八向评分',50,INK,'Bold')
    p.label(2372,66,'3.20 m 目标   /   仿真记录',34,ACCENT,'Bold','rm')
    p.label(76,139,'原始 GridMap   ·   相同世界窗口，向右 +x、向上 +y    ·    每格 0.04 m    ·    直测含仍有效的历史观测，有效评分须八向均有效',29,MUTED)
    p.rule(75,180,2375)
    for x,color,text in [(75,SCORED,'直测且有八向评分'),(412,GROUND,'直测但无有效评分'),
                         (747,OLD,'过期'),(904,BLOCK,'障碍判定'),(1126,UNKNOWN,'未知')]:
        p.key(x,225,color,text,27)
    p.arrow((1304,225),(1373,225),TRACK,7,20)
    p.label(1391,225,'已驶轨迹与车头',27,MUTED)
    p.d.rectangle((1673,211,1711,239),outline=GOAL,width=4)
    p.label(1724,225,'目标停车区',27,MUTED)
    for n in range(4):
        p.d.line((1964+21*n,225,1976+21*n,225),fill=PRIOR,width=5)
    p.label(2064,225,'起点 3 m 先验边界',27,MUTED)
    for left,(data,rasters,poses,hashes) in zip((110,1295),results):
        profile = data['metadata']['variance_profile']
        p.label(left,307,data['run'],39,INK,'Bold')
        p.label(left+1070,308,f'方差配置  {profile}',31,ACCENT,'Medium','rm')
        p.rule(left,351,left+1070)
        p.label(left,408,'第 54 帧   ·   5.4 s',35,INK,'Bold')
        p.label(left+1070,410,'相同观测位置    x = 2.12 m    航向 0°',28,MUTED,'Medium','rm')
        panel(p,left,474,data,rasters[54],poses,54)
        last = data['last_grid']
        row = data['frames'][last]
        pose = row['pose_xyyaw']
        state = '到达' if row['execution']=='reached' else '未到达，已停'
        p.label(left,1515,f'末帧 HT   ·   第 {last} 帧   ·   {last/10:.1f} s',34,INK,'Bold')
        p.label(left+1070,1516,f"{state}    x = {pose[0]:.2f} m    航向 {math.degrees(pose[2]):.1f}°",28,MUTED,'Medium','rm')
        panel(p,left,1580,data,rasters[last],poses,last)
    p.rule(75,2577,2375)
    p.label(75,2620,'目标停车区为 (3.20, 0) m 处朝 +x 的车体所触及的 25 × 19 格，仅 131 格符合起点先验范围。先验不计入直测。全图按各自 241 × 241 格统计。',26,MUTED)
    p.label(75,2664,'前 54 帧点云负载与实体位姿相同，第 55 帧起两轮运动和观测分开。末帧比较描述各自结果，无法单独证明配置变化导致到达。',26,MUTED)
    p.label(75,2707,'下排只显示各自最后一帧有 HT 的记录。左图车心停在 x = 2.12 m，右图停车时 475 格均为此前直接测得且仍有效的支撑。',25,MUTED)
    p.label(2374,2707,'离线数据图  ·  非 RViz 截图',25,INK,'Medium','rm')
    p.save(NAME)


def main():
    results = [read(name) for name in RUNS]
    a,b = results
    first = next(i for i,(x,y) in enumerate(zip(a[3],b[3]),1) if x != y)
    require(first == 55 and a[2][:54] == b[2][:54] and a[2][54] != b[2][54], 'shared input history')
    require([data['last_grid'] for data,*_ in results] == [64,82], 'unexpected archive length')
    for data,_,poses,_ in results:
        require(poses[53] == (2.12,0.,0.), 'unexpected common position')
        for n in (54,data['last_grid']):
            require(data['frames'][n]['goal_footprint']['me'] == 475, 'target support changed')
    final = b[0]['frames'][82]
    require(final['pose_xyyaw'] == list(GOAL_POSE) and final['goal_footprint']['fresh'] == 0
            and final['goal_footprint']['scored'] == 475 and final['execution'] == 'reached'
            and a[0]['frames'][64]['execution'] == 'stopped', 'terminal facts changed')
    draw(results)
    report = dict(source='Offline CDR, SQLite mode=ro immutable=1. No control, planning or new simulation.',
                  runs=[a[0],b[0]], first_different_cloud_payload_frame=first, common_pose_frames=54,
                  raw_pointcloud_sha256_matched_against_each_trajectory=True,
                  window_grid_centers_xmin_xmax_ymin_ymax=WINDOW, grid_m=S,
                  native_indices='i=120+cx-x, j=120+cy-y in cells; CDR flat index j*241+i',
                  goal_xyyaw=GOAL_POSE, planner_half_extents_m=[A,B], goal_cell_bounds=[68,92,-9,9],
                  goal_cell_method='Closed footprint and cell overlap by separating axis theorem. '
                  '131 whole cells inside fixed 3 m disk, 344 ineligible for prior. '
                  'Goal footprint is a fixed diagnostic ROI, distinct from previous executed motion sweep.',
                  limitations='The positions diverge after frame 54. Only retained valid observations '
                  'are counted as me; fresh is its same-frame subset. Scores are not a safety verdict.',
                  png_sha256=sha(OUT/(NAME+'.png')), code_sha256={p.name:sha(p) for p in
                      [Path(__file__).with_name(t) for t in ('far_grid.py','sim_grid.py','draw.py')]})
    (OUT/(NAME+'.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print([(r['run'],r['frames'][r['last_grid']]['goal_footprint']) for r in report['runs']])


if __name__ == '__main__':
    main()
