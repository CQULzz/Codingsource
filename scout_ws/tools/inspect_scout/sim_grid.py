"""Offline inspection of indoor_raw01 only. No ROS node or GPU is started.
From scout_ws, with ROS 2 Humble Python libraries available:
OPENBLAS_NUM_THREADS=1 python3 -B tools/inspect_scout/sim_grid.py
"""
import hashlib
import json
from math import atan2, isclose
from pathlib import Path
import sqlite3

import numpy as np
from PIL import Image
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from draw import (WS, OUT, S, INK, MUTED, TRACK, GOAL, ACCENT, UNKNOWN, Page, Map,
                  require, rgb, sha)

RUN = WS/'evidence/sim/indoor_raw01'
DB = RUN/'observations/observations_0.db3'
DEST = 'indoor_grid'
TIMES = (22, 23, 32)
NS = 100_000_000
DIAG = (18, 7)
# Inclusive world grid indices at the cell centers, tied to the first pose.
OVERVIEW = (-90, 140, -115, 115)
DETAIL = (-5, 40, -11, 17)
SCORED, GROUND, OLD, BLOCK, PRIOR = '#24877C', '#A8DECF', '#DF7A08', '#993357', '#6954A1'


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(2**18), b''):
            h.update(chunk)
    return h.hexdigest()


def stamp(msg):
    t = msg.header.stamp
    return t.sec*10**9+t.nanosec


def crop(cx, cy, limits):
    xmin, xmax, ymin, ymax = limits
    i, j = 120+cx-xmax, 120+cy-ymax
    sx, sy = xmax-xmin+1, ymax-ymin+1
    require(i >= 0 and j >= 0 and i+sx <= 241 and j+sy <= 241, 'window outside sensor grid')
    return (slice(i, i+sx), slice(j, j+sy))


def decode(msg, audit):
    info = msg.info
    p, q = info.pose.position, info.pose.orientation
    require(msg.header.frame_id == 'map' and (q.x, q.y, q.z, q.w) == (0., 0., 0., 1.)
            and (msg.outer_start_index, msg.inner_start_index) == (0, 0), 'grid frame')
    require(info.resolution == S and isclose(info.length_x, 241*S)
            and isclose(info.length_y, 241*S), 'grid geometry')
    cx, cy = round(p.x/S), round(p.y/S)
    require(isclose(cx*S, p.x) and isclose(cy*S, p.y), 'center not registered')
    require(len(set(msg.layers)) == len(msg.layers) == len(msg.data), 'malformed layer names')
    raw = {}
    for k, layer in zip(msg.layers, msg.data):
        layout = [(v.label, v.size, v.stride) for v in layer.layout.dim]
        require(not layer.layout.data_offset and layout == [
            ('column_index', 241, 241**2), ('row_index', 241, 241)], 'wire layout')
        raw[k] = np.asarray(layer.data, dtype=np.float32).reshape((241, 241), order='F')
    flags = {}
    for k in ('ph', 'v', 'me', 'ob', 'hard', 'fresh', 'expired'):
        require(np.all((raw[k] == 0) | (raw[k] == 1)), k)
        flags[k] = raw[k].astype(bool)
    me, ob, old = [flags[k] for k in ('me', 'ob', 'expired')]
    good = me & flags['v']
    require(np.array_equal(me, flags['ph']) and np.array_equal(ob, flags['hard']), 'class mismatch')
    require(not np.any((me & ob) | (old & (me | ob)) | (flags['fresh'] & ~me)), 'overlap')
    require(np.array_equal(np.isfinite(raw['h']), me | ob | old), 'height provenance')
    for k in range(8):
        a = raw[f's{k}']
        require(np.array_equal(np.isfinite(a), good) and np.all((a[good] >= 0) & (a[good] <= 1))
                and np.isnan(a[~good]).all(), 'invalid HT mask or score')
    flags['scored'] = good
    flags['unknown'] = ~(me | ob | old)
    counts = {k: int(v.sum()) for k, v in flags.items()}
    require(all(audit[k] == counts[k] for k in ('me', 'v', 'ph', 'hard', 'ob', 'fresh'))
            and audit['all_eight_valid'] == counts['scored']
            and audit['center'][:2] == [p.x, p.y], 'audit mismatch')
    diag = (120+cx-DIAG[0], 120+cy-DIAG[1])
    cell = {k: bool(mask[diag]) for k, mask in flags.items()}
    cell.update(native_ij=list(diag), wire_index=241*diag[1]+diag[0],
                h_m=float(raw['h'][diag]), s0_to_s7=[
                    float(raw[f's{k}'][diag]) if good[diag] else None for k in range(8)])
    require(raw['h'][diag] == msg.data[msg.layers.index('h')].data[cell['wire_index']], 'diagnostic index')
    color = np.full((*me.shape, 3), rgb(UNKNOWN), dtype=np.uint8)
    color[me], color[good], color[old], color[ob] = rgb(GROUND), rgb(SCORED), rgb(OLD), rgb(BLOCK)
    region = crop(cx, cy, OVERVIEW)
    report = dict(frame=stamp(msg)//NS, stamp_ns=stamp(msg), center_xy_m=[p.x, p.y],
                  native_full_grid=counts, diagnostic_cell=cell,
                  same_window={k: int(v[region].sum()) for k, v in flags.items()})
    return color, report


def read():
    audit = {}
    for line in (RUN/'audit.jsonl').read_text().splitlines():
        row = json.loads(line)
        if row['topic'] == 'ht':
            audit[row['stamp_ns']] = row
    traj = [json.loads(line) for line in (RUN/'trajectory.jsonl').read_text().splitlines()]
    layers, frames, nav, odom = {}, {}, {}, {}
    conn = sqlite3.connect(DB.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)
    types = {'/scout/odom': Odometry, '/scout/ht': GridMap, '/scout/navigation_status': String}
    last = {k: 0 for k in types}
    try:
        # Walk each topic in recording order. Retain only selected grids, and truncate
        # each overlaid trajectory at its own observation time.
        query = ('SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
                 'WHERE t.name=? AND t.serialization_format="cdr" ORDER BY m.id')
        for topic, cls in types.items():
            for (data,) in conn.execute(query, (topic,)):
                msg = deserialize_message(data, cls)
                if cls == String:
                    record = json.loads(msg.data)
                    ns = record['stamp_ns']
                else:
                    ns = stamp(msg)
                require(ns == last[topic]+NS, 'missing or unordered '+topic)
                last[topic] = ns
                f = ns//NS
                if cls == Odometry:
                    xyz, q = msg.pose.pose.position, msg.pose.pose.orientation
                    pose = (xyz.x, xyz.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
                    row = traj[f-1]
                    require(row['stamp_ns'] == ns and msg.header.frame_id == 'map'
                            and np.allclose([row[k] for k in ('x', 'y', 'yaw')], pose, rtol=0, atol=2e-7),
                            'trajectory and odometry differ')
                    odom[f] = pose
                elif cls == GridMap and f in TIMES:
                    layers[f], frames[f] = decode(msg, audit[ns])
                    frames[f]['cdr_sha256'] = hashlib.sha256(data).hexdigest()
                elif cls == String and f in TIMES:
                    nav[f] = record
    finally:
        conn.close()
    require(last['/scout/ht'] == 32*NS and last['/scout/odom'] == 33*NS
            and last['/scout/navigation_status'] == 32*NS, 'recording boundary changed')
    require(odom[1] == (0., 0., 0.), 'wrong origin')
    for n in TIMES:
        row, r = nav[n], frames[n]
        require(row['version'] == n and row['map_ns'] == row['plan_ns'] == n*NS
                and row['measured_pose'][:3] == list(odom[n]) and row['target'] == [1.2, 0., 0.]
                and row['prior_cells'] == 17393 and row['scored'] == r['native_full_grid']['scored'],
                'navigation and perception differ')
        r.update(entity_xyyaw=odom[n], target_xyyaw=row['target'], status=row['status'],
                 execution=traj[n-1]['state'], prior_checks=row['prior_checks'],
                 prior_cells=row['prior_cells'], path_m=row['path_m'])
    require(frames[22]['diagnostic_cell']['scored'] and
            all(frames[t]['diagnostic_cell']['expired'] for t in (23, 32)), 'diagnostic state changed')
    return layers, frames, odom, last


def ring(p, xy, radius, color, width=4):
    x, y = xy
    for r, col, w in ((radius+2, 'white', width+4), (radius, color, width)):
        p.d.ellipse((x-r, y-r, x+r, y+r), outline=col, width=w)


def overlay(p, pt, poses, target, detail):
    pts = [pt(*pose[:2]) for pose in poses]
    for col, width in [('white', 12 if detail else 9), (TRACK, 7 if detail else 5)]:
        p.d.line(pts, fill=col, width=width)
    p.dot(pts[0], 8 if detail else 5, TRACK, 'white', 2)
    # Keep the target visible under the final measured heading.
    rg = 18 if detail else 12
    ring(p, pt(*target[:2]), rg, GOAL, 4)
    x, y = pts[-1]
    for r, col in [(rg-2, 'white'), (rg-5, TRACK)]:
        p.d.polygon([(x+r, y), (x-r, y-r*.67), (x-r*.6, y), (x-r, y+r*.67)], fill=col)
    x, y = pt(DIAG[0]*S, DIAG[1]*S)
    if detail:
        for r, c, w in ((12, 'white', 5), (11, INK, 3)):
            p.d.rectangle((x-r, y-r, x+r, y+r), outline=c, width=w)
    else:
        ring(p, (x, y), 7, INK, 3)


def draw(layers, frames, odom):
    p = Page(2450, 2050)
    p.label(76, 63, 'Indoor  |  同一位置的地面证据如何变化', 53, INK, 'Bold')
    p.label(2372, 64, '原始 GridMap   /   indoor_raw01', 35, ACCENT, 'Bold', 'rm')
    p.label(78, 134, '仿真记录  ·  三幅图使用相同的 map 世界窗口，向右 +x、向上 +y，每格 0.04 m。轨迹只画到各自时刻。', 29, MUTED)
    p.rule(77, 177, 2374)
    for x, color, text in [(78, SCORED, '直测且有八向评分'), (430, GROUND, '直测但无有效评分'),
                           (798, OLD, '过期支撑'), (1042, BLOCK, '障碍判定'), (1287, UNKNOWN, '未知')]:
        p.key(x, 224, color, text, 29)
    for k in range(4):
        p.d.line((1510+k*23, 224, 1523+k*23, 224), fill=PRIOR, width=5)
    p.label(1615, 224, '起点 3 m 先验边界，虚线内仍按观测着色', 29, MUTED)
    p.arrow((80, 283), (145, 283), TRACK, 7, 24)
    p.label(165, 283, '已执行轨迹与车头', 28, MUTED)
    ring(p, (551, 283), 14, GOAL)
    p.label(581, 283, '目标 (1.20, 0) m', 28, MUTED)
    ring(p, (953, 283), 12, INK)
    p.label(980, 283, '诊断格 (0.72, 0.28) m，局部图中用方框标记', 28, MUTED)
    p.label(2371, 283, '直测包含仍有效的历史观测', 28, ACCENT, 'Medium', 'rm')
    p.rule(77, 329, 2374)
    for n, left in zip(TIMES, (105, 893, 1681)):
        raw, r = layers[n], frames[n]
        x, y = r['center_xy_m']
        cx, cy = round(x/S), round(y/S)
        states = [odom[i] for i in range(1, n+1)]
        require(all(t[1:] == (0., 0.) for t in states), 'unexpected nonstraight trajectory')
        p.label(left, 385, f'第 {n} 帧', 39, INK, 'Bold')
        p.label(left+693, 385, f'{n/10:.1f} s   ·   车体 x = {states[-1][0]:.2f} m', 30, MUTED, 'Medium', 'rm')
        xmin, xmax, ymin, ymax = OVERVIEW
        g = Map(p, raw, (x, y), left, 452, 3, (120+xmin-cx, 120+cy-ymax, xmax-xmin+1))
        require(np.allclose([g.x0, g.x1, g.y0, g.y1], [(xmin-.5)*S, (xmax+.5)*S,
                (ymin-.5)*S, (ymax+.5)*S]), 'overview alignment')
        g.axes(2, 24)
        box = (*g.pt((-3, 3)), *g.pt((3, -3)))
        for a in range(0, 360, 6):
            p.d.arc(box, start=a, end=a+3.6, fill=PRIOR, width=4)
        overlay(p, lambda u, v: g.pt((u,v)), states, r['target_xyyaw'], False)
        p.label(left, 1266, '诊断格周边放大', 32, INK, 'Bold')
        cell = r['diagnostic_cell']
        info = '直测，八向均有效' if cell['scored'] else '已过期，无有效评分'
        p.label(left+692, 1266, info, 28, ACCENT if cell['scored'] else '#9C5300', 'Bold', 'rm')
        u0, u1, v0, v1 = DETAIL
        z = raw[crop(cx, cy, DETAIL)][::-1].transpose(1, 0, 2)
        scale, top = 15, 1322
        width, height = (u1-u0+1)*scale, (v1-v0+1)*scale
        p.im.paste(Image.fromarray(z).resize((width, height), getattr(Image,'Resampling',Image).NEAREST), (left, top))
        p.d.rectangle((left-1, top-1, left+width, top+height), outline='#91A7B1', width=2)
        def pt(u, v):
            return (left+round((u/S-u0+.5)*scale-.5), top+round((v1-v/S+.5)*scale-.5))
        overlay(p, pt, states, r['target_xyyaw'], True)
        require(p.im.getpixel(pt(DIAG[0]*S, DIAG[1]*S)) == rgb(SCORED if cell['scored'] else OLD),
                'wrong highlighted cell color')
        for t in (0., .4, .8, 1.2, 1.6):
            tx, ty = pt(t, v0*S)
            p.d.line((tx, top+height, tx, top+height+7), fill=MUTED, width=2)
            p.label(tx, top+height+28, f'{t:g}', 22, MUTED, anchor='mm')
        for t in (-.4, 0., .4):
            tx, ty = pt(u0*S, t)
            p.d.line((left-7, ty, left, ty), fill=MUTED, width=2)
            p.label(left-13, ty, f'{t:g}', 22, MUTED, anchor='rm')
        a = r['native_full_grid']
        p.label(left, 1845, f"直测 {a['me']:,}    ·    有效评分 {a['scored']:,}", 30, INK, 'Bold')
        p.label(left, 1900, f"过期 {a['expired']:,}    ·    障碍 {a['ob']:,}    ·    未知 {a['unknown']:,}", 28, MUTED)
    p.rule(77, 1947, 2373)
    p.label(77, 1985, '统计按各帧完整 241 × 241 网格计数，单位为格。有效评分属于直测子集。图中仅显示共同窗口及局部，横轴 x、纵轴 y 的单位均为 m。', 26, MUTED)
    p.label(77, 2025, '仅重跑保留了原始网格，首次运行没有逐格记录。第 33 帧有点云、里程计、TF 与执行状态，无 HT 和规划记录。', 25, MUTED)
    p.label(2375, 2025, '离线数据图  ·  非 RViz 截图', 25, INK, 'Medium', 'rm')
    p.save(DEST)


def main():
    layers, frames, odom, last = read()
    digest_db = digest(DB)
    require(digest_db == json.loads((RUN/'cell_audit.json').read_text())['db_sha256'],
            'bag hash differs from the original recorded audit')
    draw(layers, frames, odom)
    report = {
        'run': RUN.name, 'source': str(DB.relative_to(WS)), 'sha256': digest_db,
        'trajectory_sha256': sha(RUN/'trajectory.jsonl'), 'audit_sha256': sha(RUN/'audit.jsonl'),
        'script_sha256': sha(Path(__file__)), 'draw_sha256': sha(Path(__file__).with_name('draw.py')),
        'png_sha256': sha(OUT/(DEST+'.png')), 'last_topic_stamp_ns': last,
        'method': 'Read-only immutable SQLite. Decode CDR offline. GridMap native i,j run along -x,-y, '
                  'wire index j*241+i. Compare navigation header stamps, trajectory and HT audit. '
                  'No planning, ROS nodes, GPU, RViz or new simulation.',
        'scope': 'Only indoor_raw01 has raw grids in this pair. No claim about cell state in indoor_a01.',
        'axes': 'map +x right, +y up, units m', 'grid_m': S,
        'window_center_indices_xmin_xmax_ymin_ymax': OVERVIEW,
        'detail_center_indices_xmin_xmax_ymin_ymax': DETAIL, 'diagnostic_cell_xy': DIAG,
        'prior': '3 m fixed disk about initial position. Plotted as a reference boundary only. '
                 'The planner uses whole cells inside the disk. No prior is counted as observed.',
        'partition': 'me, ob, expired, unknown. scored is a subset of me with all eight s values finite.',
        'frames': list(frames.values())}
    (OUT/(DEST+'.json')).write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)+'\n')
    for n in TIMES:
        print(n, frames[n]['native_full_grid'], frames[n]['diagnostic_cell'])


if __name__ == '__main__':
    main()
