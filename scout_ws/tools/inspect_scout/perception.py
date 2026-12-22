"""Plot and verify the first replay and the first dense navigation solution. Run from scout_ws with
python3 -B tools/inspect_scout/perception.py
No interpolation, fabricated scores, ROS, inference or planning.
"""
import json
from math import cos, sin, radians, degrees
from pathlib import Path

import numpy as np
from PIL import Image

from draw import (Page, Map, WS, DATA, OUT, S, INK, MUTED, TRACK, ACCENT, UNKNOWN,
                  require, sample, sha, paint, rgb)

SUPPORTED = '#017A6D'
NO_SCORE = '#7C95AE'
REJECTED = '#A53E61'
ELEV = ('#243F95', '#1686B4', '#008571', '#A99634', '#D35A25', '#80335C')
BREAKS = (-.15, 0., .15, .30, .45, 1.70)
SCORE = ('#982B49', '#DE6836', '#DAAD46', '#249D87', '#004B67')


def verify(frame):
    if frame == 20:
        log = DATA/'replay_first20.jsonl'
        a, history, header = sample(20, moving=False)
    else:
        log = DATA/'registered.jsonl'
        a, history, header = sample(frame, folder=DATA/'registered', log=log)
        with (OUT/'registered.jsonl').open() as stream:
            for line in stream:
                item = json.loads(line)
                if item['frame'] == frame:
                    break
        require(item['file_sha256']==a['sha256'] and item['stamp_ns']==int(a['ns']), 'unmatched navigation map')
    m, v, ob, ph, h, s, ok = [a[k] for k in ('me', 'v', 'ob', 'ph', 'h', 's', 'ok')]
    missing = ~np.isfinite(h)
    require(h.shape == m.shape and np.array_equal(m, ph), 'unexpected physical support')
    require(np.array_equal(m | ob, ~missing) and not (m & ob).any(), 'mask partition')
    require(np.array_equal(ok, v & ph & ~ob), 'perception and navigation masks disagree')
    require(ok.any() and (h[m].min() >= BREAKS[0]) and (h[m].max() <= BREAKS[-1]), 'elevation scale')
    if frame==20:
        require(np.allclose(a['xy'][:2], 0., atol=1e-9), 'expected the fixed first window')
    require(np.allclose(a['xy'][:2] / S, np.rint(a['xy'][:2] / S)), 'cell alignment')
    groups = (ok, m & ~v, ob, missing)
    require(np.all(np.sum(groups, axis=0) == 1), 'overlap or gap in displayed classes')
    values = s[:, ok].astype(float)
    lo, hi = values.min(axis=0), values.max(axis=0)
    spread = hi - lo
    ids = np.argwhere(ok)
    i, j = map(int, ids[np.argmax(spread)])
    point = a['xy'][:2] + (120 - np.array([i, j])) * S
    require(np.array_equal(np.rint(120 - (point-a['xy'][:2]) / S), [i, j]), 'wrong map axes')
    angles = [45*k for k in range(8)]
    root = a['root_m']
    trajectory = np.array([r['root_m'][:2] for r in history])
    result = {
        'source': {'bag': Path(header['bag']).name, 'frame': frame, 'ns': int(a['ns']),
                   'npz': a['archive'], 'npz_sha256': a['sha256'],
                   'log': str(log.relative_to(WS)), 'log_sha256': sha(log),
                   'model_sha256': header['model_sha256'], 'weight_sha256': header['weight_sha256'],
                   'mapper_profile': header['mapper_profile'],
                   'code_sha256': {p.name: sha(p) for p in [Path(__file__), Path(__file__).with_name('draw.py')]}},
        'scope': '固定轨迹真实回放的离线感知数据图。无 RViz 截图、路径执行或闭环验证。',
        'map': {'frame': 'map', 'basis': 'ENU axes with origin at the first base_footprint',
                'enu_origin_m': a['enu_origin'].tolist(), 'root_xy_m_yaw_rad': root.tolist(),
                'yaw_deg': float(degrees(root[2])), 'pose_interpolation_ns': a['pose_ns'].tolist(),
                'max_displacement_from_start_m': float(np.linalg.norm(trajectory-trajectory[0], axis=1).max()),
                'center_xy_m': a['xy'][:2].tolist(), 'resolution_m': S, 'shape': list(m.shape),
                'extent_xxyy_m': [float(t+d) for t in a['xy'][:2] for d in (-120.5*S,120.5*S)],
                'native_ij_to_world': 'x=cx+(120-i)*0.04, y=cy+(120-j)*0.04',
                'ht_direction': 's[k] starts at map +x, positive counterclockwise, 45 degrees per channel'},
        'cells': {'total': int(m.size), 'direct_ground': int(m.sum()), 'valid_score_on_direct': int(ok.sum()),
                  'direct_without_score': int((m & ~v).sum()), 'obstacle_or_rejected': int(ob.sum()),
                  'missing_elevation': int(missing.sum()), 'network_support_v': int(v.sum()),
                  'v_outside_me': int((v & ~m).sum()), 'mask': 'me & v = ph & v & ~ob for this frame',
                  'equalities_checked': ['me == ph', 'me | ob == isfinite(h)', 'me & ob == false']},
        'direct_height_m': {'min': float(h[m].min()), 'median': float(np.median(h[m])),
                            'max': float(h[m].max()), 'piecewise_linear_color_stops_m': list(BREAKS)},
        'variation': {'threshold': .5, 'mixed': int(((lo < .5) & (hi >= .5)).sum()),
                      'all_below': int((hi < .5).sum()), 'all_at_or_above': int((lo >= .5).sum()),
                      'range_gt_1e-5': int((spread > 1e-5).sum()), 'median_range': float(np.median(spread))},
        'directions': [{'channel': k, 'angle_deg': theta, 'valid': int(len(z)), 'min': float(z.min()),
                        'mean': float(z.mean()), 'median': float(np.median(z)), 'max': float(z.max()),
                        'at_or_above_0.5': int((z >= .5).sum())}
                       for k, (theta, z) in enumerate(zip(angles, values))],
        'example': {'selection': 'largest max(s)-min(s) over me & v, first in native row-major order',
                    'ij': [i, j], 'map_xy_m': point.tolist(), 'range': float(spread.max()),
                    'scores_s0_to_s7': s[:, i, j].tolist()},
        'checks': 'NPZ time, pose, measured, scored, obstacles and varying counts match log. '
                  'Scored values are finite and in [0,1]. All plotted classes partition the full grid.'
    }
    return a, result


def colorbar(p, x, y, width, colors, labels):
    ramp = paint(np.linspace(0., 1., width)[None, :], colors)
    p.im.paste(Image.fromarray(np.repeat(ramp, 23, axis=0)), (x, y))
    for n, label in enumerate(labels):
        tx = round(x + n*(width-1)/(len(labels)-1))
        p.d.line((tx, y+23, tx, y+31), fill=MUTED, width=2)
        p.label(tx, y+49, label, 25, MUTED, anchor='mm')


def mark(grid, xy):
    x, y = grid.pt(xy)
    for radius, color, width in ((17, 'white', 4), (14, INK, 4), (10, 'white', 2)):
        grid.page.d.ellipse((x-radius, y-radius, x+radius, y+radius), outline=color, width=width)


def plot(a, r, output_name):
    p = Page(2420, 2580)
    c, ex = r['cells'], r['example']
    h, m, v, ob, s, ok = [a[k] for k in ('h', 'me', 'v', 'ob', 's', 'ok')]
    xy, root = a['xy'], a['root_m']
    px, py = ex['map_xy_m']
    p.label(74, 67, 'Scout  |  实测高程与八方向可通过性评分', 56, INK, 'Bold')
    p.label(2345, 67, f"{'真实回放' if r['source']['frame']==20 else 'registered'}   /   第 {r['source']['frame']} 帧" , 39, ACCENT, 'Bold', 'rm')
    p.label(76, 140, f"{r['source']['bag']}    ·    map 坐标系    ·    241 × 241 格    ·    分辨率 0.04 m    ·    向右 +x，向上 +y", 30, MUTED)
    p.rule(75, 186, 2345)
    p.label(105, 239, '直测支撑高程', 39, INK, 'Bold')
    p.label(828, 239, '相对首帧车底原点  /  m', 26, MUTED, anchor='rm')
    p.label(950, 239, '观测与评分状态', 39, INK, 'Bold')
    p.label(1673, 239, '互斥分类  /  格', 26, MUTED, anchor='rm')
    height = np.full((*m.shape, 3), rgb(UNKNOWN), dtype=np.uint8)
    height[m] = paint(np.interp(h[m], BREAKS, np.linspace(0., 1., len(BREAKS))), ELEV)
    classes = np.full_like(height, rgb(UNKNOWN))
    classes[m & ~v], classes[ok], classes[ob] = rgb(NO_SCORE), rgb(SUPPORTED), rgb(REJECTED)
    for x, layer in ((105, height), (950, classes)):
        g = Map(p, layer, xy, x, 303, 3)
        g.axes(2, 25)
        g.car(root, 20)
        mark(g, (px, py))
    p.label(1762, 238, '全窗统计', 38, INK, 'Bold')
    p.label(2343, 238, f"{c['total']:,} 格", 31, MUTED, 'Medium', 'rm')
    for n, (name, value, color) in enumerate([
            ('直测且有有效评分', c['valid_score_on_direct'], SUPPORTED),
            ('直测但无有效评分', c['direct_without_score'], NO_SCORE),
            ('障碍或质量拒绝', c['obstacle_or_rejected'], REJECTED),
            ('高程缺测', c['missing_elevation'], UNKNOWN)]):
        y = 325 + 65*n
        p.key(1763, y, color, name, 29)
        p.label(2343, y, f'{value:,}', 32, INK, 'Bold', 'rm')
    p.rule(1762, 571, 2344)
    p.label(1762, 620, f"直测支撑合计   {c['direct_ground']:,} 格", 32, INK, 'Bold')
    p.label(1762, 680, f"其中 {c['valid_score_on_direct']/c['direct_ground']:.1%} 具备有效的八向评分。", 28, MUTED)
    p.label(1762, 732, '高程图仅显示直测支撑，灰底为其余格。', 27, MUTED)
    p.label(1762, 787, f"蓝色箭头为车头，航向 {degrees(root[2]):.1f}°。", 27, TRACK, 'Medium')
    p.rule(1762, 839, 2344)
    p.label(1762, 891, '同格的方向差异', 34, INK, 'Bold')
    p.label(1762, 954, f"{r['variation']['mixed']:,} 格在不同方向上同时出现", 29, ACCENT, 'Bold')
    p.label(1762, 1008, '低于 0.50 和不低于 0.50 的评分。', 29, ACCENT, 'Bold')
    p.label(1762, 1065, '该比较不代表整车可安全通过。', 27, MUTED)
    p.label(107, 1141, '高程 / m', 27, MUTED, 'Medium')
    colorbar(p, 263, 1124, 520, ELEV, ['−0.15', '0', '0.15', '0.30', '0.45', '1.70'])
    p.label(950, 1131, '圆圈标出八向评分极差最大的有效格', 29, INK, 'Medium')
    p.label(950, 1175, f'样例位置  ({px:.2f}, {py:.2f}) m     ·     极差 {ex["range"]:.4f}', 27, MUTED)
    p.label(1762, 1145, '高程色标按标注值分段线性变化。', 26, MUTED)
    p.rule(75, 1222, 2345)
    p.label(76, 1282, 'HT 八方向评分', 40, INK, 'Bold')
    p.label(409, 1285, '从 +x 起逆时针每 45° 一个方向', 28, MUTED)
    p.label(1138, 1285, '统一色标  /  无量纲', 27, MUTED, 'Medium')
    colorbar(p, 1420, 1261, 565, SCORE, ['0', '0.25', '0.50', '0.75', '1'])
    p.key(2060, 1286, UNKNOWN, '无有效直测评分', 27)
    ii, jj = np.indices(m.shape)
    # Test the final RGB pixels separately from Map.pt and its native-to-display transform.
    # Exclude the map border and the example ring. Check the exact example cell as well.
    ei, ej = ex['ij']
    interior = (ii > 0) & (ii < 240) & (jj > 0) & (jj < 240)
    tested = interior & ((ii-ei)**2+(jj-ej)**2 > 10**2)
    tested[ei, ej] = True
    for k, score in enumerate(ex['scores_s0_to_s7']):
        x, y = 104 + (k % 4)*585, 1408 + (k // 4)*580
        theta = radians(45*k)
        cx, cy = x+21, y-43
        dx, dy = round(22*cos(theta)), -round(22*sin(theta))
        p.arrow((cx-dx, cy-dy), (cx+dx, cy+dy), ACCENT, width=6, head=17)
        p.label(x+61, cy, f's{k}   {45*k}°', 33, INK, 'Bold')
        p.label(x+482, cy, f'样例  {score:.4f}', 28, INK, 'Medium', 'rm')
        raw = np.full_like(height, rgb(UNKNOWN))
        raw[ok] = paint(s[k, ok], SCORE)
        panel = Map(p, raw, xy, x, y, 2)
        mark(panel, (px, py))
        raster = np.asarray(p.im.crop((x, y, x+482, y+482)))
        pixels = raster[2*jj+1, 2*(240-ii)+1]
        require(np.array_equal(pixels[tested], raw[tested]), 'HT pixels or orientation changed')
        require(np.all(pixels[tested & ~ok] == rgb(UNKNOWN)), 'invalid score shown as data')
        for tick in range(-10,11,2):
            if not panel.x0+.2 < tick < panel.x1-.2:
                continue
            tx, ty = panel.pt((tick, panel.y0))
            p.d.line((tx, ty, tx, ty+7), fill=MUTED, width=2)
            p.label(tx, ty+23, str(tick), 22, MUTED, anchor='mm')
        for tick in range(-10,11,2):
            if not panel.y0+.2 < tick < panel.y1-.2:
                continue
            tx, ty = panel.pt((panel.x0, tick))
            p.d.line((tx-7, ty, tx, ty), fill=MUTED, width=2)
            p.label(tx-13, ty, str(tick), 22, MUTED, anchor='rm')
    p.rule(75, 2518, 2345)
    p.label(75, 2547, '各图共用世界坐标与窗口，横轴 x、纵轴 y，单位 m。仅显示直测且网络支持有效的评分。', 25, MUTED)
    p.label(2345, 2547, '离线数据图  ·  非 RViz 截图  ·  未验证闭环', 26, INK, 'Medium', 'rm')
    r['raster_check'] = {'channels': 8, 'direct_valid_per_channel': int((tested & ok).sum()),
                         'masked_per_channel': int((tested & ~ok).sum()),
                         'example_center_included': True,
                         'exclusions': 'outer cell boundary and 10-cell radius around ring, except center'}
    p.save(output_name)


def export(frame, name):
    a, result = verify(frame)
    plot(a, result, name)
    result['png_sha256'] = sha(OUT/(name+'.png'))
    (OUT/(name+'.json')).write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2)+'\n')
    print(json.dumps(result['cells'], ensure_ascii=False))


if __name__ == '__main__':
    export(20,'perception_0020')
    if (OUT/'registered.jsonl').is_file():
        export(35,'registered_ht_0035')
