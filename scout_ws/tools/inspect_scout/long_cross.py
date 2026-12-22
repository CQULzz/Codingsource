"""Geometry and support audit for the recorded Indoor run. No simulation or inference.
From scout_ws: OPENBLAS_NUM_THREADS=1 python3 -B tools/inspect_scout/long_cross.py
"""
from collections import Counter
from itertools import groupby
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from draw import WS, OUT, Page, INK, MUTED, ACCENT, TRACK, S, require, sha

ROOT = WS/'evidence/sim/indoor_explorelongrvizcmu01'
NAME = 'long_cross'
PHYSICAL, NAV = (.465, .350), (.485, .370)
FRAMES = (182, 183, 201)
PRIOR, BODY, NAVY, PALE = '#6946A6', '#142E45', '#01756F', '#F2F5F6'
INSIDE, STRADDLE, BEYOND = '#B5A8E1', '#F1AC41', '#ADDFD1'
EPS = 1.e-9


def point(t):
    return t['x'], t['y'], t['yaw']


def rectangle(pose, half):
    x,y,yaw = pose
    c,s = math.cos(yaw), math.sin(yaw)
    a,b = half
    def world(u,v):
        return x+u*c-v*s, y+u*s+v*c
    corners = [world(u,v) for u,v in [(-a,-b), (a,-b), (a,b), (-a,b)]]
    # Project the origin onto this *filled* rectangle. The nearest point
    # can be in an edge interior, so testing just corners gives wrong exits.
    nearest = world(max(-a, min(a, -x*c-y*s)), max(-b, min(b, x*s-y*c)))
    return dict(nearest_m=math.hypot(*nearest), nearest_xy_m=nearest,
                farthest_m=max(math.hypot(*q) for q in corners), corners_xy_m=corners)


def compute(current, previous, *, return_sweep_indices=False):
    x,y,h = point(previous)
    dx,dy,end = point(current)
    d,w = current['signed_m'], current['turn_rad']
    require(not (d and w) and math.hypot(dx-x-d*math.cos(h),dy-y-d*math.sin(h)) < 1.e-8
            and abs(math.remainder(end-h-w,math.tau)) < 1.e-8, 'unexpected motion')
    # Independent rectangle/cell SAT over world coordinates. The reachable
    # neighborhood per 0.1 s is bounded by the half diagonal plus 0.10 m.
    require(abs(d) <= .100001 and abs(w) <= math.pi/20+1.e-6, 'step limit')
    i,j = np.indices((43,43))
    i += round(x/S)-21
    j += round(y/S)-21
    a,b = NAV
    def raster(px,py,theta,aa=a,bb=b):
        u,v = math.cos(theta), math.sin(theta)
        X,Y = i*S-px, j*S-py
        q = S/2
        r = q*(abs(u)+abs(v))+1.e-12
        return ((abs(X) <= aa*abs(u)+bb*abs(v)+q+1.e-12)
                & (abs(Y) <= aa*abs(v)+bb*abs(u)+q+1.e-12)
                & (abs(u*X+v*Y) <= aa+r) & (abs(u*Y-v*X) <= bb+r))
    now = raster(dx,dy,end)
    sweep = raster(x,y,h) | now
    if abs(w) > 1.e-12:
        # Same conservative angular padding as scout_navigation/motion.py::geometry.
        n = max(12, math.ceil(abs(w)/(math.atan2(1,2)/12)-1.e-12))
        pad = 2*math.hypot(a,b)*math.sin(abs(w/n)/4)+1.e-12
        for k in range(n):
            sweep |= raster(x,y,h+(k+.5)*w/n,a+pad,b+pad)
    elif abs(d) > 1.e-12:
        sweep |= raster((x+dx)/2,(y+dy)/2,h,a+abs(d)/2,b)
    if return_sweep_indices:
        return i[sweep], j[sweep]
    # Work in integer cm. Prior eligibility requires every corner in the disk.
    eligible = (4*abs(i)+2)**2+(4*abs(j)+2)**2 <= 300**2
    touch = np.maximum(0,4*abs(i)-2)**2+np.maximum(0,4*abs(j)-2)**2 <= 300**2
    def counts(mask):
        return dict(total=int(mask.sum()), fully_inside=int((mask & eligible).sum()),
                    straddling=int((mask & touch & ~eligible).sum()), outside=int((mask & ~touch).sum()))
    cells = [(int(u),int(v),int(code)) for u,v,code in
             zip(i[now],j[now],np.where(eligible,0,np.where(touch,1,2))[now])]
    return counts(now), counts(sweep), cells


def intervals(records, predicate):
    out = []
    for good, group in groupby(records, key=predicate):
        if good:
            f = [v['frame'] for v in group]
            out.append([f[0],f[-1]])
    return out


def read():
    tr = [json.loads(s) for s in (ROOT/'trajectory.jsonl').read_text().splitlines()]
    nav = {}
    for line in (ROOT/'audit.jsonl').read_text().splitlines():
        r = json.loads(line)
        if r['topic'] == 'navigation_status':
            z = r['result']
            require(z['stamp_ns'] not in nav, 'duplicate nav')
            nav[z['stamp_ns']] = z
    external = json.loads((ROOT/'sweep.json').read_text())
    require(external['trajectory_sha256'] == sha(ROOT/'trajectory.jsonl')
            and external['poses'] == len(tr) and len(nav)+1 == len(tr) == 390, 'changed source')
    require(point(tr[0]) == (0.,0.,0.), 'prior origin changed')
    records, plots = [], {}
    for f,t in enumerate(tr,1):
        ns = t['stamp_ns']
        require(ns == f*100_000_000 and np.allclose(t['odom_xyyaw'],point(t),atol=2e-7,rtol=0),
                'entity and odometry mismatch')
        if f > 1:
            require(t['nav_ack_ns'] == t['source_plan_ns'] == tr[f-2]['stamp_ns']
                    and t['source_version'] == f-1, 'command acknowledgement mismatch')
        static, swept, squares = compute(t,tr[max(0,f-2)])
        if f in FRAMES:
            plots[f] = squares
        row = dict(frame=f, stamp_ns=ns, pose_xyyaw=point(t), radius_m=math.hypot(t['x'],t['y']),
                   previous_step_m=t['signed_m'], previous_step_rad=t['turn_rad'],
                   physical=rectangle(point(t),PHYSICAL), nav_rectangle=rectangle(point(t),NAV),
                   nav_static_cells=static, last_step_sweep_cells=swept, executed_evidence=None)
        if ns in nav:
            z = nav[ns]
            require(z['version'] == f and z['map_ns'] == z['plan_ns'] == ns
                    and np.allclose(z['measured_pose'][:3], point(t), atol=1e-7,rtol=0), 'nav timing')
            v = {k:z['executed_'+k+'_cells'] for k in
                 ('support','measured','prior','expired_prior','unsupported','hard')}
            require(swept['total'] == v['support'] == v['measured']+v['prior']+v['unsupported']
                    and v['expired_prior'] <= v['prior'] <= swept['fully_inside'], 'sweep mismatch')
            v['all_measured'] = v['measured'] == v['support'] and not any(
                v[k] for k in ('prior','expired_prior','hard','unsupported'))
            row['executed_evidence'] = v
        records.append(row)
    at = lambda k: records[k-1]
    require(all(at(f)['executed_evidence']['all_measured'] for f in FRAMES)
            and at(182)['pose_xyyaw'][:2] == at(183)['pose_xyyaw'][:2]
            and math.isclose(at(183)['previous_step_rad'],.12), 'changed pivot facts')
    criteria = {'center_outside':lambda r:r['radius_m']>3+EPS,
                'physical_outside':lambda r:r['physical']['nearest_m']>3+EPS,
                'nav_rectangle_outside':lambda r:r['nav_rectangle']['nearest_m']>3+EPS,
                'static_no_eligible':lambda r:r['nav_static_cells']['fully_inside']==0,
                'static_disjoint':lambda r:r['nav_static_cells']['outside']==r['nav_static_cells']['total'],
                'sweep_no_eligible':lambda r:r['last_step_sweep_cells']['fully_inside']==0,
                'sweep_disjoint':lambda r:r['last_step_sweep_cells']['outside']==r['last_step_sweep_cells']['total'],
                'all_measured':lambda r:bool(r['executed_evidence'] and r['executed_evidence']['all_measured'])}
    spans = {k:intervals(records,test) for k,test in criteria.items()}
    require([spans[k][0][0] for k in list(criteria)[:-1]] == [162,183,183,183,201,184,202],
            'event sequence changed')
    require(spans['all_measured'] == [[41,49],[113,389]], 'support sequence')
    detail = [at(f) for f in (141,142,143,161,162,181,182,183,184,200,201,202,389,390)]
    return detail, plots, spans


def dash_line(d, a, b, color, width, on=15, off=10):
    length = math.dist(a,b)
    if not length:
        return
    for start in range(0, math.ceil(length), on+off):
        points = [tuple(x+(y-x)*k/length for x,y in zip(a,b)) for k in (start,min(start+on,length))]
        d.line(points, fill=color, width=width)


def map_view(p, left, top, row, cells):
    x,y,h = row['pose_xyyaw']
    # A moving 1.88 m crop centered on each queried vehicle position. All axes
    # stay parallel to map. Both pivot snapshots use exactly the same crop.
    width = 752
    factor = 2
    canvas = Image.new('RGB', (width*factor,)*2, PALE)
    d = ImageDraw.Draw(canvas)
    def pt(u,v):
        return (round((width/2+(u-x)*400)*factor),round((width/2-(v-y)*400)*factor))
    bbox = (*pt(-3,3),*pt(3,-3))
    d.ellipse(bbox,fill='#E7E1F5')
    for i,j,code in cells:
        u,v = pt(i*S,j*S)
        a = 8*factor
        d.rectangle((u-a,v-a,u+a-1,v+a-1), fill=(INSIDE,STRADDLE,BEYOND)[code],outline='white',width=1)
    for t in range(0,3600,14):
        d.arc(bbox,t/10,(t+9)/10,fill=PRIOR,width=5*factor)
    for key, col in [('nav_rectangle',NAVY),('physical',BODY)]:
        pts = [pt(*q) for q in row[key]['corners_xy_m']]
        for a,b in zip(pts,pts[1:]+pts[:1]):
            if key == 'nav_rectangle':
                dash_line(d,a,b,col,4*factor,14*factor,9*factor)
            else:
                d.line((a,b),fill=col,width=5*factor)
    p.im.paste(canvas.resize((width,width),getattr(Image,'Resampling',Image).LANCZOS), (left,top))
    p.d.rectangle((left,top,left+width,top+width),outline='#92ABB5',width=2)
    def world(u,v):
        a,b = pt(u,v)
        return left+a/factor,top+b/factor
    cx,cy = world(x,y)
    tip = world(x+.34*math.cos(h),y+.34*math.sin(h))
    for color,weight,head in [('white',13,34),(TRACK,8,29)]:
        p.arrow((cx,cy),tip,color,weight,head)
    p.dot((cx,cy),11,TRACK,'white',3)
    p.dot(world(*row['physical']['nearest_xy_m']),9,BODY,'white',3)
    for k in range(math.ceil((x-.90)/.4),math.floor((x+.90)/.4)+1):
        tx,_ = world(k*.4,y)
        p.d.line((tx,top+width,tx,top+width+8),fill=MUTED,width=2)
        p.label(tx,top+width+29,f'{k*.4:.1f}',23,MUTED,anchor='mm')
    for k in range(math.ceil((y-.90)/.4),math.floor((y+.90)/.4)+1):
        _,ty = world(x,k*.4)
        p.d.line((left-8,ty,left,ty),fill=MUTED,width=2)
        p.label(left-14,ty,f'{k*.4:.1f}',23,MUTED,anchor='rm')
    p.label(left-8,top-20,'y / m',22,MUTED,'Medium','rm')
    p.label(left+width/2,top+width+65,'x / m',22,MUTED,'Medium','mm')


def plot(detail, plots):
    p = Page(2680,2350)
    p.label(78,62,'Indoor  |  原地转向让车身完全离开 3 m 先验区',54,INK,'Bold')
    p.label(2605,64,'闭环仿真记录   /   几何核验',35,ACCENT,'Bold','rm')
    p.label(80,139,'第 182 至 183 帧，车心固定在 (2.36, 2.44) m，车头逆时针转动 6.88°。车身最近点从圆内 2.37 cm 移至圆外 2.82 cm。',32,MUTED)
    p.rule(79,190,2601)
    p.d.line((80,238,150,238),fill=BODY,width=6)
    p.dot((115,238),9,BODY,'white',2)
    p.label(171,238,'仿真车身包络及最近点  0.93 × 0.70 m',28,MUTED)
    dash_line(p.d,(771,238),(865,238),NAVY,5)
    p.label(880,238,'导航矩形  0.97 × 0.74 m',28,MUTED)
    dash_line(p.d,(1334,238),(1428,238),PRIOR,5)
    p.label(1448,238,'起点 3 m 边界',28,MUTED)
    p.arrow((1772,238),(1846,238),TRACK,7,24)
    p.label(1867,238,'实测车头方向',28,MUTED)
    p.label(2601,238,'世界坐标    向右 +x，向上 +y',28,INK,'Medium','rm')
    p.label(80,305,'导航矩形触及的 4 cm 栅格',29,INK,'Medium')
    for x,c,t in [(520,INSIDE,'整格在圆内，可用先验'),(1020,STRADDLE,'格子跨界，不能用先验'),(1530,BEYOND,'整格在圆外')]:
        p.key(x,305,c,t,27)
    p.label(2600,305,'着色表示几何位置，与观测状态分开统计',27,MUTED,anchor='rm')
    p.rule(79,355,2601)
    by_frame = {r['frame']:r for r in detail}
    for left,f,title in zip((110,980,1850),FRAMES,('车身仍有部分在圆内','车身已完全在圆外','静态足迹格全部在圆外')):
        r = by_frame[f]
        p.label(left,415,f'第 {f} 帧   /   {f/10:.1f} s',35,INK,'Bold')
        p.label(left+752,415,title,30,ACCENT,'Bold','rm')
        x,y,h = r['pose_xyyaw']
        p.label(left,481,f'车心 ({x:.2f}, {y:.2f}) m',28,MUTED)
        p.label(left+752,481,f'车头朝向 {math.degrees(h):.2f}°',28,MUTED,anchor='rm')
        map_view(p,left,544,r,plots[f])
        p.label(left,1422,'距起点最近的点',32,INK,'Bold')
        p.label(left+752,1422,'相对 3 m 边界的距离',25,MUTED,anchor='rm')
        tx = lambda cm: left+334+round((cm+5)*23)
        p.d.line((tx(0),1460,tx(0),1603),fill=PRIOR,width=3)
        p.label(tx(0),1630,'边界',22,PRIOR,'Medium','mm')
        for j,(name,key,col) in enumerate([('车身包络','physical',BODY),('导航矩形','nav_rectangle',NAVY)]):
            yy = 1491+j*78
            rho = r[key]['nearest_m']
            cm = (rho-3)*100
            p.label(left,yy,name,26,col,'Medium')
            p.label(left+302,yy,f'{rho:.4f} m',26,col,'Medium','rm')
            p.d.line((tx(-5),yy,tx(8),yy),fill='#BDD0D6',width=2)
            p.d.line((tx(0),yy,tx(cm),yy),fill=col,width=6)
            p.dot((tx(cm),yy),8,col,'white',2)
            p.label(left+752,yy,f'{cm:+.2f} cm',24,col,'Bold','rm')
        p.rule(left,1675,left+752)
        static = r['nav_static_cells']
        p.label(left,1725,'当前静态足迹',31,INK,'Bold')
        p.label(left+752,1725,f"共 {static['total']} 格",29,INK,'Medium','rm')
        for off,key,c,t in [(0,'fully_inside',INSIDE,'圆内'),(242,'straddling',STRADDLE,'跨界'),(489,'outside',BEYOND,'圆外')]:
            p.key(left+off,1790,c,f"{t}  {static[key]} 格",27)
        p.rule(left,1841,left+752)
        ev,prev = r['executed_evidence'],r['last_step_sweep_cells']
        p.label(left,1893,'上一步执行扫体',31,INK,'Bold')
        p.label(left+752,1893,f"第 {f-1} → {f} 帧",26,MUTED,anchor='rm')
        p.label(left,1956,f"扫体 {prev['total']} 格，整格在圆内 {prev['fully_inside']} 格，跨界 {prev['straddling']} 格",27,MUTED)
        p.label(left,2021,f"实测支撑 {ev['measured']} / {ev['support']} 格，先验补足 {ev['prior']} 格",30,ACCENT,'Bold')
    p.rule(79,2080,2601)
    p.label(80,2135,'车心在第 162 帧已越界。第 183 帧时，静态足迹仍有 16 格跨界。第 201 帧静态足迹格与圆完全分离，上一动作的扫体还剩 1 格跨界。',30,INK,'Medium')
    p.label(80,2204,'各图以车心为中心，比例相同。格子按与导航矩形的闭集相交计算。原地转向的执行扫体包含转动过程，不能用末姿态格数代替。',27,MUTED)
    p.label(80,2261,'实测支撑来自同戳导航日志对上一步的核验，含仍有效的历史观测。格数按帧统计，不能相加作为新增覆盖面积。',27,MUTED)
    p.label(80,2315,ROOT.name+'    ·    trajectory.jsonl    /    audit.jsonl    /    sweep.json',24,MUTED)
    p.label(2602,2315,'离线几何图  ·  非 RViz 截图  ·  未重放原始 HT',25,INK,'Medium','rm')
    p.save(NAME)


def main():
    rows, plots, spans = read()
    plot(rows,plots)
    output = dict(run=ROOT.name, frames_are_one_based=True, frame='map', origin_m=[0,0],
                  radius_m=3, resolution_m=S, body_half_extents_m=PHYSICAL, nav_half_extents_m=NAV,
                  methods='Analytic closest point on filled oriented rectangle. Static occupied cells by '
                  'closed SAT intersection. Prior eligibility iff all corners in disk. Straddling cells '
                  'touch the disk but are not wholly inside. Geometry independently computed for each '
                  'recorded pose and previous motion. No inferred crossings between 0.1 s samples.',
                  evidence='389 synchronous navigation summaries. Independently recomputed conservative '
                  'sweep count matched every reported executed_support_cells. Support classes are reported '
                  'by navigation, not recovered from raw HT. Final frame lacks navigation evidence.',
                  intervals_inclusive=spans, plotted_frames=FRAMES, key_frames=rows,
                  files_sha256={name:sha(ROOT/name) for name in ('trajectory.jsonl','audit.jsonl','sweep.json')},
                  code_sha256={p.name:sha(p) for p in (Path(__file__),Path(__file__).with_name('draw.py'))},
                  png_sha256=sha(OUT/(NAME+'.png')))
    (OUT/(NAME+'.json')).write_text(json.dumps(output,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(spans)


if __name__ == '__main__':
    main()
