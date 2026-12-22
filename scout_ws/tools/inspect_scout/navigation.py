"""Map and verified action traces from the real 16:40:20 replay. Run plan.py first."""
from math import hypot, cos, sin, pi, atan2, dist
from pathlib import Path
import json
import numpy as np
from draw import (Page, Map, sample, require, rgb, OUT, DATA, S, INK, MUTED, ACCENT, UNKNOWN,
                  OB, UNSCORED, FAR, NEAR, TRACK, PATH, REVERSE, HUB, GOAL)

# See the two terms in Roadmap.refresh and the conservative extra clearance of 10 cm.
R = hypot(.485,.37)+S/2**.5+.100001
HEADS = tuple(atan2(y,x) for x,y in ((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
                (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1)))
def data(mode, frame):
    rows=[]
    with (OUT/f'{mode}.jsonl').open() as f:
        for l in f:
            row=json.loads(l)
            require(row['mode']==mode and row['frame']<=frame, 'wrong sequence')
            rows.append(row)
            if row['frame']==frame:
                break
    require(row['frame']==frame,'missing navigation frame')
    a,hist,meta=(sample(frame,folder=DATA/'registered',log=DATA/'registered.jsonl') if mode=='registered' else sample(frame))
    require(row['bag']==meta['bag'] and row['file_sha256']==a['sha256'] and
            row['stamp_ns']==int(a['ns']) and np.array_equal(row['measured_pose'][:3],a['root_m']), 'wrong map')
    for r in rows:
        h=hist[r['frame']-1]
        require(h['ns']==r['stamp_ns'] and h['root_m']==r['measured_pose'][:3], 'history mismatch')
    visited=np.rint(np.array([v['measured_pose'][:2] for v in rows])/S).astype(int)
    far=lambda xy: np.min(np.hypot(*(visited-xy).T))*S>R
    require(sorted(xy for xy,_,_ in row['sites'] if far(xy))==sorted(row['unvisited']), 'unvisited mismatch')
    require(not row['prior_cells'] and not row['prior_checks'], 'prior unexpected')
    if row['ok']:
        require(row['route_audit']['ok'] and len(row['word'])+1==len(row['path']) and
                len(row['arcs'])==row['good_arcs'] and
                abs(sum(dist(i[:2],j[:2]) for i,j in zip(row['path'],row['path'][1:]))-row['path_m'])<5.1e-6,'path mismatch')
    else:
        require(not row['path'] and not row['word'] and not row['waypoints'],'stale path')
    return a,hist,row,visited

def shade(a,visited):
    # Apply the roadmap's *distance test* to the current observation for visual context.
    # These pixels are not additional planner hubs or driving certificates.
    i,j=np.ogrid[:241,:241]
    x,y=np.rint(a['xy'][:2]/S).astype(int)
    near=np.zeros((241,241),bool)
    for vx,vy in visited:
        near |= (x+120-i-vx)**2+(y+120-j-vy)**2 <= (R/S)**2
    z=np.full((241,241,3),rgb(UNKNOWN),dtype='uint8')
    z[a['me']]=rgb(UNSCORED)
    z[a['ob']]=rgb(OB)
    z[a['ok']&near]=rgb(NEAR)
    z[a['ok']&~near]=rgb(FAR)
    return z

def window(xy,center,n):
    return (round((center[0]-xy[0])/S)+120-n//2,round((xy[1]-center[1])/S)+120-n//2,n)

def hubs(view,row,detail):
    p=view.page
    for xy,heads,_ in row['sites']:
        loc=np.array(xy)*S
        if not view.inside(loc,.065):
            continue
        x,y=view.pt(loc)
        if detail:
            for h in heads:
                t=HEADS[h]
                p.d.line((x,y,x+19*cos(t),y-19*sin(t)),fill=HUB,width=3)
        if xy in row['unvisited']:
            p.dot((x,y),8 if detail else 6,'white',HUB,3)
        else:
            p.dot((x,y),8 if detail else 6,HUB,'white',2)

def history(view, hist):
    pts=[h['root_m'] for h in hist if view.inside(h['root_m'])]
    if len(pts)>1:
        view.trace(pts,'white',12)
        view.trace(pts,TRACK,7)
    if view.inside(hist[0]['root_m']):
        view.page.dot(view.pt(hist[0]['root_m']),8,TRACK)

def note(view,loc,dx,dy,text,color):
    p=view.page
    x,y=view.pt(loc)
    x2,y2=x+dx,y+dy
    p.d.line((x,y,x2,y2),fill=color,width=2)
    from draw import font
    side='lm' if dx>0 else 'rm'
    xp=x2+(9 if dx>0 else -9)
    box=p.d.textbbox((xp,y2),text,font=font(23,'Medium'),anchor=side)
    p.d.rounded_rectangle((box[0]-6,box[1]-5,box[2]+6,box[3]+5),radius=4,fill='white')
    p.label(xp,y2,text,23,color,'Medium',side)

def path(view,row,detail):
    p=view.page
    route=row['path']
    width=10 if detail else 6
    view.trace(route,'white',width+6)
    for action in ['F','R']:
        color=PATH if action=='F' else REVERSE
        for u,v,c in zip(route,route[1:],row['word']):
            if c==action:
                view.trace([u,v],color,width)
    if detail:
        # A motion arrow follows translation, never just the vehicle's yaw.
        for start,stop in [(10,15),(33,35),(41,43),(50,54)]:
            u,v=route[start],route[stop]
            if dist(u[:2],v[:2])>.02:
                p.arrow(view.pt(u),view.pt(v),REVERSE if 'R' in row['word'][start:stop] else PATH,5,20)
        for q in row['waypoints'][:-1]:
            p.dot(view.pt(q),9,'white',PATH,4)
        note(view,row['target'],-74,-46,'目标  (0.08, 4.36) m',GOAL)
        note(view,row['waypoints'][1],85,-20,'中间枢纽',INK)
        note(view,row['measured_pose'],72,-26,'实测起姿',TRACK)
        note(view,row['waypoints'][0],78,38,'倒车接入',REVERSE)
    view.car(row['measured_pose'],17 if detail else 14)
    p.dot(view.pt(row['target']),12 if detail else 10,GOAL,'white',3)

def heading(p,title,sub):
    p.label(70,56,title,47,INK,'Bold')
    p.label(1980,56,'SCOUT   /   XYθ',29,ACCENT,'Bold','rm')
    p.label(72,124,sub,27,MUTED)
    p.rule(72,163,1980)

def navigation(mode):
    a,hist,r,visited=data(mode,48)
    require(r['ok'] and r['connectors']==['primitives','hybrid'] and
            np.allclose(r['target'],[.08,4.36,pi/2]) and len(r['path'])==60,'source changed, review figure')
    require(all(len(arc)>0 for arc in r['arcs']) and r['good_arcs']==2 and
            np.allclose(r['arcs'][0]+r['arcs'][1][1:],r['path'][len(r['ingress']):]), 'edges not on route')
    seq=mode=='sequence'
    p=Page(2050,1480)
    title='第 48 帧  |  顺序回放首次找到路径' if seq else '第 48 帧  |  单张地图上的独立规划'
    how='按序输入 13 张地图，首次选中目标' if seq else '只输入第 48 帧，轨迹仅供对照'
    heading(p,title,f'真实 rosbag  ·  2026-09-01 16:40:20  /  {how}  /  无起点先验  /  离线数据图，未执行路径')
    p.label(94,210,'局部观测与任务路网',31,INK,'Bold')
    p.label(1058,210,f"{r['site_count']} 个枢纽  ·  {r['unvisited_sites']} 个已扫未驶  ·  {r['poses']} 个候选姿态",24,MUTED,'Regular','rm')
    p.label(1135,210,'规划动作放大图',31,INK,'Bold')
    p.label(1989,210,f"{r['path_m']:.3f} m  ·  {len(r['path'])} 个姿态  ·  2 条核准边",24,MUTED,'Regular','rm')
    z=shade(a,visited)
    whole=Map(p,z,a['xy'],95,259,4)
    close=Map(p,z,a['xy'],1135,259,14,window(a['xy'],(.20,3.52),61))
    for v,detail in [(whole,False),(close,True)]:
        v.axes(.5 if detail else 2)
        history(v,hist)
        hubs(v,r,detail)
        path(v,r,detail)
    rect=whole.pt((close.x0,close.y1))+whole.pt((close.x1,close.y0))
    p.d.rectangle(rect,outline=INK,width=2)
    p.label(1140,1212,'首段采用运动基元，第二段采用 Hybrid A*。',26,INK,'Medium')
    p.label(1140,1257,'蓝线为回放位姿，彩色规划线未被车辆执行。',24,MUTED)
    p.rule(72,1310,1980)
    for x,c,t in [(75,FAR,'有效评分 · 远离车心'),(333,NEAR,'有效评分 · 车心附近'),(603,UNSCORED,'直测未评分'),(787,OB,'障碍或质量拒绝'),(1007,UNKNOWN,'缺测')]:
        p.key(x,1354,c,t,23)
    for x,c,t in [(1142,TRACK,'实测轨迹'),(1315,PATH,'规划前进'),(1485,REVERSE,'规划倒车')]:
        p.d.line((x,1354,x+39,1354),fill=c,width=8)
        p.label(x+50,1354,t,23,MUTED)
    p.dot((1670,1354),9,'white',HUB)
    p.label(1689,1354,'未驶枢纽',23,MUTED)
    p.dot((1835,1354),9,HUB,'white')
    p.label(1854,1354,'近车枢纽',23,MUTED)
    sample_label='已输入的 13 个车心格' if seq else '当前这 1 个车心格'
    p.label(75,1406,f'未驶判据仅按距离筛选。格心距{sample_label}均超过 {R:.3f} m，深浅青色沿用同一判据。放大图短线表示枢纽允许的车头方向。',23,MUTED)
    p.label(75,1450,f"map 坐标系  ·  +x 向右，+y 向上  ·  0.04 m/格  ·  当前窗口直测 {int(a['me'].sum()):,} 格，八向有效 {int(a['ok'].sum()):,} 格  ·  点云时间 {int(a['ns'])} ns  ·  非 RViz 截图或闭环验证",22,MUTED)
    p.save(mode+'_0048')

if __name__=='__main__':
    navigation('sequence')
    navigation('single')
