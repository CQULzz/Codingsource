"""Audit and draw the dense replay without importing a sensor, planner or inference backend."""
from collections import Counter
from math import cos,sin,atan2,pi,dist,degrees
from itertools import groupby
import json
import numpy as np
from draw import (Page,Map,require,sha,rgb,OUT,DATA,S,INK,MUTED,ACCENT,UNKNOWN,OB,UNSCORED,
                  FAR,NEAR,TRACK,PATH,REVERSE,HUB,GOAL)
from navigation import data,shade,hubs,history,note,heading,window,R

HARD='#773851'
REJECT='#CF9292'
LATCH='#AC6303'
ALT='#217680'
STATUS={'unsafe_ingress':('接入未通过','#8495A1'), 'no_verified_hub':('未找到可达枢纽','#50708E'),
        'verified':('路径通过核验','#007866'), 'hybrid_budget':('搜索预算耗尽','#B94A14'),
        'unsupported_pose':('起止姿态缺乏支撑','#995977')}

def load(frame):
    a,h,r,visited=data('registered',frame)
    require(r['version']==frame and len(visited)==frame,'unexpected subsampling')
    for k,parent in [('hard','ob'),('fresh','me')]:
        require(int(a[k].sum())==r[k]==h[-1][k] and not (a[k]&~a[parent]).any(), 'wrong registered mask')
    z=shade(a,visited)
    z[a['ob']]=rgb(REJECT)
    z[a['hard']]=rgb(HARD)
    if r['veto_on_me']:
        ix,iy=(120+np.rint(a['xy'][:2]/S).astype(int)-np.array(r['veto_on_me'])).T
        require(a['me'][ix,iy].all(),'archived veto outside current support')
        z[ix,iy]=rgb(LATCH)
    if r['ok']:
        # Match every used directed edge by actual checked state sequence and action type.
        used=[]
        off=len(r['ingress'])
        for method in r['connectors']:
            good=[i for i,(arc,word,kind) in enumerate(zip(r['arcs'],r['arc_words'],r['arc_methods']))
                  if kind==method and word==r['word'][off:off+len(word)] and
                  len(arc)==len(r['path'][off:off+len(arc)]) and
                  np.allclose(arc,r['path'][off:off+len(arc)],rtol=0,atol=1e-8)]
            require(len(good)==1,'cannot associate route and directed edges')
            used.extend(good)
            off+=len(r['arc_words'][good[0]])
        require(off==len(r['word']), 'route coverage')
        r['used']=used
    return a,h,r,z

def route(v,r,detail=False):
    p=v.page
    pts=r['path']
    for i,arc in enumerate(r['arcs']):
        if i not in r['used'] and all(v.inside(q) for q in arc):
            v.trace(arc,'white',7)
            v.trace(arc,ALT,4)
    width=10 if detail else 7
    v.trace(pts,'white',width+6)
    # Preserve chronological overprinting at self-intersections. No segment for in-place yaw.
    for a,b,c in zip(pts,pts[1:],r['word']):
        if c in 'FR':
            v.trace([a,b],PATH if c=='F' else REVERSE,width)
    if detail:
        for c,group in groupby(enumerate(r['word']),key=lambda t:t[1]):
            indexes=[i for i,x in group]
            if c not in 'FR':
                continue
            p0,p1=map(v.pt,[pts[indexes[0]],pts[indexes[-1]+1]])
            length=dist(p0,p1)
            if length<32:
                continue
            dx,dy=np.subtract(p1,p0)/length
            mid=np.mean([p0,p1],axis=0)
            q0=mid-np.array([dx,dy])*10
            q1=mid+np.array([dx,dy])*10
            p.arrow(tuple(q0),tuple(q1),PATH if c=='F' else REVERSE,5,20)
        for q in r['waypoints'][:-1]:
            p.dot(v.pt(q),8,'white',INK,3)
    v.car(r['measured_pose'],16 if detail else 13)
    x,y=v.pt(r['target'])
    yaw=r['target'][2]
    p.arrow((x,y),(x+31*cos(yaw),y-31*sin(yaw)),GOAL,5,14)
    p.dot((x,y),12 if detail else 10,GOAL,'white',3)

def leg(p,y):
    for x,c,t in [(75,FAR,'远离轨迹的有效评分格'),(395,NEAR,'轨迹附近的有效评分格'),(727,UNSCORED,'直测未评分'),
                  (938,UNKNOWN,'缺测'),(1070,HARD,'硬障碍判定'),(1275,REJECT,'质量拒绝'),(1451,LATCH,'直测但仍被历史证据否决')]:
        p.key(x,y,c,t,24)
    for x,c,t in [(75,TRACK,'实测轨迹'),(270,PATH,'规划前进'),(466,REVERSE,'规划倒车')]:
        p.d.line((x,y+55,x+40,y+55),fill=c,width=8)
        p.label(x+54,y+55,t,24,MUTED)
    for x,c,t in [(675,'white','已扫未驶枢纽'),(932,HUB,'近车枢纽'),(1120,GOAL,'目标与终向')]:
        p.dot((x,y+55),10,c,HUB if c=='white' else 'white',3)
        p.label(x+22,y+55,t,24,MUTED)
    p.label(1355,y+55,'青色深浅与未驶枢纽使用同一距离判据',23,MUTED)

def overview(frame):
    a,h,r,z=load(frame)
    require(r['ok'] and r['locked_at']==35 and np.allclose(r['target'][:2],(1.92,1.92)),'inspect changed run')
    p=Page(2050,1535)
    first=(frame==35)
    title='第 35 帧  |  首次规划到已扫未驶枢纽' if first else '第 55 帧  |  从新位姿重新规划到固定目标'
    heading(p,title,f'真实 rosbag  ·  2026-09-01 16:40:20  /  registered 逐帧输入 1–{frame}  /  无起点先验  /  固定轨迹离线规划，未执行路径')
    p.label(95,210,'当前观测与任务路网',31,INK,'Bold')
    p.label(1058,210,f"{r['site_count']} 个枢纽  ·  {r['unvisited_sites']} 个已扫未驶  ·  {r['poses']} 个候选姿态",24,MUTED,'Regular','rm')
    p.label(1135,210,'规划动作放大图',31,INK,'Bold')
    p.label(1989,210,f"{r['path_m']:.3f} m  ·  {len(r['path'])} 个姿态  ·  采用 {len(r['used'])} 条有向边",24,MUTED,'Regular','rm')
    whole=Map(p,z,a['xy'],95,259,4)
    center,n,scale=((1.12,1.60),61,14) if first else ((1.16,3.16),85,10)
    close=Map(p,z,a['xy'],1135,259,scale,window(a['xy'],center,n))
    for v,detail in [(whole,False),(close,True)]:
        v.axes(.5 if detail else 2)
        history(v,h)
        hubs(v,r,detail)
        route(v,r,detail)
    p.d.rectangle(whole.pt((close.x0,close.y1))+whole.pt((close.x1,close.y0)),outline=INK,width=2)
    if first:
        note(close,r['target'],-43,-98,'目标  (1.92, 1.92) m',GOAL)
        note(close,r['waypoints'][1],-43,-93,'中间枢纽',INK)
        note(close,r['measured_pose'],32,-98,'实测起姿',TRACK)
        note(close,r['waypoints'][0],77,74,'倒车接入',REVERSE)
        caption='第一条边由运动基元连接，第二条边由 Hybrid A* 连接。'
        detail_line='目标朝向 26.6°。放大图中，短线表示枢纽允许的车头方向。'
    else:
        note(close,r['target'],-65,-55,'目标  (1.92, 1.92) m',GOAL)
        note(close,r['measured_pose'],58,78,'实测起姿',TRACK)
        caption=f"核准 {r['good_arcs']} 条边，选用 4 条。细青线表示其余已核准连接。"
        detail_line='前三条边由运动基元连接，末条由 Hybrid A* 调整到达姿态。'
    p.label(1138,1211,caption,25,INK,'Medium')
    p.label(1138,1259,detail_line,23,MUTED)
    p.rule(72,1310,1980)
    leg(p,1354)
    p.label(75,1460,f"未驶按格心距全部已输入车心格超过 {R:.3f} m 判定。当前窗口直测 {int(a['me'].sum()):,} 格，其中八向有效 {int(a['ok'].sum()):,} 格。历史否决覆盖当前直测 {len(r['veto_on_me']):,} 格。",23,MUTED)
    p.label(75,1504,f"map 坐标系  ·  +x 向右，+y 向上  ·  0.04 m/格  ·  点云时间 {r['stamp_ns']} ns  ·  蓝线为已记录位姿，规划线未执行  ·  非 RViz 截图或闭环验证",22,MUTED)
    p.save(f'registered_{frame:04d}')

if __name__=='__main__':
    overview(35)
    overview(55)
