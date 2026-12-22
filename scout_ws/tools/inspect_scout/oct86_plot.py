"""Static October real-recording replay, on original projected odometry and lock-step source maps."""
import json,sys
from math import cos,sin,dist
from collections import Counter
from draw import OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from oct86_run import run,write,digest,CELL,GOAL

FC=['#B8C5CF','#E1F1EA','#CA3446','#CD8639','#5A4359']
WHEAT='#BCE0CD'
S=.04


def overlay(p,xy,pose,color):
    u,v,t=pose
    p.dot(xy(u,v),9,color)
    p.arrow(xy(u+.035*cos(t),v+.035*sin(t)),xy(u+.21*cos(t),v+.21*sin(t)),color,4,13)


def grid(p,f,x,y,zoom):
    a=f['audit'];l,r,b,t=a['bounds_cells'];source=a['rows']
    if zoom:
        l0,r0,b0,t0=8,40,-88,-56;w=12
    else:l0,r0,b0,t0=l,r,b,t;w=7
    width=(r0-l0+1)*w;height=(t0-b0+1)*w
    xb=(S*(l0-.5),S*(r0+.5));yb=(S*(b0-.5),S*(t0+.5))
    xy,box,scale=equal_xy_transform(xb,yb,x,y,width,height)
    pts=[GOAL[:2],[S*CELL[0],S*CELL[1]]]+([] if zoom else [q[:2] for q in f['path']]+[f['pose'][:2]])
    test=check_xy_fit(pts,xb,yb,box,xy,12)
    goal=set(map(tuple,a.get('goal_cells',[])))
    for i in range(l0,r0+1):
        for j in range(b0,t0+1):
            cell=int(source[t-j][i-l]);c=FC[cell]
            if zoom and cell==1 and (i,j) in goal:c=WHEAT
            u=x+(i-l0)*w;v=y+(t0-j)*w
            p.d.rectangle((u,v,u+w-1,v+w-1),fill=c)
            if zoom:
                p.d.line((u,v,u+w,v),fill='#F2F7F5',width=1)
                p.d.line((u,v,u,v+w),fill='#F2F7F5',width=1)
    if zoom:
        # Outline the actual closed-cell goal stencil, including corner-touching cells.
        for i,j in goal:
            if not(l0<=i<=r0 and b0<=j<=t0):continue
            u=x+(i-l0)*w;v=y+(t0-j)*w
            for a0,b1,line in [(-1,0,(u,v,u,v+w)),(1,0,(u+w,v,u+w,v+w)),(0,-1,(u,v+w,u+w,v+w)),(0,1,(u,v,u+w,v))]:
                if (i+a0,j+b1) not in goal:p.d.line(line,fill=TEAL,width=2)
        px,py=xy(CELL[0]*S,CELL[1]*S)
        p.d.rectangle((px-6,py-6,px+6,py+6),fill=RED if f['v']==23 else WHEAT,outline=INK,width=2)
        p.d.line((px+9,py+9,px+43,py+43,px+78,py+43),fill=INK,width=3)
        p.label(px+9,py+66,'核查格',21,INK,'Medium')
        p.dot(xy(*GOAL[:2]),7,AMBER)
        xt=[.6,1,1.4];yt=[-3.4,-3,-2.6]
    else:
        xt=[-.5,0,.5,1,1.5];yt=[-3.5,-3,-2.5,-2]
        for value in xt:
            u=xy(value,0)[0];p.d.line((u,y,u,y+height),fill='#BED3CD',width=1)
        for value in yt:
            v=xy(0,value)[1];p.d.line((x,v,x+width,v),fill='#BED3CD',width=1)
        if f['path']:
            seq=[xy(*q[:2]) for q in f['path']]
            p.d.line(seq,fill='white',width=11,joint='curve')
            p.d.line(seq,fill=BLUE,width=6,joint='curve')
            for q in seq:p.dot(q,3,BLUE,BLUE,1)
        overlay(p,xy,GOAL,AMBER);overlay(p,xy,f['pose'],INK)
        if f['v']==23:
            u,v=xy(CELL[0]*S,CELL[1]*S);p.d.rectangle((u-4,v-4,u+4,v+4),fill=RED,outline=BG)
    p.d.rectangle(box,outline=FRAME,width=2)
    for q in xt:p.label(xy(q,0)[0],y+height+24,f'{q:g}'.replace('-','−'),20,MUTED,'Regular','mm')
    for q in (yt if zoom or f['v']==20 else []):p.label(x-9,xy(0,q)[1],f'{q:g}'.replace('-','−'),20,MUTED,'Regular','rm')
    return test


def draw(data):
    frames=data['frames'];test=[]
    require([q['v'] for q in frames if q['path']]==[20,21,22] and frames[22]['state']=='unsupported_pose'
            and len(frames)==358 and data['goal']==GOAL and data['raw_cdr']==2148,'display assumptions')
    p=Sheet(2160,1940)
    header(p,'十月实车回放  |  连续三帧有路径，v23 目标支撑少一格',
        '按每次激光扫描的头时间戳插值车辆位姿。v20 自动锁定目标 (0.96, −2.88) m、朝向 −26.6°。原车位姿来自记录，回放没有下发控制。',
        '无先验  ·  无执行',TEAL)
    p.label(75,247,'01   同一地图坐标下的原始路径',34,INK,'Bold')
    p.label(2085,247,'水平 x、竖直 y，单位 m    ·    黑箭头为实录车头，橙箭头为目标朝向，蓝线为当帧规划    ·    头戳相对首帧',23,MUTED,'Medium','rm')
    for j,f in enumerate(frames[19:23]):
        x=121+499*j;y=357
        p.label(x,310,'v'+str(f['v'])+('   锁定' if not j else '   撤销' if j==3 else '   通过'),28,
                RED if j==3 else BLUE,'Bold')
        p.label(x+449,310,f"+{f['t_s']:.6f} s",24,MUTED,'Medium','rm')
        test.append(grid(p,f,x,y,False))
        text=(f"{f['path_poses']} 个姿态  ·  {f['path_m']:.5f} m" if j<3 else '0 个姿态  ·  空路径、空动作串')
        p.label(x+237,811,text,25,RED if j==3 else INK,'Medium','mm')
        p.label(x+237,856,f"实录车心  ({f['pose'][0]:.3f}, {f['pose'][1]:.3f}) m",23,MUTED,'Regular','mm')
    p.rule(75,904,2085)
    p.label(75,951,'02   目标包络内，世界格 (27, −73) 失去支撑',34,INK,'Bold')
    p.label(2085,952,'格心 (1.08, −2.92) m   ·   每格 4 cm   ·   深绿为目标包络内的实测支撑   ·   橙点为目标车心',23,MUTED,'Medium','rm')
    for j,f in enumerate(frames[21:23]):
        x=128+478*j
        p.label(x+202,1018,['v22   513 / 513 格支撑','v23   512 / 513 格支撑'][j],27,TEAL if not j else RED,'Bold','mm')
        test.append(grid(p,f,x,1060,True))
    p.label(1080,1022,'复核一   固定 v22 的旧路径，只换 v23 地图',28,BLUE,'Bold')
    p.label(1080,1076,'旧扫体的 1,364 格中，只有框出的 1 格被当帧质量检查否决。',24,INK)
    p.label(1080,1125,'该格无硬障标记，八方向均缺分。旧路径的方向检查未读该格。',24,INK)
    p.label(1080,1174,'36 个方向检查全部通过，最小分值余量 0.24563。',24,INK)
    p.rule(1080,1220,2085)
    p.label(1080,1270,'复核二   v23 采用当帧实姿，搜索前检查起终姿',28,RED,'Bold')
    p.label(1080,1324,'实录车心移动 0.12925 m。实姿 489 格和接入根 475 格都有支撑。',24,INK)
    p.label(1080,1373,'目标姿态缺少同一格支撑，状态为 unsupported_pose，撤销 1 条边。',24,INK)
    p.label(1080,1422,'A* 出队与 Hybrid 调用均为 0。未执行，无法据此判定碰撞。',24,INK)
    p.label(1080,1471,'浅绿为其他实测支撑，灰色为未知，红色为当帧否决。',23,MUTED)
    p.rule(75,1531,2085)
    p.label(75,1582,'03   全部 358 帧只有 v20–22 通过，v23 后没有再次发布有效路径',32,INK,'Bold')
    p.label(2085,1582,'头戳跨度 35.698 s  ·  同戳确认 358 / 358',23,MUTED,'Medium','rm')
    colors={'unsafe_ingress':AMBER,'unsupported_pose':'#718394','no_verified_hub':PURPLE,'verified':TEAL,'hybrid_budget':RED}
    for j,f in enumerate(frames):
        x=75+round(2010*j/358);u=75+round(2010*(j+1)/358)
        p.d.rectangle((x,1633,u-1,1670),fill=colors[f['state']])
    for x,s,k in zip((75,458,875,1295,1700),('接入未通过','姿态无支撑','无核验枢纽','路径通过','Hybrid 预算截停'),colors):
        p.key(x,1718,colors[k],f"{s}  {data['states'][k]} 帧",24)
    p.label(75,1779,'每帧等宽，按 v1 至 v358 排列。原扫描间隔中位 100.13 ms，放行至确认中位 537.76 ms，P95 为 686.52 ms。逐帧等待确认，未按采集速度处理。',24,INK)
    p.label(75,1831,'放行从主机开始处理本帧计时，扣除输入读取、配速和等待上一帧归档。位姿按头戳插值，未逐点去畸变。原始运动轨迹不受回放规划影响。',23,MUTED)
    p.label(75,1886,'来源   2026-10-28 实车记录  ·  oct86.dnbiagm2  ·  2,148 份原始 CDR  ·  静态离线核验图  ·  无车辆闭环或到达证据',23,MUTED)
    p.save('oct86_replay')
    write(OUT/'oct86_layout.json',dict(checks=test,text_boxes=len(p.labels),size=p.im.size,
        json_sha256=digest(OUT/'oct86_replay.json'),png_sha256=digest(OUT/'oct86_replay.png')))


if __name__=='__main__':
    if '--recheck' in sys.argv:run()
    draw(json.loads((OUT/'oct86_replay.json').read_bytes()))
