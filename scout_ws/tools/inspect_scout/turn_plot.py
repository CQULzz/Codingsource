"""Garage turn32x24_01. Recorded kinematic feedback, no live ROS or GPU."""
from pathlib import Path
from math import sin,cos,pi,dist,atan2,degrees,hypot
from itertools import product
import json
import sys
from draw import WS,OUT,Page,INK,MUTED,ACCENT,BG,TRACK,require
from frontier_plot import equal_xy_transform,check_xy_fit
from garage_hits import digest
from turn_wire import TRIAL,PROTOCOL,RAW
from sensor_geometry import hull

BLUE,TEAL,ORANGE,PURPLE=TRACK,ACCENT,'#A4440C','#744693'
GRID,SOFT,FADE,GRAY='#D8E2E6','#F2EAF6','#EBF3F2','#718895'
CHECK=PROTOCOL/'independent'


def read(p):return json.loads(p.read_bytes())


def shape(frame):
    """Project all eight inflated prism corners using measured odometry rotation."""
    x,y,z=frame['xyz']
    r,p,t=frame['rpy_rad']
    pts=[]
    for u,v,w in product((-.485,.485),(-.37,.37),(0.,1.)):
        a=u*cos(p)+(v*sin(r)+w*cos(r))*sin(p)
        b=v*cos(r)-w*sin(r)
        pts.append((x+a*cos(t)-b*sin(t),y+a*sin(t)+b*cos(t)))
    poly=hull(pts)
    def gap(A,B):
        u,v=A; a,b=B
        dx,dy=a-u,b-v
        h=max(0,min(1,-(dx*u+dy*v)/(dx*dx+dy*dy)))
        return hypot(u+h*dx,v+h*dy)
    edges=list(zip(poly,poly[1:]+poly[:1]))
    inside=all(a*d>=b*c-1e-10 for (a,b),(c,d) in edges)
    return dict(footprint=poly,nearest_origin_m=0. if inside else min(gap(a,b) for a,b in edges))


def gather(recheck=False):
    path=OUT/'turn_wire.json'
    if recheck or not path.exists():
        from turn_wire import audit
        audit_result=audit()
        if path.exists():require(json.loads(json.dumps(audit_result,allow_nan=False))==read(path),'wire recheck')
        else:path.write_text(json.dumps(audit_result,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    a=read(path)
    for file,h in a['source_sha256'].items():
        require(digest(Path(file))==h,'source changed '+file)
    files=[path,*(CHECK/(n+'.json') for n in ('motion','native','independent_channels','process_check'))]
    sha={str(p.relative_to(WS)):digest(p) for p in files}
    motion,native,channels,process=[read(p) for p in files[1:]]
    for q in (motion,native,channels):
        require(q['provenance']['raw_monitor_sha256']==digest(TRIAL/'navigation.jsonl') and
                q['provenance']['raw_ledger_sha256']==digest(RAW/'records.jsonl'),'independent report binding')
    motion,native,channels=(q['result'] for q in (motion,native,channels))
    tr=list(map(json.loads,(TRIAL/'trajectory.jsonl').read_text().splitlines()))
    mon=list(map(json.loads,(TRIAL/'navigation.jsonl').read_text().splitlines()))
    nav={q['result']['version']:q['result'] for q in mon if q['topic']=='navigation_status'}
    ht={q['stamp_ns']//100000000:q for q in mon if q['topic']=='ht'}
    require(len(tr)==len(nav)==len(a['frames'])==95 and set(nav)-set(ht)=={37} and
            not process['harness_success'] and not process['original_release_present'] and
            not a['timing']['original_monitor_passed'] and channels['missing_monitor_ht']==[37] and
            [q['v'] for q in channels['cross_topic_inversions']]==[32] and channels['monitor_union_different']==list(range(38,96))
            and a['capture']['primary_shortfall_cells']==12 and a['capture']['samples']==570 and
            a['capture']['path_poses']==1372 and a['capture']['matched_controls']==94,'recording scope')
    rows=[]
    for v,(t,u) in enumerate(zip(tr,a['frames'],strict=True),1):
        n=nav[v]
        require(t['stamp_ns']==u['stamp_ns']==n['map_ns']==n['plan_ns']==v*100000000 and
                t['odom_xyz']==u['xyz'] and t['odom_xyyaw']==u['pose'] and n['ok'] and n['target']==[3.2,2.4,0] and
                all(n['executed_'+k+'_cells']==u['executed_support'][k] for k in ('support','prior','measured')) and
                n['measured_cells']==u['ht']['measured_union_cells'] and (v==37 or
                ht[v]['ht_sha256']==u['ht']['cdr_sha256'] and ht[v]['measured_union']==u['ht']['primary_union_cells']),
                'correspondence '+str(v))
        row={k:u[k] for k in ('v','xyz','pose','rpy_deg','signed_m','turn_rad','executed_support','prior_gates','planned_support')}
        row.update(**shape(u),main_cells=u['ht']['primary_union_cells'],independent_cells=n['measured_cells'])
        rows.append(row)
    first=next(row['v'] for row in rows if row['nearest_origin_m']>3+1e-9)
    m=a['motion']
    require(first==motion['first_whole_prism_outside_v']==m['first_prism_certified_outside_v']==79 and
            abs(rows[-1]['nearest_origin_m']-3.-motion['final_whole_prism_gap_m'])<1e-8 and
            motion['first_full_outside_interval_end_v']==80 and m['first_center_outside_v']==66 and
            m['net_yaw_deg']<-89.9999 and m['translation_steps']==80 and m['pivot_steps']==14 and
            native['first_down_then_cross'] is None and native['passed_native_geometry'] and
            [q['kind'] for q in native['measured_legs']]==[s['kind'] for s in m['segments']] and
            [s['to_v'] for s in m['segments']]==[8,56,59,83,87,95] and
            a['terminal']['at_final_goal'] and not a['terminal']['stationary_followup_available'] and
            a['terminal']['executed_support']['measured']==494 and a['terminal']['static_plan_support']['measured']==475,
            'turn and terrain')
    for q,z in zip(m['segments'],native['measured_legs'],strict=True):
        require(abs(q['xy_m']-z['xy_m'])<1e-8 and abs(q['dz_m']-z['dz_m'])<1e-8,'measured leg')
    require(sum(t['executed_support']['source']=='mixed' for t in rows)==24 and
            a['capture']['measured_union_cells']==52005 and a['capture']['primary_union_final']==51993 and
            abs(m['delta_z_m']+.1885473116149)<1e-9 and abs(m['xy_m']-4.108602669)<1e-8,'labels')
    return dict(source_sha256=sha,measurements=rows,motion=m,capture=a['capture'],timing=a['timing'],
                terminal=a['terminal'],whole_prism_outside_at_v=first,
                first_complete_outside_interval_end_v=motion['first_full_outside_interval_end_v'],
                full_outside_intervals=motion['whole_sweeps_outside'],monitor_inversions=channels['cross_topic_inversions'],
                independent_process_check=process,scope=a['scope']+[
                    '等比例地图截取第一象限附近的 3 m 先验圆弧。倾斜棱柱由三维姿态和 8 个顶点复算，方向和高度用实体回读。',
                    '原订阅第 32 帧存在跨话题回调逆序，第 37 帧无 HT 接收时间。保留原计时审计未通过。'])


def map_panel(p,m):
    p.label(76,235,'01   三段实际平移',31,INK,'Bold')
    p.label(76,293,'地图坐标 / m   ·   +y 指向下坡，+x 沿等高线',23,MUTED)
    rows=m['measurements']
    xb,yb=(-.65,4.1),(-.62,3.42)
    xy,box,sc=equal_xy_transform(xb,yb,118,369,1050,895)
    left,top,right,bottom=box
    arc=[(3*cos(i*pi/360),3*sin(i*pi/360)) for i in range(181)]
    pts=[z['pose'][:2] for z in rows]
    m['xy_check']=check_xy_fit(pts+arc+list(rows[-1]['footprint']),xb,yb,box,xy,8.)
    for i in range(9):
        x=i*.5
        u=xy(x,0)[0]
        p.d.line((u,top,u,bottom),fill=GRID,width=1)
        p.label(u,bottom+29,f'{x:g}',20,MUTED,anchor='mm')
    for i in range(7):
        y=i*.5
        v=xy(0,y)[1]
        p.d.line((left,v,right,v),fill=GRID,width=1)
        p.label(left-15,v,f'{y:g}',20,MUTED,anchor='rm')
    p.d.rectangle(box,outline='#98AEBB',width=2)
    p.label(left-10,top-28,'+y',22,MUTED,'Bold','rm')
    p.label(right+24,bottom+29,'+x',22,MUTED,'Bold','lm')
    p.d.line([xy(*q) for q in arc],fill=GRAY,width=4,joint='curve')
    p.label(*xy(.24,3.20),'3 m 先验边界（局部）',21,MUTED,'Medium')
    poly=[xy(*q) for q in rows[-1]['footprint']]
    p.d.polygon(poly,fill='#E2F2EF')
    p.d.line(poly+poly[:1],fill=TEAL,width=3)
    for seg,col in zip(m['motion']['segments'][1::2],[BLUE,PURPLE,TEAL],strict=True):
        q=[xy(*w) for w in pts[seg['from_v']-1:seg['to_v']]]
        p.d.line(q,fill=col,width=8,joint='curve')
        for z in q[::2]:p.dot(z,4,col,col,1)
    for v,c in [(1,INK),(56,PURPLE),(83,TEAL),(95,TEAL)]:
        p.dot(xy(*pts[v-1]),11,c,BG,3)
    p.arrow(xy(0,0),xy(0,.48),INK,4,15)
    p.arrow(xy(*pts[94]),xy(3.59,2.40),TEAL,5,17)
    p.label(*xy(-.38,-.25),'起点  (0, 0)',22,INK,'Bold')
    p.label(*xy(-.38,-.43),'朝 +y，先原地右转',20,MUTED)
    p.label(*xy(.10,1.96),'第 56 帧',23,BLUE,'Bold')
    p.label(*xy(.10,1.76),'(1.92, 1.92)',22,MUTED)
    p.d.line(xy(1.02,1.90)+xy(1.86,1.92),fill=BLUE,width=2)
    p.label(*xy(2.12,3.18),'第 95 帧到达  (3.20, 2.40)',22,TEAL,'Bold')
    p.label(*xy(2.12,3.00),'浅色为末姿规划包络的投影',20,MUTED)
    p.d.line(xy(3.2,2.91)+xy(3.2,2.79),fill=TEAL,width=2)
    p.d.line(xy(2.88,2.36)+xy(3.14,1.82),fill=TEAL,width=2)
    p.label(*xy(3.04,1.68),'第 83 帧',22,TEAL,'Bold')
    p.label(*xy(3.04,1.51),'(2.88, 2.40)',20,MUTED)
    p.label(*xy(3.04,1.30),'再右转至 0°',20,MUTED)
    p.label(*xy(1.40,.31),'实际水平路程 4.109 m',22,INK,'Bold')
    p.label(*xy(1.40,.10),'三维路程 4.113 m',21,MUTED)
    p.label(*xy(1.40,-.10),'起终点直线距离 4.000 m',21,MUTED)
    for i,(s,c) in enumerate([('45°  斜下坡',BLUE),('26.57°  斜下坡',PURPLE),('0°  等高横坡',TEAL)]):
        u=126+i*352
        p.rule(u,1351,u+47,c,7)
        p.label(u+61,1351,s,22,c,'Bold')


def attitude(p,m):
    p.label(1250,235,'02   车体姿态与高程',31,INK,'Bold')
    p.label(1251,293,'横滚和俯仰由里程计四元数复算，浅紫区为原地右转。',23,MUTED)
    rows=m['measurements']
    def panel(y,h,lo,hi,ticks,fields):
        def xy(v,a):return 1351+(v-1)*9.92,y+h-(a-lo)*h/(hi-lo)
        for start,end in [(1,8),(56,59),(83,87)]:
            p.d.rectangle(xy(start,hi)+xy(end,lo),fill=SOFT)
        for a in ticks:
            p.d.line(xy(1,a)+xy(95,a),fill=GRAY if a==0 else GRID,width=2)
            p.label(*xy(-.45,a),f'{a:g}'.replace('-','−'),21,MUTED,anchor='rm')
        for v in (1,8,32,56,66,79,87,95):
            x,z=xy(v,lo)
            p.d.line((x,z,x,z+6),fill=GRAY,width=2)
            p.label(x,z+27,str(v),20,MUTED,anchor='mm')
        for fn,col in fields:
            path=[xy(r['v'],fn(r)) for r in rows]
            p.d.line(path,fill=col,width=5,joint='curve')
            for i in (1,8,56,59,83,87,95):p.dot(path[i-1],6,col,BG,1)
    p.label(1251,367,'高程 z / m',23,INK,'Bold')
    p.label(2290,367,'累计下降 18.85 cm',24,BLUE,'Bold','rm')
    panel(418,280,2.966,3.186,[2.98,3.04,3.10,3.16],[(lambda t:t['xyz'][2],BLUE)])
    p.label(1251,807,'姿态角 / °',23,INK,'Bold')
    for x,c,t in [(1620,TEAL,'横滚'),(1830,ORANGE,'俯仰')]:
        p.rule(x,807,x+40,c,6);p.label(x+52,807,t,22,c,'Bold')
    panel(862,300,-5,5,[-4,-2,0,2,4],[(lambda q:q['rpy_deg'][0],TEAL),(lambda q:q['rpy_deg'][1],ORANGE)])
    p.label(1810,1239,'仿真帧   ·   每帧 0.1 s',21,MUTED,'Medium','mm')
    p.label(1251,1300,'起步俯仰 +4.49°，横滚 0°。末姿俯仰约 0°，横滚 −4.49°。',23,INK,'Bold')
    p.label(1251,1351,'所有平移均向前。14 个转动间隔累计右转 90°。',23,MUTED)


def evidence(p,m):
    p.rule(75,1404,2315)
    p.label(75,1466,'03   斜下坡与横坡各走了多远',30,INK,'Bold')
    cols=[89,470,740,1035,1310,1570,1840,2105]
    for x,h in zip(cols,('位姿区间','水平朝向','平移步数','水平行程','高差','横滚','俯仰','运动方向')):
        p.label(x,1534,h,23,MUTED,'Medium')
    for j,(q,col) in enumerate(zip(m['motion']['segments'][1::2],(BLUE,PURPLE,TEAL),strict=True)):
        r,b,_=q['end_rpy_deg']
        text=[f"第 {q['from_v']} → {q['to_v']} 帧",f"{q['bearing_deg']:.2f}°",str(q['steps']),
              f"{q['xy_m']:.3f} m",f"{q['dz_m']*100:.2f} cm",f'{r:.2f}°',f'{b:.2f}°',
              '斜下坡' if j<2 else '等高横坡']
        for i,(x,t) in enumerate(zip(cols,text)):
            p.label(x,1595+57*j,t.replace('-','−'),24,col if i in (0,1,7) else INK,'Bold' if i in (0,7) else 'Medium')
    p.label(77,1772,'按原生坡面的下坡方向 ±15° 判断，两段斜行都超出这个范围。没有正对下坡方向的平移，最后 8 步沿 +x 等高行驶。',23,MUTED)
    p.rule(75,1828,2315)
    p.label(75,1890,'04   启动时用了先验，第 32 帧起已执行扫体全部由实测支撑',30,INK,'Bold')
    def x(v):return 382+(v-1)*19.94
    colors={'prior_only':PURPLE,'mixed':'#C4883D','measured_only':TEAL}
    p.label(78,1993,'已执行扫体',24,INK,'Bold')
    for q in m['measurements']:
        v=q['v']
        p.d.rectangle((x(v),1973,x(v+1)-2,2012),fill=colors[q['executed_support']['source']])
    for v in (1,4,8,12,18,25,32,37,50,66,79,87,95):
        p.label(x(v+.5),2045,str(v),20,MUTED,anchor='mm')
    p.label(78,2045,'仿真帧',21,MUTED)
    for i,(k,t) in enumerate([('prior_only','全先验 7 帧'),('mixed','先验与实测混合 24 帧'),('measured_only','全实测 64 帧')]):
        p.key(385+i*510,2112,colors[k],t,22)
    p.label(78,2181,'第 18 帧最后一次用先验做方向检查，第 30 帧最后一次在计划扫体中使用先验，第 31 帧已执行扫体仍有 7 格依赖先验。',23,INK)
    p.label(78,2232,'车心第 66 帧离开 3 m 圈。计入姿态倾斜的规划包络第 79 帧完全离圈，后续 16 个完整区间共平移 0.499 m，支撑均为实测。',23,INK)
    p.rule(75,2288,2315)
    p.label(76,2347,'终点确认',26,INK,'Bold')
    p.label(376,2347,'第 95 帧末步前进 4 cm，导航和结束日志同戳确认到达。末步扫体 494 格、末姿静态规划 475 格均为实测。未记录下一帧静止。',23,INK)
    p.label(76,2410,'计时审计失败',26,ORANGE,'Bold')
    p.label(376,2410,'主订阅第 32 帧回调顺序颠倒，第 37 帧缺地形图接收时间。独立订阅保留 95 帧五话题共 570 包，无法替代原接收时间。',23,INK)
    p.label(376,2462,'独立订阅和导航累计 52,005 格，实测 83.208 m²。第 38–95 帧主订阅并集少 12 格。原流程未生成常规释放记录。',23,MUTED)
    p.rule(75,2520,2315)
    p.label(76,2569,'来源   Garage / turn32x24_01    ·    运动学闭环仿真，离线复核    ·    末姿包络为 0.97 × 0.74 × 1.00 m 倾斜棱柱的水平投影，未验证轮胎接触动力学。',22,MUTED)


def render(m):
    p=Page(2400,2630)
    p.label(75,65,'坡面转向  |  两段斜下坡后，等高横坡 0.32 m 到达目标',44,INK,'Bold')
    p.label(2315,69,'Garage   /   闭环仿真',26,TEAL,'Bold','rm')
    p.label(77,134,'第 95 帧到达 (3.20, 2.40) m，车头朝 +x，末姿横滚 −4.49°。主订阅漏收一帧地形图，原计时审计未通过。',26,MUTED)
    p.rule(75,181,2315)
    map_panel(p,m)
    attitude(p,m)
    evidence(p,m)
    p.save('garage_turn')


if __name__=='__main__':
    report=gather('--recheck' in sys.argv)
    render(report)
    report['png_sha256']=digest(OUT/'garage_turn.png')
    (OUT/'garage_turn.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
