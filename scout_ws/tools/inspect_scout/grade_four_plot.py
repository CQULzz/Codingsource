"""Figures for the four closed Garage runs. Run from scout_ws with python3 -B."""
from draw import Page, INK, MUTED, TRACK, ACCENT, BG, OUT, GOAL, font, require, sha
from grade_four import review, save, NAMES

W,L,R=2360,80,2280
VIOLET,ORANGE,TEAL,DARK,GRID,PALE,FAINT='#723193','#A74712','#007063','#29485C','#CBDADF','#F2E8CE','#E2F1EE'
PERF={'progress':ORANGE,'probe':TRACK}
def text(p,x,y,t,c=INK,size=23,anchor='lm'):
    p.d.text((x,y),t,font=font(size,'Bold'),anchor=anchor,fill=c,stroke_width=5,stroke_fill=BG)

def ruler(p,x,y,h,c=GRID,w=2):
    p.d.line((x,y,x,h),fill=c,width=w)

def dash(p,x0,x1,y,c=GRID,w=3):
    for a in range(round(x0),round(x1),24):p.rule(a,y,min(a+13,x1),c,w)

def checked_slice(m):
    a,b=[m['runs'][k] for k in NAMES[:2]]
    q=m['pivot']; start,end=169,320
    require(m['paired']['down']['route_difference']==145 and m['paired']['down']['progress_difference']==146
            and a['checks']['first_rejection_ns']==14500000000 and
            a['control']['actions']=={'forward':144,'hold':175} and b['control']['actions']=={'forward':168,'pivot':151}
            and a['series'][-1]['progress_m']<5.76001 and all(
                r['status']=='edge_budget' and not r['path_m'] for r in a['series'][144:])
            and len(a['series'])==len(b['series'])==end and b['first_full_decision']==start
            and q['full_route_frames']==152 and b['first_full_translation_readback'] is None
            and 0.34<q['full_route_min_margin']<.341 and
            abs(q['root_gap_m']-3.725642e-10)<1.e-16 and abs(q['computed_first_delta_rad']+1.152375e-6)<1.e-12,
            'pivot label evidence')
    require(all(abs(r['progress_m']-min(i,limit)*.04)<1.e-7
                for group,limit in ((a,144),(b,168)) for i,r in enumerate(group['series'])),'progress differs')
    require(not a['arrived'] and not b['arrived'] and not b['probe']['proof_choices'] and
            b['first_beyond']['source']=='measured_hub' and b['tracked']['all_scored_v']==152,
            'selection frame')
    return a,b,q

def render_pivot(m):
    a,b,q=checked_slice(m)
    p=Page(W,2220)
    p.label(L,65,'下坡核准了剩余 3.28 m，随后 151 次回读只有原地微转',43,INK,'Bold')
    p.label(R,68,'修复前   /   aef7081   /   Garage 下坡',27,ORANGE,'Bold','rm')
    p.label(L,137,'第 169 帧收到完整路线。到第 320 帧，车心保持在原生坐标 (40.00, 45.72) m，距终点仍为 3.28 m。两组都未到达。',26,MUTED)
    p.rule(L,184,R)
    p.label(L,239,'01    第 145 帧，progress 无路径，probe 采用实测前缀',30,INK,'Bold')
    p.label(R,238,'横轴为仿真时间 / s   ·   纵轴为距起点的水平进度 / m',23,MUTED,'Medium','rm')
    left,right,top,bottom=177,2206,336,762
    X=lambda v:left+(right-left)*(v-1)/319
    Y=lambda a:bottom-(bottom-top)*a/10
    for n in (1,50,100,145,169,200,250,300,320):
        ruler(p,X(n),top,bottom,GRID)
        p.label(X(n),bottom+34,f'{n/10:g}',23,MUTED,anchor='mm')
    for s in (0,2,4,6,8,10):
        p.rule(left,Y(s),right,GRID)
        p.label(left-24,Y(s),str(s),23,MUTED,anchor='rm')
    p.label(left-25,top-32,'m',22,MUTED,anchor='rm')
    dash(p,left,right,Y(10),VIOLET)
    text(p,right-6,top-31,'终点 10.00 m',VIOLET,23,'rm')
    for group,col,idx in [(a,DARK,slice(0,145)),(a,ORANGE,slice(144,None)),(b,TRACK,slice(144,None))]:
        pts=[(X(r['frame']),Y(r['progress_m'])) for r in group['series'][idx]]
        p.d.line(pts,fill=col,width=8,joint='curve')
    for n,val,col in [(145,5.76,ORANGE),(169,6.72,TRACK)]:
        p.dot((X(n),Y(val)),12,col)
        ruler(p,X(n),Y(val)+15,bottom,col,2)
    text(p,X(69),Y(3.8),'共同实迹',DARK,23,'rm')
    text(p,X(145)-18,Y(5.76)-39,'14.5 s   首次改选',ORANGE,24,'rm')
    text(p,X(169)+15,Y(6.72)-45,'16.9 s   抵达中间点并获完整路径',TRACK,24)
    text(p,X(319),Y(6.72)-28,'probe  6.72 m',TRACK,24,'rm')
    text(p,X(319),Y(5.76)+42,'progress  5.76 m',ORANGE,24,'rm')
    p.label(X(210),Y(3.8),'progress  边搜索预算耗尽，随后静止 175 个间隔。',23,ORANGE,'Medium')
    p.label(X(210),Y(2.5),'probe  先前进 24 步共 0.96 m，随后无平移。',23,TRACK,'Medium')
    p.label(L,862,'第 145 帧，probe 采用实测枢纽前缀 measured_hub。第 146 帧前进 4 cm。这一段没有执行方向探测动作。',24,INK)
    p.rule(L,914,R)
    p.label(L,969,'02    三次决策怎样回到同一个接入动作',30,INK,'Bold')
    p.label(R,969,'负号为顺时针转向，正号为逆时针。R 表示倒行，F 表示前进。',22,MUTED,'Medium','rm')
    widths=[82,319,698,1029,1417,1780,2110]
    for x,t in zip(widths,['决策 → 回读','路径开头 / 后续','回执选点序号','实际转角 / µrad','实际平移 / m','下一帧路径','本帧姿态数']):
        p.label(x,1042,t,22,MUTED,'Medium')
    for i,r in enumerate(q['checked_transitions'][:3]):
        v=r['decision']
        y=1114+77*i
        col=TRACK if r['turn_rad']<0 else VIOLET
        vals=[f'{v}  →  {v+1}',('− R +' if v%2 else 'R +')+'     /    82 个 F',
              '1   执行 −' if v%2 else '2   跳过 R，执行 +',f"{r['turn_rad']*1.e6:+.6f}",f"{r['translation_xy_m']:g}",
              '复核并沿用余段' if r['next_revalidated'] else '重新规划',str(86 if v%2 else 85)]
        p.rule(L,y-38,R,GRID)
        for j,(x,t) in enumerate(zip(widths,vals)):
            p.label(x,y,t,25,col if j in (2,3) else INK,'Bold' if j in (2,3) else 'Medium')
    p.rule(L,1307,R,GRID)
    p.label(L,1356,'原始路径摘要保留首点、下一点和终点。按同版动作串复算其余点，用下一帧执行回执的源版本、时间戳、选点序号和实体姿态交叉核对。',22,MUTED)
    p.rule(L,1413,R)
    p.label(L,1469,'03    实际回读的单步转角',30,INK,'Bold')
    p.label(L,1521,'前 12 个微转间隔放大，单位为微弧度。车心平移恒为 0 m。',22,MUTED)
    x0,x1=194,1060
    X=lambda n:x0+(x1-x0)*(n-170)/11
    Y=lambda z:1761-z*121
    for z in (-1.,0.,1.):
        if z:dash(p,x0,x1,Y(z),GREY,2)
        else:p.rule(x0,Y(z),x1,DARK,2)
        p.label(x0-24,Y(z),f'{z:+g}' if z else '0',21,MUTED,anchor='rm')
    p.label(x0-24,Y(1.5),'µrad',21,MUTED,anchor='rm')
    for r in q['checked_transitions'][:12]:
        n=r['feedback']
        val=r['turn_rad']*1.e6
        col=TRACK if val<0 else VIOLET
        ruler(p,X(n),Y(0),Y(val),col,5)
        p.dot((X(n),Y(val)),9,col,col,1)
        p.label(X(n),1957,str(n),20,MUTED,anchor='mm')
    p.label(x0,2010,'回读帧号',21,MUTED)
    p.label(x1,2010,'虚线参照目标航向误差阈值 ±1 µrad',22,MUTED,anchor='rm')
    p.label(1190,1469,'04    倒行点为何被跳过',30,INK,'Bold')
    for i,(h,desc) in enumerate([
        ('接入时，实姿到格心相差约 0.373 nm。','浮点残差高于接入的 0.1 nm 判据，生成“− R +”短接入。'),
        ('执行时，倒行点距离小于 10 µm，朝向差小于 1 µrad。','控制器跳过倒行点，下一点要求回转 1.152375 µrad。'),
        ('复核时，旧余段首个动作仍是 R。','实姿与旧首段的航向差超过 1 µrad，重新规划又生成同一接入。')]):
        y=1555+i*141
        p.label(1190,y,h,25,INK,'Bold')
        p.label(1190,y+51,desc,23,MUTED)
    p.label(1190,1989,'76 次负转、75 次正转。第 320 帧没有下一步回读。',25,TEAL,'Bold')
    p.rule(L,2065,R)
    p.label(L,2118,'下坡 probe 第 169–320 帧均有完整路线。每帧 84 项方向检查均通过，最小余量超过 0.34。每帧路径扫体 2,033 格均有实测支撑，使用先验 0 格。',23,INK)
    p.label(L,2176,'来源   grade10_down_progress_01 与 grade10_down_probe_01   ·   同一冻结版本   ·   跳点判据为离线复核。纳米量仅表示仿真的数值残差。',22,MUTED)
    p.save('grade10_pivot')

GREY='#80949E'

def forkplot(p,m,x,y,way):
    a,b=[m['runs'][n] for n in m['paired'][way]['runs']]
    require(m['paired'][way]['route_difference']==145 and m['paired'][way]['progress_difference']==146 and
            m['paired'][way]['all_fields']['identical_input_prefix_frames']==145,'fork changed')
    title='下坡  /  +y' if way=='down' else '上坡  /  −y'
    p.label(x,y,title,27,INK,'Bold')
    p.label(x+1015,y,'水平进度 / m',22,MUTED,'Medium','rm')
    x0,x1=x+81,x+1001
    X=lambda n:x0+(n-1)*(x1-x0)/319
    Y=lambda a:y+401-32*a
    for s in (0,2,4,6,8,10):
        p.rule(x0,Y(s),x1,GRID)
        p.label(x0-18,Y(s),str(s),20,MUTED,anchor='rm')
    for n in (1,80,145,200,260,320):
        ruler(p,X(n),Y(10),Y(0),GRID,1)
        p.label(X(n),Y(0)+32,f'{n/10:g}',21,MUTED,anchor='mm')
    ruler(p,X(145),Y(10),Y(0),GREY,2)
    for arm,col,indices in [(a,DARK,slice(0,145)),(a,ORANGE,slice(144,None)),(b,TRACK,slice(144,None))]:
        rows=arm['series'][indices]
        pts=[(X(v['frame']),Y(v['progress_m'])) for v in rows]
        p.d.line(pts,fill=col,width=7,joint='curve')
        p.dot(pts[-1],8,col,col,1)
    for arm,col,dy in [(a,ORANGE,32),(b,TRACK,-33)]:
        row=arm['series'][-1]
        text(p,X(row['frame'])-6,Y(row['progress_m'])+dy,f"{row['progress_m']:.2f} m",col,23,'rm')
    text(p,X(145)-15,Y(8.6),'第 145 帧',DARK,22,'rm')
    p.label(x0,y+483,'仿真时间 / s',22,MUTED)
    def summary(d):
        if d['arrived']:return '第 251 帧到达  /  25.1 s'
        if d['alternating']:return str(d['alternating'][-1]['intervals'])+' 次交替微转'
        if d['series'][-1]['status']=='edge_budget':return '边搜索预算耗尽'
        return d['series'][-1]['status']
    p.label(x1,y+483,'probe  '+summary(b),23,TRACK,'Bold','rm')

def grade_lanes(p,m):
    X=lambda y:393+(y-39)*148
    y0,y1=345,797
    p.label(L,230,'01    在原生坡面上实际走了多远',30,INK,'Bold')
    p.label(R,230,'横轴为原生 y 坐标 / m   ·   x = 40.00 m   ·   箭头沿实际行驶方向',23,MUTED,'Medium','rm')
    for lo,hi,c,title in [(39,42,PALE,'下坡起点先验'),(42.72,45.28,FAINT,'中央 2.56 m'),(46,49,PALE,'上坡起点先验')]:
        p.d.rectangle((X(lo),y0,X(hi),y1),fill=c)
        p.label(X((lo+hi)/2),309,title,22,DARK,'Bold','mm')
    for n in (39,40,41,42,42.72,44,45.28,46,47,48,49):
        ruler(p,X(n),y0,y1,GRID)
        p.label(X(n),y1+32,f'{n:g}',22,MUTED,anchor='mm')
    p.label(1990,309,'水平进度',22,MUTED,'Medium','mm')
    p.label(2199,309,'剩余距离',22,MUTED,'Medium','mm')
    for j,name in enumerate([NAMES[0],NAMES[2],NAMES[1],NAMES[3]]):
        r=m['runs'][name]
        profile=name.split('_')[2]
        down='down' in name
        col=PERF[profile]
        yy=y0+58+j*112
        s=r['series']
        require(all(abs(q['y']-(39+q['progress_m'] if down else 49-q['progress_m']))<1e-7 for q in s)
                and all(q['progress_m']<=t['progress_m']+1.e-7 for q,t in zip(s,s[1:])), 'nonstraight motion')
        p.label(L,yy,profile,25,col,'Bold')
        p.label(247,yy,'下坡 →' if down else '上坡 ←',23,INK,'Medium')
        x0,x1=X(s[0]['y']),X(s[-1]['y'])
        dash(p,X(39),X(49),yy,'#A7B7B6',3)
        p.arrow((x0,yy),(x1,yy),col,10,33)
        p.dot((x0,yy),11,BG,col,5)
        p.label(x1,yy-34,f"{s[-1]['y']:.2f}",22,col,'Bold','mm')
        p.label(1990,yy,f"{s[-1]['progress_m']:.2f} m",24,col,'Bold','mm')
        p.label(2199,yy,f"{s[-1]['distance_remaining_m']:.2f} m",24,TEAL if r['arrived'] else INK,'Medium','mm')
    p.rule(L,y0+225,R,'#BCCBCE')
    p.label(L,897,'米色表示两个方向各自半径 3 m 的起点先验在中心线上的投影。浅绿为原生 y = 42.72–45.28 m 的共同核对区，双向按同一条 4 cm 边匹配。',23,MUTED)
    p.rule(L,943,R)

def middle(p,m):
    p.label(L,1640,'03    中央区间的 64 条边，有多少实际走过两个方向',30,INK,'Bold')
    p.label(R,1640,'每格 4 cm   ·   浅灰表示缺少双向实驶证据',22,MUTED,'Medium','rm')
    x0,dx=371,22
    for i,k in enumerate(('progress','probe')):
        y=1745+i*104
        pair=m['centre'][k]
        z=pair['verified']
        require(z['j']==pair['both_fronts']['j'] and all(j in pair['observed']['j'] for j in z['j']),'direction diagnostics')
        p.label(L,y,k,26,PERF[k],'Bold')
        for idx in range(64):
            x=x0+idx*dx
            p.d.rectangle((x,y-21,x+dx-3,y+21),fill=PERF[k] if idx+93 in z['j'] else '#DAE3E6')
        p.label(1832,y,f"{z['count']} / 64 条边    {z['length_xy_m']:.2f} m",25,PERF[k],'Bold')
    for n in (0,16,32,48,64):
        p.label(x0+n*dx-1,1916,f'{42.72+n*.04:.2f}',21,MUTED,anchor='mm')
    p.label(1832,1916,'原生 y / m',21,MUTED)
    p.label(L,1980,'每个方向分别检查前一帧许可、下一帧实姿、扫体支撑和前缘方向分。上坡用 s6，下坡用 s2。中央区间的车身包络与两端先验均有净空。',23,INK)
    p.rule(L,2028,R)

def render_four(m):
    p=Page(W,2564)
    arms=list(m['runs'].values())
    success=sum(r['arrived'] and r['passed'] for r in arms)
    require(len(arms)==4 and all(arm['checks']['geometry_clear'] for arm in arms) and
            all(min(a['middle']['min_clearance_lower_m'])>0 for a in arms),'clearance or study size')
    require(success==1 and arms[3]['passed'] and len(arms[3]['series'])==251 and
            all(g['v145']['status']=='edge_budget' and g['control']['actions']=={'forward':144,'hold':175}
                for g in arms[::2]),'result labels')
    title='仅上坡 probe 到达 10 m，下坡 probe 在 6.72 m 处微转'
    p.label(L,62,'Garage 修复前   |   '+title,43,INK,'Bold')
    p.label(R,68,'aef7081   /   双向闭环仿真',26,ORANGE,'Bold','rm')
    p.label(L,132,'同方向两组的前 145 帧点云、里程计和 HT 地图一致。第 145 帧规划分开，第 146 帧首次出现实际位移差。每组独立运行一次。',26,MUTED)
    p.rule(L,177,R)
    grade_lanes(p,m)
    p.label(L,996,'02    进度随仿真时间变化',30,INK,'Bold')
    for x,col,txt in [(1207,DARK,'分叉前共同实迹'),(1651,ORANGE,'progress'),(1971,TRACK,'probe')]:
        p.rule(x,997,x+68,col,7)
        p.label(x+88,997,txt,24,col,'Medium')
    forkplot(p,m,79,1062,'down')
    forkplot(p,m,1230,1062,'up')
    p.rule(L,1590,R)
    middle(p,m)
    p.label(L,2082,'04    两向 probe 都获准驶向终点，只有上坡继续平移',30,INK,'Bold')
    for name in NAMES[1::2]:
        d=m['runs'][name]
        require(d['first_full_decision']==169 and d['v145']['prefix_source']=='measured_hub'
                and d['tracked']['all_scored_v']==152 and not d['probe']['proof_choices']
                and d['v145']['scored_gates']==25 and d['v145']['swept_measured_cells']==931
                and d['v145']['path_m']==.96 and all(q['me'] and q['score'] is None for q in d['v145']['tracked'])
                and [q['v'] for q in d['tracked']['first_valid'].values()]==list(range(146,153))
                and all(not q['fresh'] for q in d['tracked']['first_valid'].values()),'score or prefix evidence')
    require(arms[3]['checks']['full_plan_translation_steps']==82
            and arms[3]['series'][168]['command_for_next_tick']['selected_symbol']=='F'
            and arms[3]['first_full_translation_readback']==170 and
            arms[1]['checks']['full_plan_translation_steps']==0,'post-route execution')
    p.label(L,2142,'第 145 帧各选取 0.96 m 实测枢纽前缀，均未选专门的方向探测动作。直达余段原缺分的 7 格在第 146–152 帧逐一有分，首次有分时均无当次新增命中。',23,MUTED)
    for x,title,first,second,col in [(L,'下坡   ·   第 169 帧获准，未继续平移','首动作是原地微转。151 个回读间隔均无平移。','末帧为第 320 帧。余下 3.28 m，未到达。',VIOLET),
                                    (1224,'上坡   ·   第 169 帧获准，第 170 帧前进','首动作是前进。余下 82 步均有 4 cm 的水平位移。','第 251 帧收到终点回执。全程水平位移 10.00 m。',TEAL)]:
        p.label(x,2225,title,26,col,'Bold')
        p.label(x,2282,first,23,INK)
        p.label(x,2332,second,23,INK)
    p.rule(L,2386,R)
    p.label(L,2442,'进度取车心沿水平 y 轴的位移。每个仿真间隔 0.1 s，控制采用上帧授权。末帧没有下一次回读。整段起点附近使用先验，图中按方向分别标明。',23,MUTED)
    p.label(L,2504,'来源   evidence/garage/probe_protocol_01   ·   同版 progress 与 probe 对照   ·   原生坡面与传感器运动学仿真。实际抵达、核准路线及归档完整性分别核对。',22,MUTED)
    p.save('grade10_four')

if __name__=='__main__':
    m,control,pair=review()
    render_four(m)
    render_pivot(m)
    m['figures_sha256']={name:sha(OUT/name) for name in ('grade10_four.png','grade10_pivot.png')}
    save(m,control,pair)
