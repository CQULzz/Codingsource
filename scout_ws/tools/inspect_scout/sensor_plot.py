"""Compare two sealed Indoor runs. Draw recorded poses and native HT cells offline."""
from collections import Counter
from hashlib import sha256
from math import cos, sin, pi, dist, remainder, degrees
from pathlib import Path
from zipfile import ZipFile
import json
import sys

from PIL import Image
import numpy as np
from draw import WS, OUT, Page, INK, MUTED, BG, ACCENT, TRACK, GOAL, require, rgb
from garage_hits import digest
from door_hubs import grid
from door_plot import header
from probe_plot import dash
from sensor_geometry import geometry, BODY, PLAN

SIM=WS/'evidence/sim'
OLD=SIM/'indoor_door_probe01'
NEW=Path('/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01')
TEAL,BLUE,RUST,VIOLET=ACCENT,TRACK,'#A74409','#764095'
GRID,TINT,FAINT='#D6E1E7','#DFEDF3','#EFF5F6'
NS=100_000_000
FOCUS={'A':(45,418),'B':(31,360),'C':(32,354),'D':(32,365),'E':(31,359)}
PALETTE=['#E8EEF1','#AEC3D0','#98D7C6','#F0BB62','#A85C73','#713D54']
BBOX=(0,79,344,423)


def read(path):
    return json.loads(path.read_bytes())


def write(path,report):
    path.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')


def raw_maps():
    """Extract [x,y] grid coordinates from each same-tick message. No accumulated state."""
    meta=read(NEW/'rejection_cdr.json')
    ht={q['stamp_ns']//NS:q for q in map(json.loads,(NEW/'audit.jsonl').read_text().splitlines()) if q['topic']=='ht'}
    require(list(sorted(ht))==list(range(1,784)),'HT range')
    crops,focus={},{}
    x0,x1,y0,y1=BBOX
    yr,xr=np.mgrid[y1:y0-1:-1,x0:x1+1]
    with ZipFile(NEW/'rejection_cdr.zip') as z:
        for v in range(719,784):
            q=ht[v]
            a,ok,flags,rec=grid(z,meta,q)
            dx,dy=[120+round(t/.04) for t in q['center'][:2]]
            focus[v]={}
            for k,(x,y) in FOCUS.items():
                i,j=dx-x,dy-y
                require(0<=i<=240 and 0<=j<=240 and q['stamp_ns']==v*NS,'world registration')
                focus[v][k]=dict(**{key:bool(a[key][i,j]) for key in flags},native_ij=[i,j],
                                   s6=float(a['s6'][i,j]) if ok[i,j] else None)
            if v not in (721,724,776):continue
            require(0<=dx-x1<=dx-x0<241 and 0<=dy-y1<=dy-y0<241,'crop extent')
            # Only show the map received at this time. Invalid s6 is never interpreted as zero.
            cat=np.zeros((241,241),'uint8')
            cat[a['me']==1]=1
            cat[ok]=2
            cat[ok & (a['s6']<.5)]=3
            cat[a['ob']==1]=4
            cat[a['hard']==1]=5
            crop=cat[dx-xr,dy-yr]
            crops[v]=dict(grid_xy_bounds=BBOX,stamp_ns=v*NS,ht_sha256=rec['sha256'],
                          counts=np.bincount(crop.ravel(),minlength=6).tolist(),north_up=crop.tolist())
    require([f for f in range(721,784) if focus[f]['A']['fresh']][0]==724 and
            not focus[721]['A']['me'] and focus[724]['A']['me'] and
            all(focus[f]['A']['s6'] is None and focus[f]['B']['s6'] is None and
                focus[f]['D']['s6'] is None and not focus[f]['B']['fresh'] and
                not focus[f]['D']['fresh'] for f in range(721,784)) and
            focus[721]['B']['me'] and [round(focus[v]['C']['s6'],6) for v in (719,720,721)]==
            [.503119,.502820,.499612],'witness cells')
    return dict(samples=focus,crops=crops,keys=FOCUS,cell_m=.04,classes=['no me or ob','me without valid score',
          'valid s6 >= 0.5','valid s6 < 0.5','ob without hard','hard'],order='rows decrease in y, columns increase in x')


def gather():
    src={}
    def load(p):
        src[str(p.relative_to(WS)) if p.is_relative_to(WS) else str(p)]=digest(p)
        return read(p)
    g=load(OUT/'sensor_geometry.json')
    require(load(SIM/'indoor_door_sensor01/location.json')['archive']==str(NEW),'wrong copy')
    ref=load(NEW/'comparison.json')
    target=g['center']['goal']
    require(g['opening']==load(SIM/'door_preflight/geometry.json')['opening'] and
            g['frames']==784 and g['center']['ranges']==[[775,784]] and
            g['body']['sampled']['ranges']==[[711,732],[764,784]] and
            g['center']['first_max_frame']==776 and not g['center']['arrived'] and
            not g['body']['passed'] and not g['planning']['passed'],'geometry')
    cont=load(NEW/'continuous_overlap.json')
    for name in ('body','planning'):
        a=g[name]['continuous']['minimum_lateral_clearance_interval_m']
        b=cont['envelopes'][name]['minimum_lateral_clearance_interval_m']
        require(max(a[0],b[0])<=min(a[1],b[1])+1e-10 and g[name]['events'][0]['min_side_frame']==719,
                'continuous clearance disagreement')
    runs={}
    for key,folder,n in [('probe',OLD,947),('sensor',NEW,784)]:
        require(load(folder/'result.json')['goal_xyyaw']==target and
                load(folder/'released.json')['owned_simulations_running']==0,'completion')
        for rel in ('trajectory.jsonl','receipts.jsonl','rejection_cdr.json','audit.jsonl'):
            p=folder/rel
            src[str(p.relative_to(WS)) if p.is_relative_to(WS) else str(p)]=digest(p)
        tr=[json.loads(line) for line in (folder/'trajectory.jsonl').read_text().splitlines()]
        nav=[json.loads(line)['result'] for line in (folder/'receipts.jsonl').read_text().splitlines()]
        require(len(tr)==n==len(nav)+1 and all(t['stamp_ns']==v*NS and
            (v==1 or t['source_status']==nav[v-2] and t['source_version']==v-1 and
             t['source_plan_ns']==nav[v-2]['stamp_ns']==nav[v-2]['map_ns']==(v-1)*NS)
            for v,t in enumerate(tr,1)),'clock pairing')
        require(all(r['status']=='no_verified_prefix' and not r['ok'] and not r['path_poses']
                    and not r['word'] for r in nav[-8:]) and all(r['ok'] for r in nav[:-8]),'stop')
        require(all(t['odom_xyyaw']==tr[-1]['odom_xyyaw'] and t['signed_m']==t['turn_rad']==0
                    for t in tr[-8:]),'stationary')
        if key=='sensor':
            require(all(Counter(x[1] for x in r['prefix_trials'])=={'hybrid_budget':5,'no_candidate':2}
                and not r['why'] and not r['terminal_reason'] for r in nav[-8:]),'rejection detail')
            require(all(t['executed_support_cells']==t['executed_measured_cells']>0 and
                t['executed_prior_cells']==0 for t in nav[709:]) and
                nav[775]['executed_measured_cells']==494,'measured support')
        runs[key]=(tr,nav,load(folder/'rejection_cdr.json')['frames'])
    (a,c,old),(b,d,new)=runs.values()
    def first(x,y,fn):
        return next((v for v,(p,q) in enumerate(zip(x,y),1) if fn(p)!=fn(q)),None)
    k0={k:first(a,b,lambda x:x[k]) for k in ['odom_xyyaw','signed_m','turn_rad','cloud_sha256','points']}
    k1={k:first(c,d,lambda x:x[k]) for k in ['word','prefix_source','intermediate_target','ok']}
    cd={k:next(v for v in range(1,784) if old[str(v*NS)][k]['sha256']!=new[str(v*NS)][k]['sha256'])
        for k in ('/scout/odom','/scout/ht')}
    require(all(t==726 for t in [*k0.values(),*cd.values()]) and
            k1==dict(word=721,prefix_source=721,intermediate_target=721,ok=776) and
            all(ref['first_differences']['entity.'+k]==v for k,v in k0.items()) and
            all(ref['first_differences']['command.'+k]==v for k,v in k1.items()) and
            all(ref['first_differences'][k+'.cdr']==v for k,v in cd.items()),'divergence')
    require(c[720]['prefix_source']=='observation_detour' and d[720]['prefix_source']=='sensor_probe' and
            a[725]['signed_m']==.06 and b[725]['turn_rad']==-.12 and
            abs(b[775]['signed_m']+.04)<1e-9 and
            dist(b[775]['odom_xyyaw'],d[720]['intermediate_target'])<1e-8 and
            all(abs(b[v-1]['y']-y)<1e-9 for v,y in [(774,14.76),(775,14.80),(776,14.84)]),'motion')
    require(all(abs(r['signed_m'])<1e-9 for r in b[719:721]) and abs(sum(r['turn_rad'] for r in b[719:721])-.24)<1e-9
            and dist(a[-1]['odom_xyyaw'][:2],[3.84,15.36])<1e-9 and not load(OLD/'verdict.json')['gate']['body']['verified_passage'],
            'probe reference')
    def select(t):
        return {k:t[k] for k in ['stamp_ns','odom_xyyaw','signed_m','turn_rad','points','cloud_sha256']}
    def receipt(t):
        return {k:t.get(k) for k in ['version','word','prefix_source','intermediate_target','path_poses','path_m',
                                  'status','measured_m2','executed_measured_cells','executed_prior_cells']}
    section=[]
    for v in range(706,785):
        q=geometry(b[v-1]['odom_xyyaw'],BODY,g['opening'])
        z=g['body']['keyframes'].get(str(v))
        require(z is None or abs(z['penetration_m']-q['penetration_m'])<1e-10,'section series')
        section.append(dict(frame=v,body_depth_m=q['penetration_m'],centre_y_minus_entry_m=b[v-1]['y']-g['opening']['y_m'][0],
             **{tag:dict(entity=select(e[v-1]),decision=receipt(n[v-1]) if v<=len(n) else None)
                for tag,(e,n,_) in runs.items()}))
    return dict(paired_entities=len(b),paired_decisions=len(d),first_entity_difference=k0,first_nav_difference=k1,
                first_cdr_difference=cd,common_window=section,source_changes=ref['source_changes'],
                probe_end=select(a[-1]),probe_final_gap_m=dist(a[-1]['odom_xyyaw'][:2],target[:2]),
                geometry={k:g[k] for k in ('opening','center','body','planning','gt')},
                coverage={k:g['coverage'][k] for k in ('frames','last_measured_m2','union_cells','missing_frames')},
                archive_clearance_m={k:cont['envelopes'][k]['minimum_lateral_clearance_interval_m'] for k in ('body','planning')},
                grid=raw_maps(),source_sha256=src,scope=g['scope']+[
                '原始记录中第 k 帧导航对应下一次运动。共同记录至第 784 帧，新组第 784 帧没有 HT 和导航。',
                '两次运行软件构建有差异。比较首差异不作单一变量归因。原始地图按照当帧 s6 分类，缺分不视为低分。'])


def marker(p,pt,col,size=9):
    p.dot(pt,size,col,BG,3)


def route(p,m):
    p.label(76,236,'01   同一时间窗内，两条路线从门前分开',32,INK,'Bold')
    p.label(77,291,'第 719–784 帧的车心实迹   ·   世界坐标 / m',24,MUTED)
    def xy(x,y):return 140+251*x,350+251*(16.72-y)
    left,right,bottom,top=0,3.55,13.20,16.72
    for n in range(1,8):
        x=n/2
        p.d.line(xy(x,bottom)+xy(x,top),fill=GRID,width=1)
        p.label(*xy(x,bottom-.12),f'{x:g}',21,MUTED,anchor='mm')
    for n in range(27,34):
        y=n/2
        p.d.line(xy(left,y)+xy(right,y),fill=GRID,width=1)
        p.label(*xy(-.066,y),f'{y:g}',21,MUTED,anchor='rm')
    p.d.rectangle(xy(left,top)+xy(right,bottom),outline='#9EB1BE',width=2)
    p.label(*xy(-.07,16.76),'+y',21,MUTED,'Bold','rm')
    p.label(*xy(3.69,13.08),'+x',21,MUTED,'Bold','rm')
    g=m['geometry']
    (l,r),(lo,hi)=g['opening']['x_m'],g['opening']['y_m']
    p.d.rectangle(xy(l,hi)+xy(r,lo),fill=TINT)
    for u in (l,r):p.d.line(xy(u,hi)+xy(u,lo),fill=INK,width=4)
    for y in (lo,hi):dash(p,xy(l,y),xy(r,y),INK,3)
    for y,name in ((lo,'入口'),(hi,'出口')):p.label(*xy(l-.06,y),name,22,INK,'Medium','rm')
    p.label(*xy((l+r)/2,15.47),'狭口',29,INK,'Bold','mm')
    p.label(*xy((l+r)/2,15.29),'宽 1.061 m',21,MUTED,'Medium','mm')
    tx,ty,_=g['center']['goal']
    p.arrow(xy(tx,ty),xy(tx,ty+.24),GOAL,5,17)
    marker(p,xy(tx,ty),GOAL,11)
    p.label(*xy(1.30,16.43),'最终目标  (1.16, 16.36)',25,GOAL,'Bold')
    p.label(*xy(1.30,16.23),'车头朝 +y，两轮均未到达',22,MUTED)
    def at(key,v):
        return xy(*m['common_window'][v-706][key]['entity']['odom_xyyaw'][:2])
    for key,col in [('probe',BLUE),('sensor',TEAL)]:
        pts=[at(key,v) for v in range(725,785)]
        p.d.line(pts,fill=col,width=7,joint='curve')
    p.d.line([at('probe',v) for v in range(719,726)],fill=INK,width=8)
    p.arrow(at('probe',747),at('probe',752),BLUE,6,20)
    p.arrow(at('sensor',758),at('sensor',763),TEAL,5,18)
    p.arrow(at('sensor',734),at('sensor',740),TEAL,5,18)
    marker(p,at('sensor',725),INK,11)
    marker(p,at('sensor',784),TEAL,12)
    marker(p,at('probe',784),BLUE,11)
    p.d.line(at('sensor',784)+xy(1.85,15.04),fill=TEAL,width=2)
    p.label(*xy(1.90,15.09),'新轮到达中间点',24,TEAL,'Bold')
    p.label(*xy(1.90,14.91),'776 到位，777–784 静止',21,TEAL)
    p.d.line(at('sensor',725)+xy(1.86,14.53),fill=INK,width=2)
    p.label(*xy(1.91,14.55),'第 725 帧末次同姿',23,INK,'Bold')
    p.label(*xy(1.91,14.37),'第 726 帧实姿首次不同',21,MUTED)
    p.label(*xy(.10,14.07),'先退出',22,TEAL,'Bold')
    p.label(*xy(.10,13.91),'再倒入',22,TEAL,'Bold')
    p.d.line(xy(.55,13.93)+at('sensor',744),fill=TEAL,width=2)
    p.d.line(at('probe',784)+xy(2.80,13.82),fill=BLUE,width=2)
    p.label(*xy(3.42,14.00),'旧轮仍在绕行',23,BLUE,'Bold','rm')
    p.label(*xy(3.42,13.84),'第 784 帧',20,BLUE,'Medium','rm')
    for x,c,t in [(120,INK,'共同实迹'),(399,BLUE,'旧轮  probe01'),(740,TEAL,'新轮  sensor01')]:
        p.rule(x,1322,x+50,c,7)
        p.label(x+64,1321,t,22,c,'Bold')


def measure(p,x,y,u,v,label,c,side=1):
    p.d.line((x,y,u,v),fill=c,width=2)
    for a,b in [(x,y),(u,v)]:p.rule(a-9,b,a+9,c,3)
    p.label(x+side*16,(y+v)/2,label,23,c,'Bold','lm' if side>0 else 'rm')


def endpoint(p,m):
    p.label(1147,236,'02   车尾先入，车头仍在入口外',32,INK,'Bold')
    p.label(1148,291,'第 776–784 帧末姿   ·   原场景等比例俯视，虚线为规划包络',24,MUTED)
    g=m['geometry']
    (l,r),(lo,hi)=g['opening']['x_m'],g['opening']['y_m']
    box=g['body']['final']
    nav=g['planning']['final']
    x,y,h=box['pose']
    sy=454
    def xy(x,y):return 1330+sy*(x-l),400+sy*(hi-y)
    p.d.rectangle(xy(l,hi)+xy(r,lo),fill=TINT)
    for a in (l,r):p.d.line(xy(a,hi)+xy(a,lo),fill=INK,width=6)
    for z,t in ((hi,'出口'),(lo,'入口')):
        p.label(*xy(l-.055,z),t,25,INK,'Bold','rm')
        p.label(*xy(l-.055,z-.075),f'y = {z:.5f}',19,MUTED,'Regular','rm')
    p.label(*xy((l+r)/2,hi+.068),'净宽 1.06083 m',23,INK,'Bold','mm')
    pts=[xy(*q) for q in box['corners']]
    p.d.polygon(pts,fill='#F3F7F7')
    p.d.polygon([xy(*q) for q in box['inside_polygon']],fill='#A8DDCC')
    p.d.line(pts+pts[:1],fill=TEAL,width=5)
    pts=[xy(*q) for q in nav['corners']]
    for a,b in zip(pts,pts[1:]+pts[:1]):dash(p,a,b,VIOLET,3,14)
    for z in (lo,hi):dash(p,xy(l,z),xy(r,z),INK,3,17)
    front,rear=box['front_mid_y_m'],box['rear_mid_y_m']
    for z in (front,rear):dash(p,xy(x+.37,z),xy(r+.17,z),MUTED,2,12)
    dash(p,xy(r,hi),xy(r+.17,hi),MUTED,2,12)
    measure(p,*xy(r+.14,hi),*xy(r+.14,rear),'49.24 cm',RUST)
    p.label(*xy(r+.19,hi-.153),'车尾距出口',22,MUTED)
    p.label(*xy(x,rear-.084),'车尾   y = 15.305',22,TEAL,'Bold','mm')
    p.label(*xy(x,front+.072),'车头   y = 14.375',22,TEAL,'Bold','mm')
    p.arrow(xy(x,y),xy(x,y-.29),TEAL,7,22)
    p.label(*xy(x+.058,y-.20),'朝 −y',20,TEAL,'Bold')
    marker(p,xy(x,y),TEAL,11)
    p.d.line(xy(x,y)+xy(r+.12,y+.117),fill=TEAL,width=3)
    p.label(*xy(r+.16,y+.167),'车心入内 4.26 cm',26,TEAL,'Bold')
    p.label(*xy(r+.16,y+.068),'(1.24, 14.84) m',22,MUTED)
    p.label(*xy(r+.16,y-.135),'车尾伸入 50.76 cm',24,INK,'Bold')
    p.label(*xy(r+.16,y-.233),'车头在入口外 42.24 cm',22,MUTED)
    p.label(*xy(r+.16,y-.396),'车头距出口 1.422 m',24,RUST,'Bold')
    p.arrow(xy(l+.079,lo+.07),xy(l+.079,lo+.43),TEAL,4,15)
    p.label(*xy(l-.04,lo+.32),'倒车 +y',21,TEAL,'Bold','rm')
    p.rule(1150,1133,2316)
    p.label(1150,1181,'最窄处侧隙',25,INK,'Bold')
    p.label(1600,1181,'车身  0.93 × 0.70 m',23,TEAL,'Bold','mm')
    p.label(2090,1181,'包络  0.97 × 0.74 m',23,VIOLET,'Bold','mm')
    for j,(title,field) in enumerate([('全程连续最小值','continuous'),('最终静止姿态','final')]):
        z=1245+65*j
        p.label(1150,z,title,23,MUTED,'Medium')
        for key,u,col in [('body',1600,TEAL),('planning',2090,VIOLET)]:
            if field=='continuous':
                a,b=g[key][field]['minimum_lateral_clearance_interval_m']
                text=f'约 {a*100:.2f} cm'
                require(f'{a*100:.2f}'==f'{b*100:.2f}','clearance rounding')
            else:text=f"{100*g[key][field]['section_clearance_m']:.2f} cm"
            p.label(u,z,text,26,col,'Bold','mm')


def depth(p,m):
    p.label(77,1430,'03   第一次伸入后撤清，第二次倒入后停住',31,INK,'Bold')
    p.label(77,1488,'新轮车身伸入狭口的最大深度 / cm   ·   每个点为一次实体回读，间隔 0.1 s',23,MUTED)
    def xy(f,cm):return 146+(f-706)*27.15,1855-cm*5.55
    for i,j in [(711,732),(764,784)]:
        p.d.rectangle(xy(i,56)+xy(j,0),fill='#EAF5F1')
    for cm in range(0,51,10):
        p.d.line(xy(706,cm)+xy(784,cm),fill=GRID if cm else MUTED,width=2)
        p.label(*xy(705.28,cm),str(cm),21,MUTED,anchor='rm')
    for v in [706,711,719,725,732,740,748,756,764,770,775,784]:
        p.d.line(xy(v,0)+xy(v,-1.5),fill=MUTED,width=2)
        p.label(*xy(v,-5.2),str(v),21,MUTED,anchor='mm')
    pts=[xy(r['frame'],r['body_depth_m']*100) for r in m['common_window']]
    p.d.line(pts,fill=TEAL,width=5,joint='curve')
    for q in pts:p.dot(q,4,TEAL,TEAL,1)
    for v,x,y,t in [(725,725,34,'第 725 帧  ·  25.50 cm'),(776,770,54.4,'第 776 帧  ·  50.76 cm')]:
        marker(p,pts[v-706],TEAL,9)
        p.label(*xy(x,y),t,24,TEAL,'Bold','mm')
    dash(p,xy(775,49),xy(775,0),RUST,3,12)
    p.label(*xy(774.2,18),'车心首次入内',21,RUST,'Bold','rm')
    p.label(*xy(714,49),'车身第一次伸入',23,INK,'Bold','mm')
    p.label(*xy(714,42),'第 711–732 帧',21,MUTED,'Regular','mm')
    p.label(*xy(748,35),'第一次撤清，车心始终在外',24,INK,'Bold','mm')
    p.label(*xy(748,26),'第 764 帧车尾再次伸入',23,TEAL,'Medium','mm')
    p.label(2264,1932,'仿真帧',21,MUTED,'Medium','rm')
    p.label(80,1939,'第 774 → 775 帧，车心 y 从 14.76 m 增至 14.80 m，首次跨过入口 14.79743 m。第 776 帧再倒行 4 cm，之后连续八个间隔静止。',24,INK)


def main_page(m):
    p=Page(2400,2410)
    header(p,'倒车进入狭口  |  车心越线 4.26 cm，整车未穿过',
           '新轮到达探测中间点，距最终目标仍有 1.522 m，航向相差 180°。旧轮车心未进入，后续停在狭口右侧，距目标 2.860 m。',
           'Indoor   /   运动学闭环')
    route(p,m)
    endpoint(p,m)
    p.rule(75,1370,2315)
    depth(p,m)
    p.rule(75,1993,2315)
    for y,title,txt,txt2 in [
        (2041,'选择与执行','第 721 帧，旧轮选择绕行，新轮选择传感探测。第 725 帧两轮实姿、点云、里程和地形图仍相同。',
         '两轮均跳过近零转角。第 726 帧，旧轮前进 6 cm，新轮原地右转 0.12 rad，实姿、点云、里程与地形图首次不同。'),
        (2160,'为何停住','第 776–783 帧连续八次没有获准路径，每次有 5 项搜索耗尽预算、2 项没有候选。不能据此认定物理上无路。',
         '新轮 775 个运动间隔均有前帧授权。第 784 帧保留静止回读与里程，没有同戳地形图或导航决策。')]:
        p.label(76,y,title,26,INK,'Bold')
        p.label(356,y,txt,24,INK)
        p.label(356,y+45,txt2,23,MUTED)
    p.rule(75,2263,2315)
    p.label(76,2307,'狭口边界取自原场景网格，仅用于事后量距。侧隙只在入口至出口之间计算，按相邻姿态直移或原地转动求连续界。未验证轮地接触动力学。',22,MUTED)
    p.label(76,2354,'来源   indoor_door_probe01  /  indoor_door_sensor01   ·   共同核对 784 帧实体与 783 对导航回执。软件构建有差异，本图为离线核验。',22,MUTED)
    p.save('door_sensor')


def crosscheck(m):
    run=read(OUT/'sensor_run.json')
    act=read(OUT/'sensor_actions.json')
    a=run['comparison']
    z=act['comparison']['first_difference_v']
    require(a['paired_frames']==784 and a['paired_navigation_frames']==783 and
            a['first_different_command_source_version']==z['command_for_next_frame']==725 and
            a['first_material_difference_frame']['decision']==z['strategy']==721 and
            a['first_material_difference_frame']['sensor']==z['motion_into_frame']==726 and
            all(q['equal'] for q in a['prefix_checks'].values()) and act['complete'],'comparison')
    for name in ('probe','sensor'):
        r=run[name]
        root=OLD if name=='probe' else NEW
        for file,expected in r['input_sha256'].items():
            require(digest(root/file)==expected,'archive mismatch '+file)
        x=act['runs'][root.name]
        require(r['finished'] and not r['checks']['arrived'] and not r['checks']['body_passed'] and
                r['checks']['matched_moving_steps']==r['checks']['moving_steps'] and
                r['checks']['terminal_stationary'] and r['checks']['entities']==x['counts']['entity'] and
                r['checks']['navigation_reports']==x['counts']['decisions'] and
                len(r['frames'])==len(x['frames'])+1,'arm '+name)
        for q in m['common_window']:
            v=q['frame']
            f=r['frames'][v-1]
            e=q[name]['entity']
            require(e['cloud_sha256']==f['cloud_sha256'] and
                    e['odom_xyyaw']==f['odom_xyyaw'] and e['turn_rad']==f['turn_rad'] and
                    e['signed_m']==f['signed_m'] and f['has_nav']==bool(q[name]['decision']),
                    'frame '+name+str(v))
            if v>1:
                after=x['frames'][v-2]['execution']
                require(e['signed_m']==after['command_signed_m'] and e['turn_rad']==after['command_turn_rad'] and
                        after['frame']==v and dist(e['odom_xyyaw'],after['actual_pose'])<1e-8,'action')
    sr=act['runs'][NEW.name]
    obs=sr['observations']
    w=sr['wire']
    require(w['decoded_paths']==w['decoded_statuses']==783 and w['empty_paths']==8 and
            w['poses']==12892 and sr['frames'][724]['execution']['selected_index']==2 and
            run['sensor']['checks']['stationary_readback_range']==[777,784] and
            run['sensor']['checks']['moving_steps']==775 and
            obs['paired_first_fresh']['shared_by_both_runs'] and
            obs['paired_first_fresh']['ht_sha256']==m['grid']['crops'][724]['ht_sha256'],'wire')
    for k,n in zip('ABCDE',('predicted_unknown','sensor_reader','old_route_gate','direction_reader','last_approved_reader')):
        for row in obs['tracks'][n]:
            u=m['grid']['samples'][row['frame']][k]
            require(row['score']==u['s6'] and row['grid_ij']==u['native_ij']
                    and all(u[f]==v for f,v in row['flags'].items()),'cell '+n)
    require(round(m['grid']['samples'][776]['E']['s6'],6)==.876763 and
            len(obs['summary']['predicted_unknown']['fresh_frames'])==9 and
            round(obs['sensor_progress']['actual_distance_m'],6)==1.658885,'terminal cell')
    m['audits']={name:run[name]['checks'] for name in ('probe','sensor')}
    m['first_material']=a['first_material_difference_frame']
    m['wire']={k:w[k] for k in ('decoded_paths','decoded_statuses','poses','empty_paths','zip_sha256')}
    m['witnesses']={k:obs[k] for k in ('next_reverse_boundary','sensor_progress','paired_first_fresh','direction_withdrawal')}
    for name in ('sensor_run','sensor_actions'):
        path=OUT/(name+'.json')
        m['source_sha256'][str(path.relative_to(WS))]=digest(path)


def maps_page(m):
    p=Page(2400,2120)
    header(p,'预测格收到了新回波，继续倒车所需的方向分仍缺失',
           '两轮在第 724 帧都测到了预测格，当时地形图逐字节相同。第 726 帧运动才开始不同，无法把这次命中归于新策略。',
           'Indoor   /   原始地形图')
    for x,c,t in zip((79,475,840,1234,1609,1996),PALETTE,
                     ('无支撑且无否决','有支撑，方向缺分','s6 ≥ 0.50','s6 < 0.50','当前否决，非硬障','硬障标记')):
        p.key(x,235,c,t,22)
    p.label(78,292,'每格 4 cm，右为 +x，上为 +y。蓝线为当帧车身，蓝点为车心。深色虚线为事后量取的狭口边界。',23,MUTED)
    x0,x1,y0,y1=BBOX
    for j,(v,title) in enumerate([(721,'新轮改选探测'),(724,'两轮同时观测到 A'),(776,'新轮抵达中间点')]):
        left=121+j*769
        top=425
        size=640
        def xy(x,y):
            return left+(x/.04-x0+.5)*8,top+(y1-y/.04+.5)*8
        p.label(left+size/2,361,f'第 {v} 帧   ·   {title}',28,INK,'Bold','mm')
        crop=m['grid']['crops'][v]
        a=np.array([rgb(c) for c in PALETTE],dtype='uint8')[np.array(crop['north_up'])]
        image=Image.fromarray(a).resize((size,size),getattr(Image,'Resampling',Image).NEAREST)
        p.im.paste(image,(left,top))
        p.d.rectangle((left-1,top-1,left+size,top+size),outline='#9AAFBA',width=2)
        for x in (.5,1,1.5,2,2.5,3):
            u=xy(x,14)[0]
            p.d.line((u,top+size,u,top+size+7),fill=MUTED,width=2)
            p.label(u,top+size+28,f'{x:g}',20,MUTED,anchor='mm')
        for y in (14,14.5,15,15.5,16,16.5):
            z=xy(1,y)[1]
            p.rule(left-7,z,left,MUTED)
            p.label(left-11,z,f'{y:g}',20,MUTED,anchor='rm')
        p.label(left-14,top-20,'y / m',20,MUTED,'Medium','rm')
        p.label(left+size+8,top+size+28,'x / m',20,MUTED,'Medium','lm')
        (l,r),(lo,hi)=m['geometry']['opening']['x_m'],m['geometry']['opening']['y_m']
        for x in (l,r):dash(p,xy(x,lo),xy(x,hi),INK,3,15)
        for y in (lo,hi):dash(p,xy(l,y),xy(r,y),INK,3,15)
        root=m['common_window'][v-706]['sensor']['entity']['odom_xyyaw']
        corners=geometry(root,BODY,m['geometry']['opening'])['corners']
        pts=[xy(*z) for z in corners]
        p.d.line(pts+pts[:1],fill=BLUE,width=4)
        marker(p,xy(*root[:2]),BLUE,8)
        for k,c,textpos in [('A',VIOLET,(2.35,16.70)),('B','#172F41',(.55,14.47)),('C',RUST,(2.05,14.11))]:
            x,y=m['grid']['keys'][k]
            u,z=xy(x*.04,y*.04)
            tx,ty=xy(*textpos)
            p.d.line((u,z,tx,ty),fill=BG,width=5)
            p.d.line((u,z,tx,ty),fill=c,width=3)
            p.d.rectangle((u-6,z-6,u+6,z+6),fill=BG)
            p.d.rectangle((u-5,z-5,u+5,z+5),outline=c,width=2,fill=PALETTE[a_class(crop,x,y)])
            p.dot((tx,ty),18,c,BG,2)
            p.label(tx,ty,k,21,BG,'Bold','mm')
        for row,(k,c,note) in enumerate([('A',VIOLET,['尚无实测','新回波，仍缺分','新回波，仍缺分'][j]),
             ('B',INK,'有实测，方向缺分'),('C',RUST,'s6 = %.6f'%m['grid']['samples'][v]['C']['s6'])]):
            p.label(left+48,1151+row*46,k,23,c,'Bold')
            p.label(left+113,1151+row*46,note,23,c,'Medium')
    p.rule(75,1299,2317)
    p.label(77,1350,'哪些格子变了',29,INK,'Bold')
    p.label(502,1353,'按世界格索引追踪同一位置   ·   第 721–783 帧，浅灰为没有新回波，实色为当帧 fresh 标记',22,MUTED)
    def tx(v):return 505+(v-721)*28.66
    for v in (721,724,729,735,743,749,754,760,767,776,783):
        p.label(tx(v),1413,str(v),20,MUTED,'Medium','mm')
    for j,(k,t,c) in enumerate([('A','预测未知格  (45, 418)',VIOLET),('B','继续倒车读格  (31, 360)',INK)]):
        y=1467+j*67
        p.label(78,y,k,25,c,'Bold')
        p.label(126,y,t,23,c,'Medium')
        for v in range(721,784):
            u=tx(v)
            p.d.rectangle((u-12,y-15,u+12,y+15),fill=c if m['grid']['samples'][v][k]['fresh'] else '#DDE6EB')
    p.label(78,1613,'A',26,VIOLET,'Bold')
    p.label(128,1613,'第 721–776 帧有 9 帧新回波。首次命中早于运动分叉，到第 783 帧仍没有有效方向分数。',24,INK)
    p.label(78,1674,'B',26,INK,'Bold')
    p.label(128,1674,'改选时已有地面支撑，第 721–783 帧没有新回波或有效方向分。第 776 帧若沿原朝向再倒一格，新增读格正是 B。',24,INK)
    p.label(78,1735,'C',26,RUST,'Bold')
    p.label(128,1735,'原探测段的读格 (32, 354) 在第 719–721 帧从 0.503119 降至 0.499612，低于 0.50。此格有分，与 A、B 的缺分不同。',24,INK)
    p.rule(75,1795,2317)
    p.label(78,1850,'停车时能确认什么',27,INK,'Bold')
    p.label(476,1850,'第 776 帧已执行扫体 494 格全有实测支撑。原路径末端读格 (31, 359) 的 s6 为 0.876763，与 B 相邻。',24,INK)
    p.label(476,1903,'继续倒行 4 cm 只作离线读格核对，现场没有下发这一步。连续八次未获核准，回执没有列出唯一原因。',23,MUTED)
    p.rule(75,1952,2317)
    p.label(78,2000,'图中 s6 为朝 −y 的方向评分，仅按当帧有效值分类。实测由 me 标记，新回波由 fresh 标记，缺分不记为零。累计实测至第 783 帧为 93.0528 m²。',22,MUTED)
    p.label(78,2056,'来源   indoor_door_sensor01   ·   三幅图取自对应帧原始 HT，未用历史层回填。第 724 帧与 probe01 的原始 HT 散列相同。第 784 帧没有 HT。',22,MUTED)
    p.save('door_sensor_maps')


def a_class(crop,x,y):
    return crop['north_up'][BBOX[3]-y][x-BBOX[0]]


def main(recheck):
    if recheck:
        from sensor_run import audit as run
        from sensor_actions import audit as actions
        from sensor_geometry import audit as geo
        for name,fn in [('sensor_run',run),('sensor_geometry',geo),('sensor_actions',actions)]:
            data=fn()
            report=OUT/(name+'.json')
            if report.exists():
                require(json.loads(json.dumps(data,allow_nan=False))==read(report),'saved archive report differs '+name)
            else:write(report,data)
            print('verified',name,flush=True)
    m=gather()
    crosscheck(m)
    main_page(m)
    maps_page(m)
    m['png_sha256']={n:digest(OUT/n) for n in ['door_sensor.png','door_sensor_maps.png']}
    write(OUT/'door_sensor.json',m)


if __name__=='__main__':main('--recheck' in sys.argv)
