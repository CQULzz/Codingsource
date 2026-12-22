"""Indoor391 v31b. Only draw a closed single-arm process, no historical imputation."""
from itertools import groupby
from math import dist
import sys,json
from draw import OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from indoor391_v31b_run import run,write,digest

NAVY='#133E61'
OP={'stop':'#92A0AA','forward':BLUE,'reverse':PURPLE,'left':TEAL,'right':AMBER}


def map_panel(p,rows,g):
    xb=(-3.65,21.15);yb=(-3.56,6.36)
    xy,b,s=equal_xy_transform(xb,yb,145,316,1930,772)
    l,t,r,d=b
    pts=[q['pose'][:2] for q in rows]+[q['raw'][:2] for q in g]+[q['prefix'][:2] for q in g if q['prefix']]
    check=check_xy_fit(pts+[(x,y) for x in (-3,3) for y in (-3,3)],xb,yb,b,xy,18)
    p.d.rectangle(b,fill='#F4F8FA',outline=FRAME,width=2)
    for x in range(-2,21,2):
        a=xy(x,0)[0];p.d.line((a,t,a,d),fill=GRID,width=1);p.label(a,d+28,str(x).replace('-','−'),22,MUTED,'Regular','mm')
    for y in range(-3,7):
        v=xy(0,y)[1];p.d.line((l,v,r,v),fill=GRID,width=1);p.label(l-14,v,str(y).replace('-','−'),22,MUTED,'Regular','rm')
    p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline='#91A6B0',width=4)
    p.label(*xy(0,-2.23),'3 m 先验圈',23,MUTED,'Medium','mm')
    route=[xy(*f['pose'][:2]) for f in rows]
    p.d.line(route,fill=BLUE,width=9,joint='curve')
    for j in (78,153,203,285,360):
        p.arrow(route[j-8],route[j],BLUE,5,21)
    for q in g:
        x,y=xy(*q['prefix'][:2])
        p.d.rectangle((x-6,y-6,x+6,y+6),fill=TEAL,outline='white',width=2)
    for q in g:
        p.dot(xy(*q['raw'][:2]),7,AMBER,'white',2)
    p.dot(route[0],10,INK);p.dot(route[-1],11,BLUE)
    p.label(*xy(0,-.60),'起点',24,INK,'Medium','mm')
    def call(pos,text,shift,color):
        x,y=xy(*pos);a,b=shift
        p.d.line((x,y,x+a*.67,y+b*.68,x+a*.9,y+b*.68),fill=color,width=2)
        p.label(x+a,y+b,text,23,color,'Bold','mm')
    for k,label,shift in [(5,'前七组近乎重合',(-23,-107)),(225,'v225',(-67,-68)),(350,'v350',(-108,-47)),(355,'v355',(-93,-48))]:
        call(g[k//5-1]['raw'][:2],label,shift,AMBER)
    call(rows[-1]['pose'][:2],'末车心 (12.32, 0.96) m',(-60,-118),BLUE)
    p.label(*xy(1.5,5.55),'TARE 每五扫发布一次路点，Scout 只授权当帧可核验的前缀。',28,INK,'Bold')
    p.label(*xy(1.5,4.79),'78 组对应 71 个离散目标。v40 原始路点首次移动超过 1 cm，v45 离散目标才变。',24,INK)
    p.label(*xy(1.5,4.12),'v220 → v225、v350 → v355 的原始路点分别跳变 2.056 m、6.461 m。',24,INK)
    p.label(*xy(4.15,-1.50),'车心与整车分别在 v97、v108 首次离圈。已驶扫体最后一次依赖先验为 v53。',24,INK)
    p.label(*xy(4.15,-2.32),'末车心距末组换算目标 7.998 m。未记录抵达原路点，也没有前缀到达回执。',24,INK)
    return check


def trace(p,frames):
    left=145;right=2070;top=1323;bottom=1660
    x=lambda t:left+(right-left)*t/39
    y=lambda n:bottom-(bottom-top)*n/110
    for t in (0,5,10,15,20,25,30,35,39):
        u=x(t);p.d.line((u,top,u,bottom),fill=GRID,width=1);p.label(u,bottom+29,str(t),22,MUTED,'Regular','mm')
    for a in (0,25,50,75,100):
        v=y(a);p.rule(left,v,right,GRID,1);p.label(left-15,v,str(a),22,MUTED,'Regular','rm')
    p.d.line([(x(f['t_s']),y(f['measured_m2'])) for f in frames],fill=TEAL,width=6,joint='curve')
    p.dot((left,y(frames[0]['measured_m2'])),8,TEAL);p.dot((right,y(frames[-1]['measured_m2'])),9,TEAL)
    p.label(left+20,y(37),'3.8112 m²',23,TEAL,'Bold')
    p.label(right-10,y(84),'103.5792 m²',25,TEAL,'Bold','rm')
    p.label(left+15,top+19,'实测面积 / m²',23,MUTED,'Medium')
    p.label(2078,1772,'仿真经过时间 / s',22,MUTED,'Medium','rm')
    for name,group in groupby(frames[:-1],key=lambda q:q['outgoing']['kind']):
        a=list(group)
        p.d.rectangle((round(x(a[0]['t_s'])),1715,round(x(a[-1]['t_s']+.1))-1,1733),fill=OP[name])
    for j,(k,z) in enumerate([('stop','等待'),('forward','前进'),('left','左转'),('right','右转')]):
        p.key(145+j*155,1772,OP[k],z,22)


def refresh(data):
    m=data['metrics'];seq=data['frames'];g=data['groups'];p=Sheet(2160,2150)
    require(m['moves']==dict(stop=4,forward=308,left=37,right=41) and len(g)==78 and len(seq)==391
        and g[0]['raw']==g[1]['raw'] and len({tuple(z['dispatch_key']) for z in g})==71 and
        m['first_jump_v']==40 and m['first_changed_key']==45 and m['last_translation_readback']==385
        and m['arrivals']==0 and m['reverse_m']==0 and data['shutdown']['codes']==dict(terrain=-6,extended=-6,native=0)
        and not data['paired'] and not any(q['finished'] for q in g),'single arm captions')
    header(p,'Indoor391  |  五扫刷新组实驶 12.615 m，未倒车',
        'TARE 提供路点，Scout 规划前缀并控制车辆。39.0 s 内有 391 次同戳观测与 390 个控制间隔，v391 仅确认终态，没有追加动作。',
        '闭环仿真  ·  单组核验',TEAL)
    p.label(75,250,'01   上游路点与实驶轨迹',33,INK,'Bold')
    p.dot((767,250),8,AMBER);p.label(790,250,'TARE 原始路点',24,INK)
    p.key(1080,250,TEAL,'五扫时 Scout 授权前缀终点',24)
    p.rule(1490,250,1540,BLUE,7);p.label(1552,250,'车心实驶',24,INK)
    p.label(2085,250,'x 向右、y 向上，单位 m',23,MUTED,'Medium','rm')
    fit=map_panel(p,seq,g)
    p.rule(75,1161,2085)
    p.label(75,1214,'02   历史实测面积与逐步动作',33,INK,'Bold')
    p.label(2085,1214,'新增 99.7680 m²   ·   梯形积分 2,454.01672 m²·s   ·   单次仿真，未做配对',24,TEAL,'Bold','rm')
    p.label(75,1270,'初始等待 0.4 s，此后 386 个间隔均有授权。308 次前进、78 次原地转向。最长连续不平移为 0.9 s，最长连续无新增为 0.4 s。',25,INK)
    trace(p,seq)
    p.label(868,1772,'v385 至末帧车心不再平移，5 次右转后 1 次左转，后续未观测。',23,MUTED)
    p.rule(75,1824,2085)
    p.label(75,1875,'03   同一路点得到不同前缀',32,INK,'Bold')
    p.label(2085,1876,'v5 与 v10 的 TARE 原始路点均为 (8.8725, 0.3000) m',24,AMBER,'Bold','rm')
    p.label(75,1932,'v5   Scout 前缀指向 (0.80, 0) m，v6 回读前进 4 cm。v10 前缀改指 (1.56, 0.12) m，v11 回读原地左转 0.12 rad。',25,INK)
    p.label(75,1983,'原生传感输入取扫首，Scout 在扫尾同戳决策。按扫描索引、点云摘要和派发区间核对路点。两类地形回执各有 9 帧比扫首早 1 ns。',23,MUTED)
    p.label(75,2035,'原生规划器退出码 0。两个地形进程在关停时报告上下文失效，退出码均为 −6。全部进程已回收，终态封存通过。',23,RED,'Medium')
    p.label(75,2090,'来源   sim77 / tare39_v31brefresh    ·    面积为 4 cm 世界格的历次实测并集，未计入先验    ·    结果只描述这次选点与跟踪组合。',23,MUTED)
    name='indoor391_v31b_refresh';p.save(name)
    write(OUT/(name+'_layout.json'),dict(map=fit,text_boxes=len(p.labels),size=p.im.size,
          png_sha256=digest(OUT/(name+'.png')),json_sha256=digest(OUT/(name+'.json'))))


if __name__=='__main__':
    if '--recheck' in sys.argv:run('refresh')
    refresh(json.loads((OUT/'indoor391_v31b_refresh.json').read_bytes()))
