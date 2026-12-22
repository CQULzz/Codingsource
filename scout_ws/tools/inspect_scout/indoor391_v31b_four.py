"""Published v31b Indoor comparison. Plot only signed, released, registered arms."""
import sys
from math import cos,sin
from draw import OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from indoor391_v31b_compare import NAME,compare,ARMS,run,write,digest

MODES=list(ARMS)
NAMES=('五扫刷新','同格保留','保留到首次平移','Scout 选点')
COLS=('#55667D','#067766','#B05B09','#214EC2')
MOVES=dict(forward='#477997',left='#DD9C37',right='#DD9C37',stop='#C8D4DC',reverse='#842B83')
TICKS=(0,5,10,15,20,25,30,35,39)
LEFT,RIGHT=316,2071

def tx(t):return LEFT+(RIGHT-LEFT)*t/39

def top_chart(p,s,arms):
    p.label(75,249,'01   累计实测面积与实际运动',34,INK,'Bold')
    p.label(2080,249,'4 cm 世界格按历次实测去重  ·  起点 3 m 先验不计面积  ·  等待也计入积分',25,MUTED,anchor='rm')
    p.label(74,321,'实测面积 / m²',26,INK,'Medium')
    for i,x in enumerate((340,723,1106,1610)):
        if i==2:
            for j in range(3):p.rule(x+25*j,320,x+25*j+14,COLS[i],7)
        else:p.rule(x,320,x+65,COLS[i],7)
        p.label(x+84,320,NAMES[i],28,COLS[i],'Bold')
    a,b=377,896
    def ty(area):return b-(b-a)*area/120
    for v in range(0,121,20):
        y=ty(v);p.rule(LEFT,y,RIGHT,GRID,2)
        p.label(LEFT-24,y,v,25,MUTED,anchor='rm')
    for s0 in TICKS:
        x=tx(s0);p.d.line((x,a,x,b),fill=GRID,width=2)
        p.d.line((x,986,x,1163),fill=GRID,width=2)
        p.label(x,1200,s0,26,MUTED,anchor='mm')
    p.d.rectangle((LEFT,a,RIGHT,b),outline=FRAME,width=2)
    for i in (0,1,3,2):
        f=arms[MODES[i]]['frames']
        pts=[(tx(q['t_s']),ty(q['cells']/625)) for q in f]
        require(len(pts)==391 and all(LEFT<=x<=RIGHT and a<=y<=b for x,y in pts),'area outside axes')
        # A dashed line on the measured segments only, without shifting coincident samples.
        if i==2:
            for j in range(0,390,7):p.d.line(pts[j:j+5],fill=COLS[i],width=6,joint='curve')
        else:p.d.line(pts,fill=COLS[i],width=8 if i==0 else 6,joint='curve')
    p.label(373,449,'五扫刷新和保留到首次平移',25,INK,'Medium')
    p.label(373,493,'前 23.4 s 的实测面积完全相同',25,MUTED)
    p.label(76,949,'实际动作',26,INK,'Medium')
    for x,c,label in [(345,'forward','前进'),(590,'left','原地转向'),(920,'reverse','倒车'),(1160,'stop','等待或到站确认')]:
        p.key(x,948,MOVES[c],label,24)
    p.label(2071,949,'每格 0.1 s，按下一帧回读核对',24,MUTED,anchor='rm')
    for i,k in enumerate(MODES):
        y=1003+47*i
        p.label(LEFT-24,y,NAMES[i],24,COLS[i],'Bold','rm')
        f=arms[k]['frames']
        for q,r in zip(f,f[1:]):
            p.d.rectangle((round(tx(q['t_s'])),y-15,round(tx(r['t_s']))-1,y+15),fill=MOVES[q['outgoing']['kind']])
    p.label(76,1200,'仿真时间 / s',25,MUTED,'Medium')
    p.rule(75,1254,2085)

def maps(p,s,arms):
    p.label(75,1309,'02   车心实际轨迹',34,INK,'Bold')
    p.label(2080,1309,'世界坐标 / m    +x 向右，+y 向上    ·    灰圈为 3 m 先验边界    ·    箭头示末朝向    ·    紫色为倒车',25,MUTED,anchor='rm')
    tests={}
    for i,k in enumerate(MODES):
        f=arms[k]['frames'];c=COLS[i]
        l=104+507*i
        p.label(l+223,1370,NAMES[i],27,c,'Bold','mm')
        xb=(-3.8,15.4);yb=(-3.8,3.8)
        xy,box,scale=equal_xy_transform(xb,yb,l,1413,451,180)
        x0,y0,x1,y1=box
        pts=[q['pose'][:2] for q in f];allpts=pts+[(a,b) for a in (-3,3) for b in (-3,3)]
        if i==3:allpts+=[z['goal'][:2] for z in s['scout_dispatches']]
        x,y,yaw=f[-1]['pose'];tip=x+.9*cos(yaw),y+.9*sin(yaw)
        tests[k]=dict(box=box,xb=xb,yb=yb,**check_xy_fit(allpts+[tip],xb,yb,box,xy,12))
        for v in (0,4,8,12):
            u=xy(v,0)[0];p.d.line((u,y0,u,y1),fill=GRID,width=1)
            p.label(u,y1+24,v,21,MUTED,anchor='mm')
        for v in (-3,0,3):
            u=xy(0,v)[1];p.rule(x0,u,x1,GRID,1)
            p.label(x0-10,u,v,20,MUTED,anchor='rm')
        p.d.rectangle(box,outline=FRAME,width=2)
        p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline='#7A8E98',width=3)
        p.d.line([xy(*q) for q in pts],fill=c,width=6,joint='curve')
        for j,q in enumerate(f[:-1]):
            if q['outgoing']['kind']=='reverse':
                p.d.line([xy(*pts[j]),xy(*pts[j+1])],fill=MOVES['reverse'],width=7)
        p.dot(xy(0,0),7,INK,BG,2)
        if i==3:
            for z in s['scout_dispatches']:
                q=xy(*z['goal'][:2])
                if z['arrival_v'] is None:p.dot(q,10,BG,RED,4)
                else:p.dot(q,7,TEAL,BG,2)
        p.arrow(xy(x,y),xy(*tip),INK,4,13)
        p.dot(xy(x,y),6,INK,BG,1)
    p.label(76,1679,'Scout 到达 4 站（绿点）。第 5 站（红圈）原估需 119 步，余 77 步。最后 59 步连续倒车，截止时车心距该站 2.12 m。',26,INK,'Medium')
    p.rule(75,1735,2085)
    return tests

def table(p,s,arms):
    p.label(75,1790,'03   39 秒终值与时间积分',34,INK,'Bold')
    p.label(2081,1790,'积分用 390 个相邻观测区间按梯形法计算    ·    整车离圈按 0.93 × 0.70 m 车体计算',24,MUTED,anchor='rm')
    cols=(77,577,912,1168,1400,1635,2070)
    for i,(x,t) in enumerate(zip(cols,('选点与交接方式','终值 / m²','积分 / (m²·s)','实驶 / m','倒车 / m','整车离圈 / s','截止时的运动'))):
        p.label(x,1860,t,24,MUTED,'Medium','rm' if i else 'lm')
    p.rule(76,1891,2084,FRAME)
    for i,k in enumerate(MODES):
        y=1928+61*i;q=s['totals'][k]
        texts=(NAMES[i],f"{q['end_m2']:.4f}",f"{q['integral']:.5f}",f"{q['metres']:.3f}",
            f"{q['reverse']:.3f}",f"{(q['body_out']-1)/10:.1f}",
            ('原地转动 0.6 s','原地往复转动 2.6 s','末两步前进','朝西南，向东北倒车')[i])
        for j,(x,t) in enumerate(zip(cols,texts)):
            best=(j==1 and i==3 or j==2 and i==1)
            if best:p.d.rectangle((x-230,y-25,x+12,y+26),fill='#E4F3EE' if i==1 else '#E6EDF9')
            p.label(x,y,t,28 if j<6 else 25,COLS[i] if best or j==0 else INK,
                    'Bold' if j==0 or best else 'Regular','rm' if j else 'lm')
        p.rule(76,y+31,2084,GRID,1)
    delta=s['registered_differences']['first_translation minus refresh']
    p.label(76,2198,'预登记主比较',27,INK,'Bold')
    p.label(317,2198,f"保留到首次平移相对五扫刷新，面积积分增加 {delta['integral_m2_s']:.5f} m²·s，终值增加 {delta['last_m2']:.4f} m²。",27,INK,'Medium')
    p.label(76,2252,'三组 TARE 的上游局部路径在实发控制分开前已有差异。每组只运行一次，无法把差异单独归因于交接方式。',25,MUTED)
    p.label(76,2302,'四组起始位姿、点云摘要、HT 与里程原文一致。前三组开头 4 步等待，Scout 首步前进，5 次选点均未采用双段路径。',25,MUTED)
    p.label(76,2352,'四组均完成 391 次观测与 390 个控制间隔，终帧仅签收。TARE 规划器退出码为 0，两项地形进程关停时报错（−6），均已回收。',25,MUTED)

def draw(s,arms):
    require(s['ranking']['integral'][0]==MODES[1] and s['ranking']['end_m2'][0]==MODES[3]
        and s['refresh_and_first_equal_area_through_v']==235 and
        [a['metrics']['approved'] for a in arms.values()]==[386,386,386,390] and
        [a['metrics']['no_translation']['runs'][-1]['intervals'] for a in list(arms.values())[:2]]==[6,26]
        and s['scout_dispatches'][-1]['v']==314 and s['scout_dispatches'][-1]['ticks']==119
        and round(arms[MODES[3]]['metrics']['final_goal_distance_m'],2)==2.12
        and all(f['outgoing']['kind']=='forward' for f in arms[MODES[2]]['frames'][-3:-1]),
        'caption evidence')
    p=Sheet(2160,2417)
    header(p,'39 秒末 Scout 实测面积最大，同格保留的时间积分最高',
        '前三组均由 TARE 每五扫提供路点，第四组由 Scout 选点。四组共用 Scout 规划、授权与控制。','Indoor 闭环仿真  /  v31b',TEAL)
    top_chart(p,s,arms)
    checks=maps(p,s,arms)
    table(p,s,arms)
    p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(sha256={NAME+suffix:digest(OUT/(NAME+suffix)) for suffix in ('.json','.png')},
        page=p.im.size,labels=len(p.labels),text_bounds_and_collisions='pass',map_checks=checks,
        timing=dict(first_s=0,last_s=39,samples_per_arm=391,movements_per_arm=390,terminal_command=False)))

if __name__=='__main__':
    if '--recheck' in sys.argv:
        for mode in ARMS:run(mode)
    draw(*compare())
