"""Render only the independently checked frozen simulation. Use --recheck to read both CDR archives."""
from math import cos,sin,atan2,pi,hypot,dist
from itertools import groupby
import json,sys
from draw import OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME,PALE
from frontier_plot import equal_xy_transform,check_xy_fit
from tunnel193_run import ARMS,run,write,load,digest

NAMES=['路网基线','路网修补','直接 Hybrid A*','全格 A*']
LABELS=['路网基线与修补','直接 Hybrid A*','全格 A*']
FACES=[ARMS[j] for j in (0,2,3)]
COL={'reverse':PURPLE,'forward':TEAL,'left':BLUE,'right':AMBER,'stop':'#84929D'}
GOLD='#915200'
CIRCLE='#869BA8'


def box(p,xy,b,xt,yt):
    l,t,r,d=b
    p.d.rectangle(b,fill='#F4F8FA')
    for x in xt:
        u=xy(x,0)[0]
        p.d.line((u,t,u,d),fill=GRID,width=1)
        p.label(u,d+26,str(x).replace('-','−'),21,MUTED,'Regular','mm')
    for y in yt:
        v=xy(0,y)[1]
        p.d.line((l,v,r,v),fill=GRID,width=1)
        p.label(l-13,v,str(y).replace('-','−'),21,MUTED,'Regular','rm')
    p.d.rectangle(b,outline=FRAME,width=2)


def card(p,a,i):
    x=75+i*684; f=a['frames'];m=a['metrics']
    name=LABELS[i];xb=(-8.7,3.65);yb=(-3.55,3.9)
    xy,b,s=equal_xy_transform(xb,yb,x+42,355,598,365)
    l,t,r,d=b
    test=check_xy_fit([q['pose'][:2] for q in f]+[m['end'][:2]]+[(u,v) for u in (-3,3) for v in (-3,3)],
                      xb,yb,b,xy,14)
    p.label(x,310,name,30,INK,'Bold');p.label(x+636,310,f"实驶 {m['distance_m']:.3f} m",25,INK,'Medium','rm')
    box(p,xy,b,[-8,-6,-4,-2,0,2],[-3,-2,-1,0,1,2,3])
    p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline=CIRCLE,width=3)
    for gear in ('reverse','forward'):
        for mode,g in groupby(f,key=lambda a:a['mode']):
            if mode!=gear:continue
            rows=list(g);u=xy(*rows[0]['pose'][:2]);v=xy(*rows[-1]['after'][:2])
            p.d.line((u,v),fill=COL[gear],width=9 if gear=='forward' else 7)
            if dist(u,v)>32:
                pt=lambda t:tuple(a+(b-a)*t for a,b in zip(u,v))
                p.arrow(pt(.30),pt(.68),COL[gear],4,18)
    p.dot(xy(0,0),9,INK)
    p.arrow(xy(.14,0),xy(.92,0),INK,4,13)
    p.label(*xy(.5,-.65),'起点',21,INK,'Medium','mm')
    q=xy(*m['end'][:2]);p.dot(q,10,RED)
    p.label(*xy(-7.65,1.42),'终点',21,RED,'Medium','mm')
    pivot=f[[202,210,178][i]]['pose']
    p.dot(xy(*pivot[:2]),7,AMBER)
    px,py=xy(*pivot[:2]);p.d.line((px,py+9,px,py+54),fill=AMBER,width=2)
    p.label(px,py+77,['v203','v211','v179'][i],22,AMBER,'Bold','mm')
    p.label(*xy(-5.47,-1.41),['先倒至 x = −6.72 m','倒至 x = −5.76 m','倒至 x = −5.76 m'][i],23,INK,'Medium','mm')
    p.label(*xy(-5.47,-2.26),['右转 45° 后斜倒','右转 45° 再左转 18.4°','右转 26.6° 后斜倒'][i],22,MUTED,'Regular','mm')
    p.label(x+638,d+26,'x / m',20,MUTED,'Medium','rm')
    p.label(x,790,f"倒行 {m['reverse_m']:.3f} m  ·  前进 {m['forward_m']:.2f} m  ·  累计转角 {m['abs_turn_deg']:.1f}°",24,INK,'Medium')
    e=m['exits'];q=m['last_prior_v']
    p.label(x,838,f"回读扫体末用先验 v{q['incoming_prior']}   ·   车心 / 整车离圈 v{e['centre_m']} / {e['body_m']}",22,MUTED)
    return test


def draw(data):
    p=Sheet(2160,1890)
    arms=data['arms'];pairs=data['pairs']
    require(sum(a['metrics']['reports'] for a in arms.values())==978 and
            all(a['metrics']['last_prior_v']['plan_prior_gates']==52 for a in arms.values())
            and not arms['repair']['metrics']['repair_attempts'] and
            pairs['baseline__full_grid']['first']['path']==131 and pairs['baseline__full_grid']['first']['command']==179
            and pairs['baseline__direct_hybrid']['first']['command']==28,'figure scope')
    header(p,'Tunnel193  |  四组都到达同一目标，实驶以倒车为主',
           '车头起初朝 +x，从原点向西倒车。四组均在 (−7.68, 2.88) m、朝向 −45° 连续静止两次。基线与修补全程同轨，修补未触发。',
           '闭环仿真  ·  离线核验',TEAL)
    p.label(75,248,'01   车心实驶轨迹',34,INK,'Bold')
    p.label(2080,249,'世界坐标  ·  +x 向右、+y 向上（m）    灰圈为起点 3 m 先验    紫色倒行、绿色前进，彩色箭头指移动方向',23,MUTED,'Medium','rm')
    maps=[card(p,arms[k],i) for i,k in enumerate(FACES)]
    p.rule(75,883,2085)
    p.label(75,932,'02   实发动作的首次分歧',34,INK,'Bold')
    for x,key,title in zip((1050,1240,1425,1610,1790),COL,('倒行','前进','左转','右转','静止')):
        p.key(x,932,COL[key],title,23)
    x0=333;scale=5.72
    for i,k in enumerate(FACES):
        y=1018+i*59;a=arms[k];f=a['frames']
        p.label(75,y,LABELS[i],24,INK,'Medium')
        for mode,rows in groupby(f,key=lambda z:z['mode']):
            r=list(rows);u=x0+(r[0]['v']-1)*scale;v=x0+r[-1]['v']*scale
            p.d.rectangle((round(u),y-14,round(v)-1,y+14),fill=COL[mode])
        p.label(2085,y,f"{len(f)} 步  /  {len(f)/10:.1f} s",23,INK,'Medium','rm')
    for v in (28,131,179):
        x=x0+(v-1)*scale
        p.d.line((x,994,x,1157),fill=INK,width=2)
        p.label(x,980,'v'+str(v),22,INK,'Bold','mm')
    p.label(75,1198,'v28   直接 Hybrid A* 继续倒 4 cm，另三组右转 0.12 rad。v29 起观测分开。绿色短段是前进，路网和全格仅前进 12 cm，随后原路倒回。',24,INK)
    p.label(75,1244,'v131   基线与全格的路径先分开，随后 48 条实发动作相同。v179 在 (−5.76, 1.92) m，基线倒 4 cm，全格右转 0.12 rad。v180 起观测分开。',24,INK)
    p.rule(75,1297,2085)
    p.label(75,1346,'03   把维护计入总请求后，路网两组的维护占比均为 98.89%',33,INK,'Bold')
    p.label(2085,1348,'每帧上限 16,384 次  ·  含缓存命中',23,MUTED,'Medium','rm')
    xcols=(75,505,765,1050,1292,1560,1810,2080)
    titles=('规划器','维护请求','决策请求','总请求','实算子集','方向门检查','其中用先验','启动墙钟 / s')
    for j,x in enumerate(xcols):p.label(x,1415,titles[j],24,MUTED,'Medium','rm' if j else 'lm')
    p.rule(75,1447,2085)
    for i,k in enumerate(ARMS):
        m=arms[k]['metrics'];a=m['work'];y=1483+i*56
        if i%2==0:p.d.rectangle((68,y-25,2092,y+25),fill='#EDF4F7')
        values=[NAMES[i]]+[f'{q:,}' for q in (a['maintenance'],a['decision'],a['requests'],a['fresh'],
                  m['plan_gate_checks'],m['prior_plan_checks'])]+[f"{m['wall_launch_s']:.2f}"]
        for j,(x,s) in enumerate(zip(xcols,values)):
            p.label(x,y,s,26,BLUE if j==3 else INK,'Bold' if j in (0,3) else 'Medium','rm' if j else 'lm')
    p.rule(75,1701,2085)
    p.label(75,1746,'总请求 = 维护 + 决策。实算包含在总数内。方向门按每帧计划累计，含重复核验。四组最后一次用先验补方向门均为 v52。',24,MUTED)
    p.label(75,1794,'978 条同戳授权与下一实体回读对齐，旁录与消费端 1,956 份 HT / 里程原文逐包一致。末次实体仅有里程记录，未增加决策。',24,MUTED)
    p.label(75,1842,'来源   sim77_four_v32 / tunnel193_*_pair01    ·    每组仅一次。控制间隔为 0.1 s，启动墙钟含管线开销，请求数不能代替耗时。',23,MUTED)
    p.save('tunnel193_four')
    return dict(maps=maps,labels=len(p.labels),size=p.im.size)


if __name__=='__main__':
    if '--recheck' in sys.argv:run()
    data=load(OUT/'tunnel193_four.json')
    layout={'four':draw(data)}
    if '--overview-only' not in sys.argv:
        from tunnel193_detail import detail
        layout['v131']=detail(data,load(OUT/'tunnel193_v131.json'))
    for k,v in layout.items():
        v.update({s+'_sha256':digest(OUT/('tunnel193_'+k+'.'+s)) for s in ('png','json')})
    write(OUT/'tunnel193_layout.json',layout)
