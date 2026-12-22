"""Indoor t119 closed-loop simulation. Verify the original archives and draw a static journal figure.

From scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/t119_plot.py
"""
import json
from door_run import digest
from draw import OUT,BG,INK,MUTED,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from t119_run import audit,ARMS,D

BA,RE,FG,_=ARMS
COL={'1':'#DEF0EC','2':'#59B4A9','3':RED}


def progress(p,runs):
    p.label(75,247,'01   车心沿 +x 直行，最远停在 2.20 m',35,INK,'Bold')
    p.label(2085,248,'世界坐标  ·  y = 0 m  ·  航向 0°  ·  每步前进 4 cm',25,MUTED,'Medium','rm')
    x=lambda m:154+570*m
    y=354
    p.rule(x(0),y,x(3.2),GRID,4)
    for i in range(81):
        u=x(i*.04)
        p.d.line((u,y-5,u,y+6),fill=FRAME,width=2)
    for k,start,c in [(BA,0,BLUE),(FG,53,TEAL)]:
        pts=[(x(r['before'][0]),y) for r in runs[k]['frames'][start:] if r['ok']]
        p.d.line(pts+[(x(runs[k]['end'][0]),y)],fill=c,width=10)
    for z in [0,.8,2.12]:
        p.dot((x(z),y),11,BLUE,BG,3)
    p.dot((x(2.2),y),11,TEAL,BG,3)
    p.d.polygon([(x(3.2)+dx,y+dy) for dx,dy in ((0,-15),(15,0),(0,15),(-15,0))],fill=INK)
    for z,t,col,anchor in [(0,'起点  0',INK,'mm'),(.8,'v21  0.80 m',BLUE,'mm'),(2.12,'基线与修补  2.12 m',BLUE,'rm'),
                           (3.2,'目标  3.20 m',INK,'rm')]:
        p.label(x(z),y-42,t,25,col,'Bold',anchor)
    p.d.line((x(2.20),y+12,x(2.20)+18,y+38,x(2.20)+42,y+38),fill=TEAL,width=3)
    p.label(x(2.20)+55,y+37,'完整格搜索  2.20 m',25,TEAL,'Bold')
    p.label(79,409,'三组完整记录共用前 53 步。v21 已规划到终点，随后只执行各帧批准的下一步。',25,MUTED)
    p.rule(75,456,2085)
    p.label(75,508,'02   v54 动作首次分开，v55 位姿与观测出现差异',35,INK,'Bold')
    p.label(2085,509,'格内为该帧的动作核验请求次数与实发动作',24,MUTED,'Medium','rm')
    titles=['规划器','HT 配对 / 决策','v54','v55','v56','连续八次截停','末位 x','距目标']
    xs=[87,551,814,1085,1355,1623,1850,2021]
    for i,(u,label) in enumerate(zip(xs,titles)):
        p.label(u,572,label,24,MUTED,'Medium','mm' if i else 'lm')
    p.rule(75,605,2085,FRAME)
    names=['基线  baseline','修补  repair','完整格  full_grid','直接  direct_hybrid']
    for j,(k,nm) in enumerate(zip(ARMS,names)):
        r=runs[k];y=641+j*68
        if k==D:p.d.rectangle((75,y-32,2085,y+32),fill='#FDF1E6')
        color=AMBER if k==D else TEAL if k==FG else BLUE
        p.label(xs[0],y,nm,26,color,'Bold')
        p.label(xs[1],y,f"{r['observed_pairs']} / {r['decisions']}",26,AMBER if k==D else INK,'Medium','mm')
        for u,t in zip(xs[2:5],r['frames'][53:56]):
            move=t['ok'];value=t['work']['requests']
            label=f"{value:,}   "+('前进' if move else '停')
            p.label(u,y,label,25,TEAL if move else RED,'Bold' if move else 'Medium','mm')
        p.label(xs[5],y,f"v{r['cutoffs'][0]}–{r['cutoffs'][-1]}",26,INK,'Medium','mm')
        p.label(xs[6],y,f"{r['end'][0]:.2f} m",26,color,'Bold','mm')
        p.label(xs[7],y,f"{r['target_gap_m']:.2f} m",25,INK,'Medium','mm')
        p.rule(75,y+34,2085,GRID)
    p.label(80,921,'直接 Hybrid 缺 v13 原始 HT，仅前 12 帧连续配对。其控制与回读可核，单列诊断，不计入完整对照。',26,AMBER,'Medium')
    p.label(80,968,'每帧上限 16,384 次，含维护和缓存命中。达到上限的八帧均发空路径、零运动，连续八次拒绝后提前结束。',26,MUTED)
    p.rule(75,1016,2085)


def ht(p,w,x0,y0,title,color):
    unit=9
    side=51*unit
    p.label(x0+side/2,y0-47,title,26,color,'Bold','mm')
    xy,b,_=equal_xy_transform((1.98,4.02),(-1.02,1.02),x0,y0,side,side)
    require(w['world_cell']==[75,0] and len(w['raster'])==51,'first reader')
    checks=check_xy_fit([(x*.04,y*.04) for x in range(50,101) for y in range(-25,26)],
                        (1.98,4.02),(-1.02,1.02),b,xy,unit/2)
    for j,row in enumerate(w['raster']):
        require(len(row)==51,'raster width')
        for i,code in enumerate(row):
            a=x0+i*unit;d=y0+j*unit
            p.d.rectangle((a,d,a+unit-1,d+unit-1),fill=COL[code])
    p.d.rectangle((x0-1,y0-1,x0+side,y0+side),outline=FRAME,width=2)
    cx,cy=xy(3,0)
    p.d.ellipse((cx-13,cy-13,cx+13,cy+13),outline=INK,width=4)
    if w['expired_xy']:
        require(w['expired_xy']==[[50,0]] and w['raster'][25][0]=='3','expired at edge')
        ex,ey=xy(2,0)
        p.d.ellipse((ex-13,ey-13,ex+13,ey+13),outline=RED,width=3)
    for u in [2,3,4]:p.label(xy(u,0)[0],y0+side+31,f'{u:.0f}',22,MUTED,'Medium','mm')
    for v in [-1,0,1]:p.label(x0-24,xy(3,v)[1],str(v).replace('-','−'),21,MUTED,'Medium','rm')
    p.label(x0+side/2,y0+side+77,
            f"{w['counts']['me']:,} 格实测   ·   {w['counts']['expired']} 格过期",25,color,'Medium','mm')
    return checks


def windows(p,runs):
    e=runs[BA]['events'][0]
    p.label(75,1071,'03   v54 旧路径失效，过期格与缺分格相距 1.00 m',35,INK,'Bold')
    p.label(2085,1072,'原始 HT 评分窗口  ·  51 × 51 格  ·  每格 4 cm  ·  x 向右，y 向上，单位 m',23,MUTED,'Medium','rm')
    a,b=e['before'],e['now']
    checks=[ht(p,a,134,1201,f"v53   前缘 s0 = {a['scores'][0]:.6f}",TEAL),
            ht(p,b,696,1201,'v54   前缘 s0 缺分',RED)]
    for x,c,t in [(100,COL['1'],'保留实测'),(320,COL['2'],'本帧新测'),(536,RED,'过期格')]:p.key(x,1810,c,t,24)
    p.d.ellipse((747,1799,769,1821),outline=INK,width=4)
    p.label(782,1810,'前缘读格中心',24,MUTED)
    p.d.line((1210,1156,1210,1838),fill=GRID,width=2)
    x=1260
    p.label(x,1164,'窗口左边缘有一格过期',30,RED,'Bold')
    p.label(x,1219,'(2.00, 0) m 格最后一次新测在 v31。',26,INK)
    p.label(x,1267,'2.3 s 后该格过期，评分窗口随之失效。',26,INK)
    p.label(x,1336,'读格仍有实测支撑，没有障碍否决',29,INK,'Bold')
    p.label(x,1391,'(3.00, 0) m 格跨出起点 3 m 先验圆，',26,INK)
    p.label(x,1438,'整格不满足先验条件，缺分不能用先验放行。',26,INK)
    p.label(x,1508,'旧路径第 10 步才读到该格',29,INK,'Bold')
    p.label(x,1562,'车心 2.48 → 2.52 m 是当帧离线复核的位置。',26,INK)
    p.label(x,1609,'v54 实际车心为 2.12 m，未驶至该处。',26,BLUE,'Medium')
    p.label(x,1679,'完整格搜索两次换路，只多走 8 cm',29,TEAL,'Bold')
    p.label(x,1734,'v55、v56 的旧路分别在第 15、23 步缺分。',26,INK)
    p.label(x,1781,'两次新路都只执行第一步直行，未实际转弯。',26,INK)
    p.label(x,1828,'v56 再次搜索耗尽预算，随后保持静止。',26,INK)
    return checks


def main():
    d=audit();runs=d['runs']
    p=Sheet(2160,2058)
    header(p,'Indoor 闭环仿真  |  四种规划器均未到达 3.20 m 目标',
           't119  ·  同一起点与目标  ·  3 组完整记录，1 组缺帧  ·  预算截停只表明本次未返回路径，不能推断无路。',
           '导航定点试验    /    first01',AMBER)
    progress(p,runs)
    checks=windows(p,runs)
    p.rule(75,1881,2085)
    p.label(78,1930,'三组完整记录的 161 次前进均依赖部分或全部先验。各自最后一次前进的扫体为 349 格实测和 145 格先验，按发令帧统计。',25,INK,'Medium')
    p.label(78,1984,'来源  ·  sim77_four / t119_*_first01   |   实体回读、路径、回执及 HT 原包   |   0.1 s / 步，决策 v 的动作在 v+1 读回   |   离线核验图',23,MUTED)
    d['layout']=dict(window_checks=checks,header_footer_text_bboxes_checked=len(p.labels))
    p.save('t119_four')
    d['png_sha256']=digest(OUT/'t119_four.png')
    (OUT/'t119_four.json').write_text(json.dumps(d,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':main()
