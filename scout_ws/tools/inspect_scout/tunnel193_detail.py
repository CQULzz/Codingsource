"""Compare the frozen v131 grid against later recorded traversals, without replaying a planner."""
from math import cos,sin,pi
from draw import INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit

OLD='#9DB4C4';AFTER='#66BAAE';TURN='#FFBB48';ONLY='#AE2453';PLAIN='#F4F7F9'


def matrix(p,focus,seq,detail):
    if detail:
        x,y,w=135,1175,22
        i,u,j,v=-187,-152,30,52
        xt=[-7.4,-7.2,-7,-6.8,-6.6,-6.4,-6.2];yt=[1.2,1.4,1.6,1.8,2.]
    else:
        x,y,w=141,316,10
        i,u,j,v=-211,-80,28,93
        xt=[-8,-7.5,-7,-6.5,-6,-5.5,-5,-4.5,-4,-3.5];yt=[1.2,1.6,2,2.4,2.8,3.2,3.6]
    xb=((i-.5)*.04,(u+.5)*.04);yb=((j-.5)*.04,(v+.5)*.04)
    xy,b,scale=equal_xy_transform(xb,yb,x,y,(u-i+1)*w,(v-j+1)*w)
    l,t,r,d=b
    p.d.rectangle(b,fill=PLAIN)
    for tick in xt:
        a=xy(tick,0)[0];p.d.line((a,t,a,d),fill=GRID,width=1)
        p.label(a,d+26,f'{tick:g}'.replace('-','−'),21,MUTED,'Regular','mm')
    for tick in yt:
        a=xy(0,tick)[1];p.d.line((l,a,r,a),fill=GRID,width=1)
        p.label(l-12,a,f'{tick:g}',21,MUTED,'Regular','rm')
    pts=[]
    for a,c,me,fresh,prior,hit,endpoint in focus['cells']:
        if not(i<=a<=u and j<=c<=v):continue
        pts.append((a*.04,c*.04))
        col=OLD if prior else AFTER if endpoint else TURN if hit else ONLY
        px=x+(a-i)*w;py=y+(v-c)*w
        p.d.rectangle((px,py,px+w-1,py+w-1),fill=col)
        if detail:
            p.d.line((px,py,px+w,py),fill='#E4F0EF',width=1)
            p.d.line((px,py,px,py+w),fill='#E4F0EF',width=1)
            if col==ONLY:
                p.d.line((px+5,py+5,px+w-5,py+w-5),fill=BG,width=3)
                p.d.line((px+5,py+w-5,px+w-5,py+5),fill=BG,width=3)
            if col==TURN:p.dot((px+w/2,py+w/2),4,INK,INK,1)
    fit=check_xy_fit(pts,xb,yb,b,xy,w/2-.01)
    p.d.rectangle(b,outline=FRAME,width=2)
    if detail:
        require(all(i<=q['cell'][0]<=u and j<=q['cell'][1]<=v for q in focus['tests']),'all 13 cases visible')
        pivot=seq[202]['pose'];center=xy(*pivot[:2])
        for q in (seq[202],seq[206],seq[209]):
            a=q['pose'][2]
            p.arrow(center,xy(pivot[0]+.29*cos(a),pivot[1]+.29*sin(a)),INK,4,15)
        p.dot(center,8,INK)
    else:
        require(len(pts)==2693,'complete plan crop')
        route=[xy(*q['pose'][:2]) for q in seq[130:234]]
        p.d.line(route,fill='white',width=11,joint='curve')
        p.d.line(route,fill=BLUE,width=6,joint='curve')
        for k in focus['sample_hits']:p.dot(xy(*seq[k-1]['pose'][:2]),3,BLUE,BLUE,1)
        for k in (143,167,191,222):
            p.arrow(xy(*seq[k-4]['pose'][:2]),xy(*seq[k]['pose'][:2]),BLUE,4,19)
        for k in focus['nodes_inferred_from_global_summaries']:
            a,c=xy(*seq[k-1]['pose'][:2]);p.dot((a,c),10,INK)
            if k==234:
                p.d.line((a+7,c-7,a+128,c-110,a+160,c-110),fill=INK,width=2)
                p.label(a+175,c-111,'v234   到达',25,INK,'Bold')
            else:
                dx=71 if k==203 else 0
                p.d.line((a,c-9,a,c-137,a+dx,c-158),fill=INK,width=2)
                p.label(a+dx,c-185,{131:'v131   起始',155:'v155',179:'v179',203:'v203   右转'}[k],25,INK,'Bold','mm')
        p.label(*xy(-5.38,3.22),'车头向东，先向西倒行 2.88 m',27,INK,'Medium','mm')
        p.label(*xy(-5.38,3.00),'原地右转 45° 后向西北倒行 1.358 m',24,MUTED,'Regular','mm')
        p.label(*xy(-4.78,1.25),'蓝箭头沿实驶方向，黑点为分段位置',22,MUTED,'Regular','mm')
    return fit


def detail(data,focus):
    p=Sheet(2160,1900);seq=data['arms']['baseline']['frames']
    require(seq[130]['path']==focus['source_path_sha256'] and
            [focus[k] for k in ('previous','untraversed','at_endpoint','turn_only','not_swept')]==
            [511,2182,2169,6,7] and len(focus['sample_hits'])==99 and len(focus['heading_gates'])==148,
            'review the frame-specific caption')
    header(p,'Tunnel193  |  v131 的 99 个路径姿态，随后全部按序到达',
           '路网基线首次获批直达终点的路径，全段在起点 3 m 先验圈外。以 v131 当时的 4 cm 网格为准，后续里程只用于检查哪些格被扫过。',
           '闭环仿真  ·  局部放大',TEAL)
    p.label(75,251,'01   从 v131 的计划扫体，核对到 v234 的实际回读',33,INK,'Bold')
    p.label(2085,251,'世界坐标  ·  x 向右、y 向上  ·  单位 m  ·  空白区域未参与本次统计',23,MUTED,'Medium','rm')
    fit=matrix(p,focus,seq,False)
    p.label(1512,336,'计划覆盖 2,693 个实测格',30,INK,'Bold')
    p.label(1512,392,'其中 511 格此前已驶，2,182 格此前未驶。',24,INK)
    p.label(1512,443,'148 个方向检查均有分且通过，无先验补分。',23,MUTED)
    p.rule(1512,493,2085)
    p.label(1512,546,'每段首次扫到的原未驶格',28,INK,'Bold')
    for i,leg in enumerate(focus['legs']):
        y=608+i*59
        p.label(1512,y,f"v{leg['start']} → v{leg['end']}",24,INK,'Medium')
        p.label(1918,y,f"{leg['metres']:.3f} m",24,MUTED,'Medium','rm')
        p.label(2085,y,str(leg['first_entries'])+' 格',25,TEAL,'Bold','rm')
    p.rule(1512,831,2085)
    p.label(1512,882,'合计 4.238 m，扫到 2,175 格',29,TEAL,'Bold')
    p.label(1512,940,'103 个控制间隔含 96 次倒行和 7 次原地右转。',23,MUTED)
    p.label(1512,990,'剩余 7 格都在计划转弯包络边缘。',23,MUTED)
    p.rule(75,1055,2085)
    p.label(75,1110,'02   放大原地右转，区分途中扫到的 6 格和仅在计划内的 7 格',33,INK,'Bold')
    p.label(2085,1110,'转心 (−6.72, 1.92) m   ·   黑箭头为三个车头方向',23,MUTED,'Medium','rm')
    zoom=matrix(p,focus,seq,True)
    for j,(col,label) in enumerate(((OLD,'511 格   v131 时已经驶过'),(AFTER,'2,169 格   后续在离散回读姿态下扫到'),
                     (TURN,'6 格   回读姿态之间右转时扫到，放大图以圆点标出'),(ONLY,'7 格   只进入规划包络，放大图以叉号标出'))):
        p.key(1004,1202+j*62,col,label,26)
    p.rule(1004,1432,2085)
    p.label(1004,1485,'v203 → v207   从 0° 转到 −26.6°，有 4 格只在计划内。',25,INK,'Medium')
    p.label(1004,1543,'v207 → v210   再转到 −45°，另有 3 格只在计划内。',25,INK,'Medium')
    p.label(1004,1607,'按回读的两段直线和整段转弧，复核 0.97 × 0.74 m 规划包络。',24,MUTED)
    p.label(1004,1660,'连续几何检查排除了这 7 格与包络相交，原路径的 99 个姿态都已到达。',24,MUTED)
    p.rule(75,1758,2085)
    p.label(75,1802,'本地路径来自原始 Path。四段连接的端点由全局路径摘要的姿态数 5 → 4 → 3 → 2 → 1、长度与回读位置对齐推得。全局路径原文未保存。',23,MUTED)
    p.label(75,1855,'来源   tunnel193_baseline_pair01  ·  long_navigation_review_01  ·  逐格对账及 2,048 段转弧检查  ·  扫体交叠不代表实体接触或安全性判断。',23,MUTED)
    p.save('tunnel193_v131')
    return dict(maps=[fit,zoom],labels=len(p.labels),size=p.im.size)
