"""One observed approach and an unexecuted menu entry, with a matched decision cut."""
from math import cos,sin,dist
import json,sys
from draw import OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from indoor391_heading_run import NAME,run,write,digest

ALT='#832F85'
KNOWN='#DDEFE9'
UNKNOWN='#C7D3DC'
HARD='#673E4F'
EXTRA='#C14C0B'
NEUTRAL='#4C697D'
S=.04


def panel(p,d):
    u=d['decision'];a,b=u['alternatives'].values();l,r,lo,hi=u['crop']
    x,y=125,369;w=6
    width=w*(r-l+1);height=w*(hi-lo+1)
    xb=((l-.5)*S,(r+.5)*S);yb=((lo-.5)*S,(hi+.5)*S)
    xy,box,scale=equal_xy_transform(xb,yb,x,y,width,height)
    pts=[q[:2] for q in a['entry_path']]+[(i*S,j*S) for i,j in u['extra']]+[(10.88,-1.92),(11.36,-1.92)]
    check=check_xy_fit(pts,xb,yb,box,xy,18)
    p.label(76,250,'01   v196 同一路线，两种计划到站朝向',33,INK,'Bold')
    p.label(2085,250,'水平 x、竖直 y，单位 m   ·   4 cm 世界格   ·   蓝色为实发方案，紫色为未执行的备选',24,MUTED,anchor='rm')
    for xx,c,t in ((76,KNOWN,'实测支撑'),(296,UNKNOWN,'未知'),(465,HARD,'硬障'),(614,EXTRA,'备选独有预测格')):
        p.key(xx,317,c,t,23)
    for j,line in enumerate(u['map_rows']):
        for i,z in enumerate(line):
            c=(UNKNOWN,KNOWN,RED,AMBER,HARD)[int(z)]
            if i+l>u['current_ht_last_x']:c='#F1F3F6'
            left=x+i*w;top=y+j*w
            p.d.rectangle((left,top,left+w-1,top+w-1),fill=c)
    for tick in (6.5,7,8,9,10,11,11.5):
        q=xy(tick,0)[0];p.d.line((q,y,q,y+height),fill='#B7CCCE',width=1)
        p.label(q,y+height+27,f'{tick:g}',22,MUTED,anchor='mm')
    for tick in (-3,-2,-1,0):
        v=xy(0,tick)[1];p.rule(x,v,x+width,'#B7CCCE',1)
        p.label(x-15,v,str(tick).replace('-','−'),22,MUTED,anchor='rm')
    edge=xy((u['current_ht_last_x']+.5)*S,0)[0]
    for q in range(y,y+height,14):p.d.line((edge,q,edge,min(y+height,q+7)),fill=NEUTRAL,width=2)
    p.d.rectangle(box,outline=FRAME,width=2)
    path=[xy(*z[:2]) for z in a['entry_path']]
    p.d.line(path,fill='white',width=13,joint='curve')
    p.d.line(path,fill=NEUTRAL,width=7,joint='curve')
    start=xy(6.72,0);fork=xy(7.68,0);end=xy(10.52,-1.92)
    p.d.line([start,fork],fill=INK,width=9)
    for pos,label in ((start,'v196'),(fork,'v224')):
        p.dot(pos,9,INK,BG,2)
        p.label(pos[0],pos[1]-35,label,23,INK,'Bold','mm')
    for arm,col in ((a,BLUE),(b,ALT)):
        angle=arm['entry_path'][-1][2]
        p.arrow(end,(end[0]+82*cos(angle),end[1]-82*sin(angle)),col,6,22)
    p.dot(end,9,INK,BG,2)
    p.label(end[0]-10,end[1]+69,'同一站点',24,INK,'Bold','mm')
    for i,j in u['extra']:
        left=x+(i-l)*w;top=y+(hi-j)*w
        p.d.rectangle((left,top,left+w-1,top+w-1),fill=EXTRA)
    for xx,yy,txt in ((289,-29.5,'2 格'),(286.5,-74,'2 格')):
        cx,cy=xy(xx*.04,yy*.04)
        p.d.ellipse((cx-20,cy-17,cx+20,cy+17),outline=EXTRA,width=3)
        p.label(cx-34,cy,txt,23,EXTRA,'Bold','rm')
    p.label(125,1062,'虚线右侧超出 v196 地图。橙色标出预测位置，不代表当时已测。',23,MUTED)
    return dict(box=box,xb=xb,yb=yb,axes=check)


def gate_strip(p,d):
    x=1093
    p.label(x,317,'同站点 (10.52, −1.92) m，两种抵达朝向',28,INK,'Bold')
    p.label(x,380,'实发   −26.6°（h15） ·  前进抵达  ·  118 拍',27,BLUE,'Bold')
    p.label(x,432,'备选   153.4°（h7） ·  计划倒车抵达  ·  132 拍，未执行',27,ALT,'Bold')
    p.label(x,490,'95 次平移的车心位置依次相同。两条路径都未用起点先验。',24,MUTED)
    p.rule(x,537,2085)
    p.label(x,588,'再向东移 0.36 m，车头朝向决定读取哪一格',28,INK,'Bold')
    p.label(x,642,'两种方案均先转向再平移，需 14 拍。下图只标直行读格。',24,MUTED)
    def tx(i):return 1150+(i-251)*26.5
    for y,tag,c in ((723,'issued',BLUE),(866,'opposite',ALT)):
        reads=d['decision']['east'][tag]['readers']
        moving=[r for r in reads if r[3]==50]
        require(len(moving)==10 and all(r[1]==-48 for r in moving),'straight sampling')
        p.rule(tx(251)-14,y,tx(284)+14,GRID)
        for i in range(251,285):
            u=tx(i);p.d.line((u,y-6,u,y+6),fill=FRAME,width=2)
        for i,j,k,z,val in moving:
            u=tx(i)
            p.d.rectangle((u-10,y-11,u+10,y+11),fill=c if val is not None else RED)
            if val is None:
                p.d.line((u-7,y-8,u+7,y+8),fill=BG,width=3)
                p.d.line((u+7,y-8,u-7,y+8),fill=BG,width=3)
        for i in (251,260,263,272,275,284):
            p.label(tx(i),y+33,i,20,MUTED,anchor='mm')
        p.arrow((tx(263),y),(tx(272),y),INK,5,16)
        p.dot((tx(263),y),7,INK,BG,2)
        if tag=='issued':
            p.label(x,796,'朝东前进    s0 读到 (284, −48)，有支撑但缺分，无法放行。',24,BLUE,'Medium')
        else:p.label(x,939,'朝西倒行    s4 读到 (260, −48)，0.99990 ≥ 0.50，通过。',24,ALT,'Medium')
    p.label(x,1008,'黑箭头为假设的车心位移。横轴为世界格 x，固定 y = −48。',23,MUTED)
    p.label(x,1062,'各查 766 格支撑、12 个方向门。红叉表示缺分，直行门槛 0.50。',23,MUTED)
    p.rule(75,1113,2085)


def window(p,d):
    p.label(75,1171,'02   第 29 拍控制首次不同，原有 4 格均已计入实测',33,INK,'Bold')
    p.label(2085,1171,'前 28 拍控制相同   ·   每拍 0.1 s   ·   v224 为最后一张共同地图',24,MUTED,anchor='rm')
    # A single axis preserves real timing, with labels on alternating sides for near events.
    def tx(v):return 144+(v-196)*65
    def event(v,title,detail,level,anchor,col,offset=0):
        x=tx(v);y=1324;z=y+level*63
        p.d.line((x,y,x,z-level*(23 if anchor=='mm' else 5)),fill=col,width=3)
        p.dot((x,y),9,col,BG,2)
        p.label(x+offset,z,title,25,col,'Bold',anchor)
        p.label(x+offset,z+level*42,detail,23,INK,'Regular',anchor)
    p.rule(tx(196),1324,tx(224),FRAME,4)
    for v in range(196,225):
        x=tx(v);p.d.line((x,1317,x,1331),fill=FRAME,width=2)
    event(196,'v196   选定首段','备选多 4 个预测格',-1,'lm',INK,16)
    event(201,'v201   2 格进入历史','位于 v196 图外',1,'mm',TEAL)
    event(203,'v203   东向有分','原朝向也能向东通过',-1,'lm',BLUE,16)
    event(216,'v216   第 3 格','(285, −75)',1,'rm',TEAL,-18)
    event(218,'v218   第 4 格','(288, −73)',-1,'rm',TEAL,-18)
    event(224,'v224   实发右转，备选左转','分别为 −0.12 和 +0.12 rad',1,'rm',INK,-17)
    p.label(77,1502,'到站后可用的控制拍数',27,INK,'Bold')
    p.label(2083,1502,'预算从 v196 起共 150 拍。v224 已用 28 拍，两方案余下首段分别需 90 拍和 104 拍。',24,MUTED,anchor='rm')
    columns=[78,625,933,1240,1530,2070]
    for j,(x,txt) in enumerate(zip(columns,('地图与时间条件','可用拍数','可用出口数','实发预测格','备选预测格','同图结论'))):
        p.label(x,1570,txt,24,MUTED,'Medium','rm' if j else 'lm')
    p.rule(76,1602,2085,FRAME)
    rows=d['through_last_common_map']
    tests=[(0,'common','v196   同等余时','备选多 4 格'),(1,'common','v203   同等余时','预测集合相同'),
           (3,'common','v224   同等余时','预测集合相同'),(3,'own','v224   各自余时','实发多 4 格')]
    for i,(ix,field,label,result) in enumerate(tests):
        z=rows[ix][field];y=1640+61*i
        numbers=[label,' / '.join(map(str,z['budget'])),' / '.join(str(len(t)) for t in z['options']),*z['predicted'],result]
        if i==3:p.d.rectangle((76,y-28,2083,y+28),fill='#EAF1FA')
        for j,(x,t) in enumerate(zip(columns,numbers)):
            c=(BLUE if j==3 else ALT if j==4 else INK)
            p.label(x,y,t,27,c,'Bold' if 3<=j<=4 or i in (0,3) and j==5 else 'Regular','rm' if j else 'lm')
        p.rule(76,y+31,2085,GRID,1)
    p.label(77,1906,'斜线前为实发，后为备选。以实发为基准，v224 备选在自身余时内少 4 个出口，少的 4 个预测格与 v196 原来的 4 格位置不同。',25,INK)
    p.label(77,1964,'只核对 16 个方向中排除重走后的直行出口，长度取首次超过 0.32 m。预测格取可行出口的去重并集，单次行驶未必能全部看到。',24,MUTED)
    p.label(77,2021,'截至 v218，原 4 格均已计入实测历史（me）。到 v224 只有后两格收到新观测（fresh），图外两格进入地图时未标新观测。',24,TEAL,'Medium')
    p.rule(75,2072,2085)


def actual(p,d):
    p.label(76,2135,'03   分开后只有原方案的实际回读',33,INK,'Bold')
    p.label(2083,2135,'备选没有后续观测   ·   未将预测格换算为实测收益',24,MUTED,anchor='rm')
    p.label(76,2206,'v313 回读原方案终姿，v314 停稳确认。随后原地右转 10 拍，v324 发出前进，v325 读回朝南移动 4 cm，同期实测并集增加 91 格。',26,INK,'Medium')
    p.label(76,2267,'这次平移没有走东向出口。整段回读也没有经过东向终点 (10.88, −1.92) m。新增 91 格无法归因于未执行的备选。',25,INK)
    p.label(76,2336,'3 对同路线原始候选的首段耗时都不相等。各自在首次不同控制前的最后一张图上，备选增加出口的有 1 对，增加预测格的有 0 对。',24,MUTED)


def draw(d):
    decision=d['decision'];a,b=decision['alternatives'].values();rows=d['through_last_common_map']
    require([s['v'] for s in rows]==[196,203,218,224] and len(a['origins'])==95 and
        a['entry_controls'][28]==[0.,-.12] and b['entry_controls'][28]==[0.,.12] and
        rows[-1]['offered_suffix_ticks']==[90,104] and rows[-1]['common']['predicted']==[58,58] and
        rows[-1]['own']['predicted']==[62,58] and rows[1]['common']['predicted']==[24,24] and
        all(not rows[i]['common'][k] for i in (1,3) for k in ('new','removed','lost','gained'))
        and not set(map(tuple,rows[-1]['own']['removed']))&set(map(tuple,decision['extra'])) and
        len(rows[-1]['own']['lost'])==4 and
        d['actual']['first_measured']=={'[289, -30]':201,'[289, -29]':201,'[285, -75]':216,'[288, -73]':218} and
        any(k[:4]==[260,-48,4,50] and round(k[-1],5)==.99990 for k in decision['east']['opposite']['readers']),
        'illustration scope')
    p=Sheet(2160,2404)
    header(p,'控制首次分歧前，备选多预测的 4 格已计入实测',
        'Indoor391  ·  Scout 第四站的两条候选指向同一位置，车头相反。到 v224，两者才需要向不同方向转动。只有原方案实际执行。',
        '闭环仿真  /  有限出口核验',TEAL)
    test=panel(p,d);gate_strip(p,d);window(p,d);actual(p,d);p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(sha256={NAME+ext:digest(OUT/(NAME+ext)) for ext in ('.png','.json')},
        map=test,labels=len(p.labels),page=p.im.size,text_bounds_and_collisions='pass'))

if __name__=='__main__':
    if '--recheck' in sys.argv:run()
    draw(json.loads((OUT/(NAME+'.json')).read_bytes()))
