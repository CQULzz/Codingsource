"""Old Tunnel v475 spatial reach and ray audit. No other arm or future map."""
import sys,json
from math import dist
from collections import Counter
from PIL import Image,ImageColor
import numpy as np
from draw import OUT,INK,MUTED,BG,font,require
from indoor391_plot import Sheet,header,GRID,FRAME,TEAL
from frontier_plot import equal_xy_transform,check_xy_fit
from visibility475_run import run,write,digest,NAME

UNKNOWN='#DAE1E8';DIRECT='#F8F8F2';VETO='#814655';REACH='#AFDFCE';OLD='#183B56'
HEAD='#1749C0';TAIL='#8B399E';REMOTE='#AE4213';HIT='#FC9216';CLEAR='#87A7AE'
PRIOR='#8D7656';S=.04


def tag(p,x,y,text,c=INK,size=23):
    l,t,r,b=p.d.textbbox((x,y),text,font=font(size,'Bold'),anchor='mm')
    p.d.rounded_rectangle((l-7,t-5,r+7,b+5),5,fill=BG)
    p.label(x,y,text,size,c,'Bold','mm')


def plane(p,d,x,y,bounds,w,xlabels,ylabels,points,checks):
    a=d['chart'];l,r,b,t=bounds;ox,ex,oy,ey=a['bounds'];width=w*(r-l+1);height=w*(t-b+1)
    xb=((l-.5)*S,(r+.5)*S);yb=((b-.5)*S,(t+.5)*S)
    xy,box,s=equal_xy_transform(xb,yb,x,y,width,height)
    checks.append(dict(bounds_m=[xb,yb],box_px=box,check=check_xy_fit(points,xb,yb,box,xy,9)))
    mask=np.zeros((t-b+1,r-l+1),np.uint8)
    m=np.array([list(line) for line in a['rows']],np.uint8)
    u,v,h,k=max(ox,l),min(ex,r),max(oy,b),min(ey,t)
    mask[t-k:t-h+1,u-l:v-l+1]=m[ey-k:ey-h+1,u-ox:v-ox+1]
    # The larger independent cross is not painted as part of the disk domain.
    colors=np.array([ImageColor.getrgb(c) for c in (UNKNOWN,DIRECT,'#BBC4B4',VETO,REACH,DIRECT)],np.uint8)
    im=Image.fromarray(colors[mask])
    p.im.paste(im.resize((width,height),getattr(Image,'Resampling',Image).NEAREST),(x,y))
    for tick in xlabels:
        u=xy(tick,0)[0];p.d.line((u,y+height-1,u,y+height+8),fill=FRAME,width=2)
        p.label(u,y+height+28,f'{tick:g}'.replace('-','−'),22,MUTED,anchor='mm')
    for tick in ylabels:
        v=xy(0,tick)[1];p.rule(x-7,v,x,FRAME,2)
        p.label(x-13,v,f'{tick:g}'.replace('-','−'),22,MUTED,anchor='rm')
    p.d.rectangle(box,outline=FRAME,width=2)
    return xy


def dashed(p,a,b,color,width=6):
    x,y=a;u,v=b;length=dist(a,b)
    for i in range(0,int(length),26):
        j=min(i+16,length)
        p.d.line((x+(u-x)*i/length,y+(v-y)*i/length,x+(u-x)*j/length,y+(v-y)*j/length),fill=color,width=width)


def cell(q):return tuple(a*S for a in q[:2])


def overview(p,d,checks):
    p.label(75,246,'01   v475 的地面证据与候选路线',33,INK,'Bold')
    p.label(2085,246,'世界坐标 / m   ·   +x 向右，+y 向上   ·   图中全部传感证据截至 v475',24,MUTED,anchor='rm')
    for x,c,t in [(78,UNKNOWN,'未测'),(222,DIRECT,'实测支撑'),(418,VETO,'否决屏障'),(616,REACH,'149 拍放宽区域'),
             (913,OLD,'此前实走'),(1111,HEAD,'离线首段'),(1304,TAIL,'未派发余段'),(1548,HIT,'沿途预测未测格')]:
        p.key(x,315,c,t,23)
    route=d['route'];f=route['candidates'][1];all_pts=[z[:2] for z in d['poses']]+f['center_xy_m']+[cell(q) for q in route['predicted']]
    xy=plane(p,d,120,369,(-300,154,-100,149),3,range(-10,7,2),(-3,-2,0,2,4),all_pts+[(x,y) for x in (-3,3) for y in (-3,3)],checks)
    p.label(106,357,'y / m',21,MUTED,'Medium','rm');p.label(1498,1148,'x / m',21,MUTED,'Medium')
    p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline=PRIOR,width=3)
    history=[xy(*z[:2]) for z in d['poses']]
    p.d.line(history,fill=BG,width=11,joint='curve');p.d.line(history,fill=OLD,width=6,joint='curve')
    for a,b in [(113,144),(193,222),(275,306),(389,419)]:p.arrow(history[a-1],history[b-1],OLD,5,17)
    q=f['center_xy_m'];track=[xy(*z) for z in q]
    ix=q.index(list(cell(route['head']['end'])));require(ix==135,'split at logged endpoint')
    p.d.line(track,fill=BG,width=13,joint='curve')
    p.d.line(track[:ix+1],fill=HEAD,width=8)
    for a,b in ((ix,240),(240,242),(242,len(track)-1)):dashed(p,track[a],track[b],TAIL,7)
    for q0 in (30,97):p.arrow(track[q0],track[q0+20],HEAD,5,21)
    for i,j in route['predicted']:p.dot(xy(i*S,j*S),4,HIT,REMOTE,1)
    def call(q,x,y,txt,c=INK):
        u=xy(x,y);p.d.line([q,u],fill=c,width=2);p.dot(q,10,c,BG,3);tag(p,*u,txt,c)
    call(history[0],1.45,.83,'v1  实走起点')
    call(history[-1],-9.70,-2.18,'v475  原地停留')
    call(track[ix],-4.89,-2.32,'150 拍切点',HEAD)
    call(track[-1],3.68,-2.77,'335 拍远站',TAIL)
    tag(p,*xy(-6.89,3.95),'149 拍放宽区域',TEAL,24)
    tag(p,*xy(.10,3.63),'起点 3 m 先验圈',PRIOR,22)
    x=1555
    p.label(x,388,'为什么留在原处',28,INK,'Bold')
    for j,(t,a,b) in enumerate([('150 拍的控制上限','到达确认占 1 拍，接入占 0 拍。','余下 149 拍用于移动或转向。'),
          ('绕开站点名单复核','用车体内接圆检查必要支撑，','允许八邻格移动，暂不限制朝向。'),
          ('34,591 个视点，预测均为零','扣除停留点，每处检查 96 条射线。','共 3,320,736 条，未测命中为 0。'),
          ('扩大范围后结论相同','改用十字形支撑，保留停留点，','35,150 处仍无预测新增。')]):
        y=468+166*j
        p.label(x,y,t,26,INK if j!=2 else TEAL,'Bold')
        p.label(x,y+53,a,23,INK);p.label(x,y+97,b,23,MUTED)
        if j<3:p.rule(x,y+135,2085,GRID)
    p.label(120,1209,'深线为原始回读。蓝线和紫虚线是同一条候选路线的两段，旧策略没有派发。放宽区域用于复核预测，区域内的点不代表已获通行许可。',24,MUTED)
    p.rule(75,1265,2085)


def fans(p,d,checks):
    p.label(75,1320,'02   在同一张地图上，从三个位置看向四周',33,INK,'Bold')
    p.label(2085,1320,'每处 96 条射线，最长 60 格（2.40 m）  ·  三幅图比例相同',24,MUTED,anchor='rm')
    for x,c,t in [(80,CLEAR,'到达预测边界，全程有支撑'),(508,VETO,'遇否决屏障即停'),(868,REMOTE,'先遇未测格'),(1135,HIT,'整路预测未测格')]:
        p.key(x,1385,c,t,23)
    p.label(2084,1385,'橙色圆点为远站可见的 15 格',22,REMOTE,'Medium','rm')
    for j,(name,label,c) in enumerate([('root','A   实际停留点',OLD),('cut','B   离线切点',HEAD),('remote','C   未派发远站',TAIL)]):
        a=d['examples'][name];cx,cy=a['xy'];x=131+j*683;y=1512;r=67
        l,b=cx-r,cy-r
        pts=[cell(q) for z in a['rays'] for q in z['cells']]
        center=cell(a['xy'])
        p.label(x,1455,label,28,c,'Bold')
        p.label(x+540,1455,('('+f'{center[0]:.2f}, {center[1]:.2f}'+') m').replace('-','−'),22,MUTED,anchor='rm')
        xt=[i for i in range(-15,7) if abs(i-center[0])<=2.26]
        yt=[i for i in range(-8,5) if abs(i-center[1])<=2.22]
        xy=plane(p,d,x,y,(l,cx+r,b,cy+r),4,xt,yt,pts,checks)
        origin=xy(*center)
        if name=='remote':
            for q in d['route']['predicted']:
                u,v=xy(*cell(q));p.d.rectangle((u-3,v-3,u+3,v+3),fill=HIT)
        for code,col,w in [(1,CLEAR,2),(3,VETO,2),(0,REMOTE,3)]:
            for ray in a['rays']:
                if ray['code']!=code:continue
                q=xy(*cell(ray['cells'][0]));p.d.line([origin,q],fill=col,width=w)
                if code==0:p.dot(q,5,REMOTE,BG,1)
        p.dot(origin,11,c,BG,3)
        cnt=Counter(z['code'] for z in a['rays'])
        p.label(x,2135,f"全程有支撑 {cnt[1]} 条   ·   屏障截断 {cnt[3]} 条",23,INK,'Medium')
        p.label(x,2189,f"首先命中未测格  {cnt[0]} 条",27,REMOTE if cnt[0] else TEAL,'Bold')
    p.label(75,2257,'整路预测共 41 个不同的未测格，包含远站看到的 15 格。它们是 v475 地图上的可见性估计，没有计入实测面积。',24,MUTED)
    p.rule(75,2310,2085)


def time_panel(p,d):
    p.label(75,2365,'03   如果整路只确认一次，第 315 拍才首次预测到未测格',32,INK,'Bold')
    p.label(2085,2365,'横轴为假设的控制拍数，每拍 0.1 s',23,MUTED,anchor='rm')
    r=d['route'];q=r['controls'];l=141;b=2720;right=1354
    def x(t):return l+(right-l)*t/335
    def y(n):return b-5.3*n
    p.label(79,2437,'预计沿途去重格数',23,MUTED)
    for n in [0,10,20,30,40]:
        p.rule(l,y(n),right,GRID,1);p.label(l-15,y(n),n,22,MUTED,anchor='rm')
    p.d.rectangle((l,y(42),x(150),b),outline='#88B7D2',width=2)
    for t in (0,50,100,150,200,250,300,335):
        p.label(x(t),b+31,t,23,HEAD if t==150 else MUTED,'Bold' if t==150 else 'Regular','mm')
    z=[(x(0),b)];prev=0
    for ctl in q:
        t=ctl['tick'];val=ctl['union'];z.extend([(x(t),y(prev)),(x(t),y(val))]);prev=val
    z.append((x(335),y(prev)));p.d.line(z,fill=TAIL,width=6)
    p.rule(l,b,x(150),HEAD,7)
    p.label(x(75),y(26),'单段上限 150 拍',26,HEAD,'Bold','mm')
    p.label(x(75),y(16),'此处预测仍为 0',24,HEAD,'Medium','mm')
    p.dot((x(315),y(1)),9,TAIL,BG,2);p.d.line((x(315),y(1),x(286),y(19)),fill=TAIL,width=2)
    p.label(x(284),y(21),'315 拍  ·  首格',23,TAIL,'Bold','rm')
    p.dot((right,y(41)),8,TAIL,BG,2);p.label(right,y(41)-39,'41 格',24,TAIL,'Bold','rm')
    a=1445
    for j,(t,sub) in enumerate([('整路共 335 拍','312 拍平移、22 拍转向、1 拍确认。'),
        ('若在首段停下，共 150 拍','右转 14 拍、倒行 135 拍（5.40 m）、确认 1 拍。'),
        ('余段需要 186 拍','分两段多一次确认，合计 336 拍。')]):
        h=2455+j*118;p.label(a,h,t,26,INK,'Bold');p.label(a,h+51,sub,23,MUTED)
    p.rule(75,2822,2085,FRAME)
    z=d['sensitivity']
    require(z['source']==[-91,-39] and z['first_unknown']==[110,-39] and z['nearest_closed_boundary_cells']==200.5
         and z['frontier_count']==191 and not z['extended_96x120']['unknown'],'distance witness')
    p.label(75,2878,'04   事后距离复核  ·  即使连续改变射线角度，也够不到首个合格未测格',31,INK,'Bold')
    p.label(2085,2878,'149 拍放宽区域含停留点，共 34,592 格',23,MUTED,anchor='rm')
    p.label(75,2942,'离放宽区域最近、与实测支撑共边且未被否决的未测格，格心相距 8.04 m。计入末格的半格宽，最近边界仍有 8.02 m。',24,INK)
    left=142;right=2009
    def xx(u):return left+(right-left)*u/200.5
    y0=3074
    p.rule(left,y0,right,FRAME,4)
    for t,txt,col in [(0,'放宽区域最东侧',INK),(60,'原预测 2.40 m',HEAD),(120,'事后延长至 4.80 m',TAIL),(200.5,'最近合格边界 8.02 m',REMOTE)]:
        a=xx(t);p.d.line((a,y0-12,a,y0+13),fill=col,width=4)
        anchor='lm' if not t else 'rm' if t>200 else 'mm'
        p.label(a,y0-49,txt,25,col,'Bold',anchor);p.label(a,y0+46,f'{t:g} 格',23,col,'Medium',anchor)
    p.label(75,3180,'以 96 个原方向把预测半径延长到 120 格，仍无命中。120 格取自 HT 局部图半宽，此处没有测量传感器的真实量程。',24,MUTED)
    p.rule(75,3221,2085,FRAME)
    p.label(75,3268,'旧档边界    v475–579 共 105 次拒绝，仿真车保持静止。v580 只有末次回读与观测，随后中断。未获得 120 s 成绩。',24,INK)
    p.label(75,3320,'结论范围    放宽区域内预测为零，不依赖原站点名单。移动后会新增多少实测仍未知，本图未引用任何后续中继实走。',23,MUTED)


def draw(d):
    r=d['route'];control=r['controls'];a=d['disk_rays'];b=d['cross_rays']
    require(d['through']==475 and len(d['poses'])==475 and r['first_gain']['tick']==315 and
        a['sources']==34591 and a['rays']==3320736 and b['sources']==35150 and a['unknown']==b['unknown']==0
        and control[313]['union']==0 and control[314]['union']==1 and control[-1]['union']==41 and
        r['head']['ticks']==150 and r['tail']['ticks']==186 and r['original_step']==[0.,0.]
        and r['candidates'][1]['ticks']==335 and d['legacy_outcome']['refusal_intervals']==105,'plot binding')
    p=Sheet(2160,3382);checks=[]
    header(p,'Tunnel v475  |  放宽 149 拍内的候选视点，仍看不到未测格',
           '旧策略拒绝派发，车心停在 (−9.60, −0.96) m。远处能看到未测格，但两条已核验的候选整路都要 335 拍，超过本段 150 拍上限。',
           '旧截尾仿真  ·  离线诊断',TEAL)
    overview(p,d,checks);fans(p,d,checks);time_panel(p,d)
    p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(page=p.im.size,labels=len(p.labels),text_bounds_and_collisions='pass',
        maps=checks,sha256={NAME+ext:digest(OUT/(NAME+ext)) for ext in ('.png','.json')}))


if __name__=='__main__':
    draw(run() if '--recheck' in sys.argv else json.loads((OUT/(NAME+'.json')).read_bytes()))
