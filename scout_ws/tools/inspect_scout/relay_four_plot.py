"""Draw only after the independent relay01 joint reviews have closed."""
from math import dist,pi,cos,sin,hypot
import json
from draw import OUT,require,INK,MUTED,BG
from door_run import digest
from indoor391_plot import Sheet
from frontier_plot import equal_xy_transform,check_xy_fit
from relay_four_join import OUTPUT,NAME,PACK,sealed,read,save
BLUE='#1B5D9D';GREEN='#027865';ORANGE='#AE4C0A';RUST='#98373A';PLUM='#7155A0'
GRAY='#6B7F8E';GRID='#D2DEE2';TINT='#EBF3F5';BLACK='#102E43'
L=74;R=2166;SIZE=(2240,1990)
def dash(p,a,b,color,w=2,gap=9):
    d=dist(a,b);dx=(b[0]-a[0])/d;dy=(b[1]-a[1])/d
    def pos(r):return (a[0]+r*dx,a[1]+r*dy)
    for i in range(0,int(d),gap*2):p.d.line((*pos(i),*pos(min(i+gap,d))),fill=color,width=w)
def background(p,box,col):
    p.d.rounded_rectangle(box,14,fill=col)
def heading(p,x,y,n,text):
    p.label(x,y,n,27,GREEN,'Bold');p.label(x+62,y,text,32,INK,'Bold')
def label(p,x,y,text,sz=23,col=MUTED,weight='Regular',anchor='lm'):p.label(x,y,text,sz,col,weight,anchor)
def map_panel(p,d):
    heading(p,L,240,'01','七次到站后，实走轨迹才分开')
    for x,col,s in [(L,BLUE,'四臂共用轨迹'),(378,ORANGE,'三种中继多走的一段')]:
        p.rule(x,301,x+46,col,8);label(p,x+60,301,s,23,INK)
    dash(p,(797,301),(841,301),'#869BA5',3,6);label(p,856,301,'固定先验半径 3 m',23,INK)
    xb=(-10.95,3.8);yb=(-3.65,3.9)
    xy,box,s=equal_xy_transform(xb,yb,135,355,965,504)
    a,b,c,e=box
    seq=d['traces']['baseline']['xyyaw_m_rad'];rel=d['traces']['relay']['xyyaw_m_rad']
    allpts=[z[:2] for z in seq+rel]+[(x,y) for x in (-3,3) for y in (-3,3)]
    check=check_xy_fit(allpts,xb,yb,box,xy,20)
    p.d.rectangle(box,fill='white')
    for x in (-10,-8,-6,-4,-2,0,2):
        u=xy(x,0)[0];p.d.line((u,b,u,e),fill=GRID,width=1);label(p,u,e+24,x,21,MUTED,anchor='mm')
    for y in (-3,-2,-1,0,1,2,3):
        v=xy(0,y)[1];p.rule(a,v,c,GRID,1);label(p,a-15,v,y,21,MUTED,anchor='rm')
    label(p,a-15,b-10,'Y / m',21,MUTED,anchor='rm');label(p,c,e+24,'X / m',21,MUTED,anchor='rm')
    u,t=xy(0,0);r=3*s
    for ang in range(0,360,6):p.d.arc((u-r,t-r,u+r,t+r),ang,ang+3,fill='#7694A2',width=3)
    p.d.rectangle(box,outline='#9FB3BE',width=2)
    common=[xy(*pt[:2]) for pt in seq[:475]]
    p.d.line(common,fill=BLUE,width=7,joint='curve')
    for i,j in [(102,118),(202,216),(273,286),(406,425)]:p.arrow(common[i-1],common[j-1],BLUE,5,17)
    added=[xy(*pt[:2]) for pt in rel[474:506]]
    p.d.line(added,fill=ORANGE,width=9);p.arrow(added[0],added[-1],ORANGE,7,17)
    p.dot(common[0],8,INK);label(p,u-5,t-31,'起点',22,INK,'Medium','mm')
    for k,v in enumerate(d['all_arms']['baseline']['metric']['arrivals'],1):
        u,t=common[v-1];p.dot((u,t),17,BLUE,'white',2);label(p,u,t-1,str(k),21,'white','Bold','mm')
    u,t=common[306];p.dot((u,t),8,GREEN)
    label(p,u,t-36,'v307 末次新增',22,GREEN,'Bold','mm')
    u,t=added[-1];p.dot((u,t),8,ORANGE)
    p.d.line((u,t,u+19,t+31,u+66,t+31),fill=ORANGE,width=2)
    label(p,u+78,t+31,'倒行 0.68 m',23,ORANGE,'Bold')
    label(p,u+78,t+74,'终点 (−8.92, −0.96) m',21,ORANGE,'Medium')
    label(p,a+3,930,'车心 v180、整车 v198 离圈。第七站后车头由南转西，倒行向东。',23,MUTED)
    return dict(bounds_m=[xb,yb],box_px=box,scale=s,fit=check)

def area_panel(p,d):
    heading(p,1180,240,'02','四臂的累计实测面积逐帧相等')
    p.rule(1183,301,1230,GREEN,7);label(p,1245,301,'共用一条曲线，按 4 cm 世界格去重，先验不计入',23,INK)
    left=1281;right=2146;top=355;bottom=859
    x=lambda t:left+(right-left)*t/120
    y=lambda m:bottom-(bottom-top)*m/120
    p.d.rectangle((left,top,right,bottom),fill='white')
    p.d.rectangle((x(30.6),top,right,bottom),fill='#EFF7F4')
    for a in range(0,121,20):
        p.rule(left,y(a),right,GRID,1);label(p,left-18,y(a),a,21,MUTED,anchor='rm')
        u=x(a);p.d.line((u,top,u,bottom),fill=GRID,width=1);label(p,u,bottom+24,a,21,MUTED,anchor='mm')
    p.d.rectangle((left,top,right,bottom),outline='#9FB3BE',width=2)
    label(p,left-15,top-23,'m²',22,MUTED,anchor='rm')
    pts=[(x(t),y(n/625)) for t,n in zip(d['time_s'],d['common_measured_cells'],strict=True)]
    dash(p,(x(30.6),top),(x(30.6),bottom),GREEN,2)
    dash(p,(x(47.4),top),(x(47.4),bottom),ORANGE,2)
    p.d.line(pts,fill=GREEN,width=7,joint='curve')
    for i in (0,306,474,1200):p.dot(pts[i],8,GREEN if i!=474 else ORANGE)
    label(p,x(30.6)-12,top+26,'30.6 s',23,GREEN,'Bold','rm')
    label(p,x(47.4)+12,top+26,'47.4 s',23,ORANGE,'Bold')
    label(p,right-14,y(104.1152)-30,'104.1152 m²',26,GREEN,'Bold','rm')
    label(p,x(47.4)+25,y(84),'v475  首次不同动作',26,ORANGE,'Bold')
    label(p,x(47.4)+25,y(70),'此后没有新增实测格',25,INK)
    label(p,x(47.4)+25,y(51),'末次增长距结束 89.4 s',24,INK)
    label(p,x(47.4)+25,y(36),'四臂积分均为',23,MUTED)
    label(p,x(47.4)+25,y(24),'11,277.70224 m²·s',31,GREEN,'Bold')
    label(p,left+17,y(4.8096)-6,'4.8096 m²',21,GREEN,'Bold')
    label(p,1180,930,'到 100 m² 用时 27.4 s，120 s 内均未达到 125 m²。',23,MUTED)
    label(p,R,930,'经过时间 / s',22,MUTED,anchor='rm')

def forks(p,d):
    p.rule(L,978,R)
    heading(p,L,1028,'03','从第七站起逐拍看实控')
    label(p,R,1028,'局部时间轴  ·  每小格 0.1 s  ·  控制在源帧发出，下一帧读回',23,MUTED,'Medium','rm')
    x=lambda v:320+(v-475)*52.2
    for v,txt in [(475,'v475  中继首发'),(489,'v489  中继开始倒行'),(502,'v502  重选'),(506,'v506  停车')]:
        label(p,x(v),1092,txt,23,ORANGE if v!=489 else INK,'Bold','lm' if v==475 else 'mm')
    palette={'pivot':PLUM,'reverse':ORANGE,'refusal':'#DBE5EA'}
    for key,cap,top in [('baseline','基线',1124),('relay','中继三臂',1200)]:
        label(p,L,top+29,cap,27,INK,'Bold')
        for v in range(475,510):
            kind=d['traces'][key]['class_by_interval'][v-1];col=palette[kind]
            if kind=='reverse' and v>=502:col='#853E18'
            p.d.rectangle((round(x(v)),top,round(x(v+1))-1,top+57),fill=col)
            for z in (top,top+49):p.d.line((round(x(v)),z,round(x(v)),z+8),fill='white',width=2)
    label(p,(x(475)+x(510))/2,1152,'预算内无正收益方案，保持静止',24,INK,'Medium','mm')
    for i,j,caption,col in [(475,489,'原地右转 14 拍，共 90°','white'),(489,502,'向东倒行 13 拍，0.52 m','white'),
                            (502,506,'4 拍 · 0.16 m','white'),(506,510,'静止',INK)]:
        label(p,(x(i)+x(j))/2,1228,caption,23,col,'Bold','mm')
    label(p,L,1304,'v475 回读第七次到站，三臂发出 −0.12 rad，基线为零。v476 首见姿态差，v490 首见位置差。',25,INK)
    label(p,R,1304,'局部 47.4–50.9 s',22,MUTED,anchor='rm')
    for x0,head,line1,line2 in [
        (L,'v502  第一次撤销后，同帧改线','A 格 (−107, −24) 重新入窗。地面仍在，未发尾段缺西向分。','原计划预测整路新增 41 格，切点前实增 0 格。重选后仍倒行。'),
        (1138,'v506  第二次撤销后，路径为空','B 格 (−103, 0) 入窗后同样缺分。此帧刚读回末次 4 cm。','改线后预测整路新增 48 格，实增 0 格。此后 695 拍静止。')]:
        background(p,(x0,1347,x0+1028,1520),TINT)
        label(p,x0+27,1380,head,26,INK,'Bold');label(p,x0+27,1437,line1,24,INK);label(p,x0+27,1481,line2,24,MUTED)

def totals(p,d):
    label(p,L,1574,'实际运动',26,INK,'Bold')
    columns=[(941,'总路程 / m'),(1196,'倒行 / m'),(1432,'拒绝 / 拍'),(1756,'最长静止 / s'),(2110,'抵达中继切点')]
    for x,s in columns:label(p,x,1574,s,23,MUTED,'Medium','rm')
    p.rule(L,1603,R)
    for y,k,title in [(1640,'baseline','基线  baseline'),(1701,'rolling','中继  rolling、truncate、arrival（各自）')]:
        q=d['all_arms'][k]['metric']
        label(p,L,y,title,25,BLUE if k=='baseline' else ORANGE,'Bold')
        vals=['%.5f'%q['distance_m'],'%.5f'%q['reverse_m'],q['counts']['refusal'],'%.1f'%(q['rest_intervals']/10),
              '未派发' if k=='baseline' else '0 / 2 次']
        for (x,_),s in zip(columns,vals):label(p,x,y,s,25,INK,'Medium','rm')
    p.rule(L,1736,R)
    label(p,L,1777,'基线的 72.7 s 含到站确认 1 拍。两次中继均未到切点，切点后可比较样本为 0，无法估计保留尾段或改终姿的收益。',25,INK,'Medium')
    label(p,L,1830,'三项预登记积分差均为 0。中继每臂少拒发 31 拍，介入后实增 0 格。每种策略各跑一次，v1201 仅签收。旧版 v580 中断记录未混入。',24,MUTED)
    p.rule(L,1872,R)
    label(p,L,1910,'清退记录  ·  truncate 原主管于 12 月 21 日 03:58 返回，外层当时仍持锁。12 月 22 日重启后 12:01 才复核宿主并试取新锁。',23,MUTED)
    label(p,L,1951,'旧锁释放时刻未知。时间为北京时间。来源  ·  tunnel120_relay01 原始双档、实体回读与两份独立联表。',22,MUTED)

def draw():
    _,_,h=sealed();d=read(OUTPUT);require(h==d['formal_review_sha256'] and digest(PACK)==d['raw_audit_sha256'],'joined data')
    p=Sheet(*SIZE)
    label(p,L,65,'中继让车多倒行 0.68 m，实测面积没有增加',48,BLACK,'Bold')
    label(p,R,65,'Tunnel120   /   四臂闭环仿真',27,GREEN,'Bold','rm')
    label(p,L,137,'全部实测增长都发生在控制分歧之前。三种中继的实际控制完全相同，轨迹合并显示。每臂 1,201 帧、1,200 拍。',27,MUTED)
    p.rule(L,184,R)
    check=map_panel(p,d);area_panel(p,d);forks(p,d);totals(p,d)
    p.save(NAME);img=OUT/(NAME+'.png')
    save(OUT/(NAME+'_layout.json'),dict(size=SIZE,text_checked=len(p.labels),map=check,source_sha256=digest(OUTPUT),png_sha256=digest(img)))
if __name__=='__main__':draw()
