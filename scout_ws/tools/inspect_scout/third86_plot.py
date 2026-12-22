"""Render real odometry and raw HT crops. No goal execution, inferred surfaces or re-planning."""
from math import cos,sin
import sys,json
from draw import OUT,INK,MUTED,BG,font,require
from indoor391_plot import Sheet,header,TEAL,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from third86_run import NAME,run,write,digest

TRACK='#375E78';WIN1='#0C64B9';WIN2='#8242A1';PLAN='#074ABD';BAD='#B12140';HIST='#6E2A98'
QC='#DF7760';HARD='#701531';UNK='#D2DAE1';UNSCORED='#F3E6BD';MARK='#0D3140'
SCORES=('#F5CA8C','#FAE5B4','#DDF0E9','#A4D8CF','#64B6AF')
S=.04


def tag(p,x,y,text,c=INK,size=23):
    a,b,u,v=p.d.textbbox((x,y),text,font=font(size,'Bold'),anchor='mm')
    p.d.rounded_rectangle((a-7,b-5,u+7,v+5),5,fill=BG)
    p.label(x,y,text,size,c,'Bold','mm')


def diamond(p,q,c,r=13):
    x,y=q
    for d,co,w in ((r+2,BG,6),(r,c,4)):
        p.d.line([(x,y-d),(x+d,y),(x,y+d),(x-d,y),(x,y-d)],fill=co,width=w,joint='curve')


def route(p,d):
    p.label(75,245,'01   传感器记录的完整轨迹',33,INK,'Bold')
    p.label(1380,245,'平面累计 35.611 m   ·   首尾相距 0.497 m   ·   世界坐标 / m',23,MUTED,anchor='rm')
    xb=(-16.75,2.35);yb=(-1.95,5.15)
    xy,box,scale=equal_xy_transform(xb,yb,120,305,1260,470)
    l,t,r,b=box;pts=[f['pose'][:2] for f in d['frames']]
    check=check_xy_fit(pts+[d['goal'][:2]],xb,yb,box,xy,15)
    p.d.rectangle(box,fill='#F4F8FA',outline=FRAME,width=2)
    for x in range(-16,3,2):
        u=xy(x,0)[0];p.d.line((u,t,u,b),fill=GRID,width=1)
        p.label(u,b+27,str(x).replace('-','−'),22,MUTED,anchor='mm')
    for y in (-1,0,1,2,3,4):
        v=xy(0,y)[1];p.rule(l,v,r,GRID,1)
        p.label(l-16,v,str(y).replace('-','−'),22,MUTED,anchor='rm')
    p.label(l-15,t-14,'y / m',21,MUTED,'Medium','rm');p.label(r+10,b+27,'x / m',21,MUTED,'Medium')
    pix=[xy(*q) for q in pts]
    p.d.line(pix,fill=TRACK,width=7,joint='curve')
    for a,z in ((152,179),(221,243),(376,406),(456,477),(563,578)):
        p.arrow(pix[a-1],pix[z-1],TRACK,5,21)
    for k,c,v,x,y,txt in [('comparison',WIN1,92,-2.07,2.12,'v76–108'),('primary',WIN2,531,-7.46,3.87,'v519–544')]:
        i,j=d['windows'][k]['range'];p.d.line(pix[i-1:j],fill=c,width=12,joint='curve')
        for z in (i,j):p.dot(pix[z-1],7,c,BG,2)
        q=xy(x,y);p.d.line([pix[v-1],q],fill=c,width=2);tag(p,*q,txt,c,24)
    for v,x,y,text in ((1,.01,-1.15,'v1 起点'),(756,1.1,1.65,'v756 终点')):
        q=xy(x,y);p.d.line([pix[v-1],q],fill=INK,width=2)
        p.dot(pix[v-1],9,INK,BG,3);tag(p,*q,text)
    goal=xy(*d['goal'][:2]);lab=xy(-6.34,-1.05)
    p.d.line([goal,lab],fill=BAD,width=2);diamond(p,goal,BAD,11)
    tag(p,*lab,'v97 锁定目标',BAD)
    p.label(120,851,'箭头沿采集时间前进。两段着色轨迹为预登记窗口，红菱形为固定目标。',24,MUTED)
    x=1450
    p.label(x,245,'756 帧的规划结果',31,INK,'Bold')
    for j,(name,k) in enumerate([('未通过接入检查','unsafe_ingress'),('指定姿态支撑不足','unsupported_pose'),
                      ('无核准路网站点','no_verified_hub'),('搜索预算用尽','hybrid_budget'),('发布有效路径','verified')]):
        y=324+j*58;c=TEAL if j==4 else INK
        p.label(x,y,name,25,c,'Bold' if j==4 else 'Regular')
        p.label(2083,y,d['windows']['all']['status'][k],27,c,'Bold','rm')
        p.rule(x,y+30,2085,GRID,1)
    p.label(x,626,'仅 v97、104、105、106 获准',28,TEAL,'Bold')
    p.label(x,683,'v97 首次锁定 (−3.84, −0.92) m，朝向 0°。',24,INK)
    p.label(x,733,'后续沿用该目标。其余 752 帧的局部路径、',24,INK)
    p.label(x,782,'全局路径和动作串均为空。',24,INK)
    p.label(x,846,'未用先验，未连接控制器，未执行这些路径。',23,MUTED)
    p.rule(75,906,2085)
    return dict(box=box,xb=xb,yb=yb,check=check)


def legend(p,y):
    p.label(77,y,'HT 方向分',23,INK,'Bold')
    for i,(txt,c) in enumerate(zip(['<0.50','0.50–<0.65','0.65–<0.80','0.80–<0.90','≥0.90'],SCORES)):
        x=231+125*i;p.d.rectangle((x,y-14,x+122,y+15),fill=c)
        p.label(x+61,y,txt,19,INK,'Medium','mm')
    for x,c,txt in [(910,UNK,'未知'),(1052,UNSCORED,'实测缺分'),(1238,QC,'质量否决'),(1428,HARD,'当帧硬障')]:
        p.key(x,y,c,txt,22)
    x=1638;p.d.rectangle((x,y-12,x+26,y+13),fill=SCORES[2]);p.d.line((x+2,y+11,x+24,y-10),fill=HIST,width=4)
    p.label(x+37,y,'历史硬障',22,MUTED)
    diamond(p,(1866,y),BAD,11);p.label(1891,y,'判拒格',22,MUTED)


def crop(p,f,x,y,w,xt,yt,which,checks):
    a=f['crop'];l,r,b,t=a['bounds'];nx=r-l+1;ny=t-b+1
    xb=((l-.5)*S,(r+.5)*S);yb=((b-.5)*S,(t+.5)*S)
    xy,box,scale=equal_xy_transform(xb,yb,x,y,nx*w,ny*w)
    pts=[f['pose'][:2]]+[q[:2] for q in f['path']]+[(u*S,v*S) for u,v in f.get('stop_cells',[])+f.get('goal_cells',[])+f.get('sweep',[])]
    if 'trigger' in f:pts.append(tuple(z*S for z in f['trigger']['cell']))
    checks.append(dict(v=f['v'],box=box,xb=xb,yb=yb,check=check_xy_fit(pts,xb,yb,box,xy,9)))
    for j,row in enumerate(a['current']):
        for i,kind in enumerate(row):
            u=x+i*w;z=y+j*w;score=a['score'][j][i]
            if kind=='2':
                require(score is not None and 0<=score<=1,'valid cell')
                color=SCORES[sum(score>=q for q in (.5,.65,.8,.9))]
            else:
                require(score is None,'do not assign unknown a low score')
                color={'0':UNK,'1':UNSCORED,'3':QC,'4':HARD}[kind]
            p.d.rectangle((u,z,u+w-1,z+w-1),fill=color)
            if a['history'][j][i]=='1':p.d.line((u+1,z+w-2,u+w-2,z+1),fill=HIST,width=3 if w>9 else 2)
    for z in xt:
        u=xy(z,0)[0]
        p.d.line((u,y+ny*w,u,y+ny*w+9),fill=FRAME,width=2)
        p.label(u,y+ny*w+30,f'{z:g}'.replace('-','−'),21,MUTED,anchor='mm')
    for z in yt:
        u=xy(0,z)[1]
        p.d.line((x-8,u,x,u),fill=FRAME,width=2)
        p.label(x-14,u,f'{z:g}'.replace('-','−'),21,MUTED,anchor='rm')
    p.d.rectangle(box,outline=FRAME,width=2)
    def cell(q):return xy(q[0]*S,q[1]*S)
    def outline(cells,color,width):
        area=set(map(tuple,cells))
        for i,j in area:
            u=x+(i-l)*w;z=y+(t-j)*w
            for di,dj,line in [(-1,0,(u,z,u,z+w)),(1,0,(u+w,z,u+w,z+w)),(0,-1,(u,z+w,u+w,z+w)),(0,1,(u,z,u+w,z))]:
                if (i+di,j+dj) not in area:p.d.line(line,fill=color,width=width)
    if which=='plan':
        outline(f['goal_cells'],MARK,3)
        if f['ok']:
            q=[xy(*z[:2]) for z in f['path']]
            p.d.line(q,fill=BG,width=11,joint='curve');p.d.line(q,fill=PLAN,width=6,joint='curve')
            for z in q:p.dot(z,3,PLAN,BG,1)
            for j,z in enumerate(f['global_path'],1):
                u,v=xy(*z[:2]);p.dot((u,v),17,INK,BG,2);p.label(u,v,j,19,BG,'Bold','mm')
        else:
            p.dot(xy(*f['pose'][:2]),9,INK,BG,3)
            u,v=xy(*f['target'][:2]);p.rule(u-10,v,u+10,MARK,4);p.d.line((u,v-10,u,v+10),fill=MARK,width=4)
            for lost in f['previous_lost']:
                z=cell(lost['cell']);diamond(p,z,BAD if list(lost['cell'])==f['trigger']['cell'] else INK,12)
        return
    outline(f['stop_cells'],MARK,3)
    u,v,h=f['pose'];p.dot(xy(u,v),9,INK,BG,2)
    p.arrow(xy(u,v),xy(u+.29*cos(h),v+.29*sin(h)),INK,5,17)
    q=cell(f['front']['cell']);p.dot(q,12,PLAN,BG,3)
    z=cell(f['trigger']['cell']);diamond(p,z,BAD,15)


def plan(p,d,checks):
    p.label(75,964,'02   v97 首次获准，v98 目标停车包络内两格被质量筛选否决',32,INK,'Bold')
    p.label(2085,965,'局部 HT 同窗   ·   固定显示正西 s4   ·   格宽 4 cm',23,MUTED,anchor='rm')
    legend(p,1037)
    a,b=d['frames'][96:98]
    for j,f in enumerate((a,b)):
        x=136+j*705
        p.label(x,1113,('v97   蓝线为局部路径，编号为全局路点','v98   无新路径，目标姿态支撑不足')[j],26,INK,'Bold')
        crop(p,f if not j else dict(f,previous_lost=a['next_check']['lost']),x,1160,8,
             (-4.4,-3.8,-3.2,-2.6,-2),(-1.6,-1.0,-.4,.2,.8),'plan',checks)
    p.label(132,1836,'轮廓为目标停车包络。v98 黑点为实姿，十字为目标。两菱形标出失效格，红菱形是回执所指格。',23,MUTED)
    x=1520
    p.label(x,1112,'4 帧原始路径',27,INK,'Bold')
    for xx,t in ((x,'帧'),(x+236,'全局姿态'),(x+392,'局部姿态'),(2084,'长度 / m')):
        p.label(xx,1180,t,22,MUTED,'Medium','lm' if xx==x else 'rm')
    p.rule(x,1211,2085,FRAME)
    for j,v in enumerate(d['windows']['all']['permitted']):
        f=d['frames'][v-1];y=1251+59*j
        for xx,t in ((x,'v'+str(v)),(x+236,len(f['global_path'])),(x+392,len(f['path'])),(2084,f"{f['path_m']:.5f}")):
            p.label(xx,y,t,25,INK,'Bold' if xx==x else 'Regular','lm' if xx==x else 'rm')
        p.rule(x,y+30,2085,GRID,1)
    p.label(x,1512,'固定 v97 原起点复查旧路径',26,INK,'Bold')
    p.label(x,1568,'v98 的 2,175 个扫体格中有 2 格失效。',23,INK)
    p.label(x,1616,'旧路径 78 个方向检查仍全部通过。',23,INK)
    p.label(x,1664,'路网撤销 5 条边，计数未指明对应路径。',23,INK)
    p.label(x,1727,'v104 旧路径在 v105 失效，新路径获准。',23,INK)
    p.label(x,1775,'v107 复查 v106 路径，有 3 个方向低分。',23,INK)
    p.label(x,1823,'v107 的实际拒绝发生在接入阶段。',23,MUTED)
    p.rule(75,1886,2085)


def windows(p,d,checks):
    p.label(75,1943,'03   两个预登记窗口中，前向分达标仍可被拒绝接入',32,INK,'Bold')
    p.label(2085,1943,'沿用上方色标   ·   深色轮廓为停车包络   ·   箭头为车头朝向',23,MUTED,anchor='rm')
    p.dot((87,2012),12,PLAN,BG,2);p.label(112,2012,'前向读格，仅作诊断',23,MUTED)
    diamond(p,(468,2012),BAD);p.label(494,2012,'实际拒绝所指格',23,MUTED)
    p.label(840,2012,'紫斜线单独标识历史硬障记录，底色仍显示当帧方向分。两例停车包络内均无当帧新增实测格。',23,MUTED)
    for j,v in enumerate((85,519)):
        f=d['frames'][v-1];x=136+705*j
        p.label(x,2085,('v85   当帧质量否决  ·  向西 s4','v519   历史硬障仍生效  ·  向东 s0')[j],26,(WIN1,WIN2)[j],'Bold')
        xt,yt=((-2.4,-2,-1.6,-1.2,-.8),(-.4,0,.4,.8)) if not j else ((-9.4,-9,-8.6,-8.2), (1.6,2,2.4,2.8))
        crop(p,f,x,2134,13,xt,yt,'body',checks)
        stop=f['stop'];raw=stop['raw']
        p.label(x,2700,f"包络 {stop['cells']} 格，实测 {raw['me']} 格，可读分 {raw['scored']} 格。",24,INK,'Medium')
        p.label(x,2750,('6 格当帧质量否决，487 格支撑有效。','86 格命中过往硬障，418 格支撑有效。')[j],24,INK)
        p.label(x,2800,f"前向读格 {f['front']['score']:.4f}，诊断门槛 0.50。",24,PLAN)
        p.label(x,2850,('拒绝格 (−30, −4) 当帧无分。','拒绝格 (−228, 55) 当帧有分，v267 曾标为硬障。')[j],23,BAD,'Medium')
    x=1520
    p.label(x,2085,'按预登记窗口逐帧计数',26,INK,'Bold')
    p.label(x,2157,'时刻数 / 帧',23,MUTED)
    for u,t,c in ((1920,'v76–108',WIN1),(2084,'v519–544',WIN2)):p.label(u,2157,t,23,c,'Bold','rm')
    p.rule(x,2190,2085,FRAME)
    for j,(k,txt) in enumerate([('frames','窗口帧数'),('forward_pass','前向分 ≥ 0.50'),('full_scored','包络内全部有分'),
                   ('any_old_hard','包络内有历史硬障'),('enter','通过接入检查'),('permitted','发布路径')]):
        y=2230+61*j
        p.label(x,y,txt,23,INK)
        for u,key,c in ((1920,'comparison',WIN1),(2084,'primary',WIN2)):
            a=d['windows'][key][k];p.label(u,y,len(a) if isinstance(a,list) else a,25,c,'Bold','rm')
        p.rule(x,y+30,2085,GRID,1)
    p.label(x,2621,'v519–544 的 ENU 车底参考点',25,INK,'Bold')
    p.label(x,2679,'水平弦长 2.078 m，高差 −0.138 m。',23,INK)
    p.label(x,2728,'首尾倾角 −3.80°，横滚中位 6.45°。',23,INK)
    p.label(x,2785,'姿态受车身运动和定位误差影响。',23,MUTED)
    p.label(x,2834,'无法据此确认坡度、台阶或碰撞。',23,MUTED)
    p.rule(75,2910,2085,FRAME)
    p.label(75,2961,'数据范围    765 扫中前 9 扫早于首条 ENU，按预登记排除。有效帧号加 9 对应原扫描序号。756 帧均有同戳回执，六话题共 4,536 份原文。',23,INK)
    p.label(75,3013,'读图说明    HT 只展示指定方向，原路径逐门核对各自方向与门槛。格坐标以局部原点为基准，图轴为米。所选窗口不能估计此类路段的出现频率。',23,MUTED)


def draw(d):
    f=d['frames'];w=d['windows']
    require(w['all']['permitted']==[97,104,105,106] and d['goal']==[-3.84,-.92,0.] and
            d['lock_v']==97 and f[97]['changes']['withdrawn']==5 and f[97]['goal_check']['missing']=={'quality_now':2}
            and f[96]['next_check']['missing']=={'quality_now':2} and not f[96]['next_check']['failed_gates']
            and len(f[105]['next_check']['failed_gates'])==3 and f[106]['status']=='unsafe_ingress' and
            not f[103]['next_check']['admissible'] and f[104]['next_check']['admissible']
            and f[84]['stop']['missing']=={'quality_now':6} and f[518]['stop']['missing']=={'historical_hard':86}
            and [f[518]['trigger'][k] for k in ('first_hard','last_hard')]==[264,267] and
            f[84]['trigger']['cell']==[-30,-4] and f[518]['trigger']['cell']==[-228,55] and
            not w['comparison']['any_fresh'] and not w['primary']['any_fresh'],'figure scope')
    p=Sheet(2160,3070);checks=[]
    header(p,'16_35_48  |  756 帧实车回放中只有 4 帧发布路径',
          '有效记录跨度 75.499 s。轨迹来自采集时的里程计，回放只生成规划。每帧放行至同戳回执的中位时延为 472 ms，含冷启动。',
          '实车数据回放  ·  无执行',TEAL)
    overview=route(p,d);plan(p,d,checks);windows(p,d,checks);p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(page=p.im.size,labels=len(p.labels),text_bounds_and_collisions='pass',
        overview=overview,local_maps=checks,sha256={NAME+ext:digest(OUT/(NAME+ext)) for ext in ('.png','.json')}))


if __name__=='__main__':draw(run() if '--recheck' in sys.argv else json.loads((OUT/(NAME+'.json')).read_bytes()))
