"""One identical path for the two sealed stdin01 arms. Render with --recheck for CDR verification."""
from math import cos,sin,pi
import json,sys
import numpy as np
from PIL import Image,ImageColor
from draw import INK,MUTED,BG,OUT,require,font
from indoor391_plot import Sheet,header,TEAL,GRID,FRAME
from frontier_plot import check_xy_fit,equal_xy_transform
from indoor276_stdin_run import NAME,ARMS,run,write,digest

SEEN='#C6E7E1';UNKNOWN='#E9EEF2';CIRCLE='#51667B'
H='#2351AC';G='#AB470F';FWD='#007065';BACK='#752C92'


def flag(p,q,text,c=INK,size=23):
    x,y=q
    l,t,r,b=p.d.textbbox(q,text,font=font(size,'Bold'),anchor='mm')
    p.d.rounded_rectangle((l-9,t-6,r+9,b+6),6,fill=BG)
    p.label(x,y,text,size,c,'Bold','mm')


def map_panel(p,d):
    p.label(75,249,'01   两种方法共用一条实体回读轨迹',33,INK,'Bold')
    p.label(1360,249,'世界坐标 / m    ·    横纵等比例',24,MUTED,'Medium','rm')
    for x,col,t in [(80,SEEN,'累计实测'),(298,UNKNOWN,'未实测'),(490,FWD,'前进 9.038 m'),(765,BACK,'倒行 2.715 m'),(1043,CIRCLE,'起点 3 m 先验圈')]:
        p.key(x,314,col,t,24)
    chart=d['me_union'];i,j,m,n=chart['bounds'];l,r,b,t=-96,399,-200,129
    s=chart['resolution_m'];xb=((l-.5)*s,(r+.5)*s);yb=((b-.5)*s,(t+.5)*s)
    require(l<=i<=j<=r and b<=m<=n<=t,'full union outside map')
    mask=np.zeros((t-b+1,r-l+1),dtype=bool)
    mask[t-n:t-m+1,i-l:j-l+1]=np.array([list(row) for row in chart['rows']])=='1'
    require(int(mask.sum())==d['frames'][-1]['cells'],'displayed cells')
    canvas=np.zeros((*mask.shape,3),np.uint8);canvas[:]=ImageColor.getrgb(UNKNOWN);canvas[mask]=ImageColor.getrgb(SEEN)
    x0,y0,w,h=120,369,1240,825
    xy,box,ppm=equal_xy_transform(xb,yb,x0,y0,w,h)
    require(all(abs(a-z)<1.e-6 for a,z in zip(box,(x0,y0,x0+w,y0+h))),'pixel registration')
    p.im.paste(Image.fromarray(canvas).resize((w,h),getattr(Image,'Resampling',Image).NEAREST),(x0,y0))
    tr=[f['pose'][:2] for f in d['frames']]+[d['frames'][-1]['after'][:2]]
    pts=tr+[(a,z) for a in (-3,3) for z in (-3,3)]+[d['goal'][:2]]
    check=check_xy_fit(pts,xb,yb,box,xy,16)
    for x in range(-2,16,2):
        u=xy(x,0)[0];p.d.line((u,y0,u,y0+h),fill='#ACC6CA',width=1)
        p.label(u,y0+h+29,str(x).replace('-','−'),23,MUTED,anchor='mm')
    for y in range(-6,6,2):
        v=xy(0,y)[1];p.rule(x0,v,x0+w,'#ACC6CA',1)
        p.label(x0-15,v,str(y).replace('-','−'),23,MUTED,anchor='rm')
    p.label(x0-12,y0-13,'y / m',22,MUTED,'Medium','rm')
    p.label(x0+w,y0+h+29,'x / m',22,MUTED,'Medium','rm')
    p.d.rectangle(box,outline=FRAME,width=2)
    p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline=CIRCLE,width=4)
    def at(v):return xy(*tr[v-1])
    p.d.line([xy(*q) for q in tr],fill=BG,width=16,joint='curve')
    for span in d['spans']:
        if span['mode'] not in ('forward','reverse'):continue
        c=FWD if span['mode']=='forward' else BACK
        p.d.line([at(v) for v in range(span['first'],span['last']+2)],fill=c,width=9)
    for a,z in [(10,44),(80,91),(119,149),(173,208),(257,277),(280,295)]:
        p.arrow(at(a),at(z),FWD if a<231 else BACK,6,21)
    def call(v,x,y,txt,c=INK):
        q=xy(x,y);p.d.line([at(v),q],fill=c,width=2);p.dot(at(v),9,c,BG,3);flag(p,q,txt,c)
    call(1,-.4,-1.14,'v1  起点')
    call(97,4.78,1.10,'v97  整车离圈')
    call(231,9.40,1.27,'v231  首次规划到终点')
    call(300,11.15,-4.42,'v300  到达目标',BACK)
    flag(p,xy(11.15,-5.21),'(10.56, −2.88) m，135°',INK,22)
    flag(p,xy(.13,3.65),'3 m 先验边界',CIRCLE,22)
    # Heading arrow and translation are parallel but opposite on the final reverse segment.
    a=d['frames'][275]['pose'];u,v,z=a
    dx,dy=.54*sin(z),-.54*cos(z)
    p.arrow(xy(u+dx,v+dy),xy(u+dx+.96*cos(z),v+dy+.96*sin(z)),INK,5,18)
    flag(p,xy(11.69,-.80),'车头朝西北',INK,22)
    flag(p,xy(7.36,-2.64),'向东南倒行',BACK,22)
    p.label(118,1280,'底图为 v1–301 实测格并集，94.9248 m²。颜色只表示是否测到，不能据此判断通行。',24,MUTED)
    return dict(bounds_m=[xb,yb],box_px=box,union_cells=int(mask.sum()),check=check)


def costs(p,d):
    x=1430;right=2085;u=1862;v=2082
    a,b=[d['arms'][k]['metrics'] for k in ARMS];h=a['total'];g=b['total']
    p.label(x,249,'02   动作检查请求如何分配',32,INK,'Bold')
    p.label(x,323,'请求数 / 次',24,MUTED,'Medium')
    p.label(u,323,'直接 Hybrid A*',24,H,'Bold','rm');p.label(v,323,'全格 A*',24,G,'Bold','rm')
    p.rule(x,360,right,FRAME)
    for j,(txt,k) in enumerate([('直接搜索','direct_requests'),('其他决策','other_decision'),('维护','maintenance'),
                                  ('请求合计','requests'),('其中实际计算','fresh')]):
        y=401+72*j;weight='Bold' if j in (0,3) else 'Regular'
        p.label(x,y,txt,26,INK if j!=4 else MUTED,weight)
        for xx,m,c in ((u,h,H),(v,g,G)):
            p.label(xx,y,f'{m[k]:,}',28,c if j in (0,3) else INK,weight,'rm')
        p.rule(x,y+36,right,FRAME if j in (2,4) else GRID,2 if j==2 else 1)
    p.label(x,765,'合计含缓存命中。实际计算为其中的子集。',23,MUTED)
    p.label(x,831,'两组各搜索 10 次，结果逐次同路',27,INK,'Bold')
    p.label(x,887,'直接 Hybrid A* 均直连成功，共弹出 10 次。',24,H,'Medium')
    p.label(x,937,'全格 A* 均搜到目标，共弹出 274 次。',24,G,'Medium')
    p.label(x,987,'其余 291 帧，动作检查请求数逐帧相等。',24,INK)
    p.rule(x,1030,right,GRID)
    p.label(x,1084,'何时到达与停稳',27,INK,'Bold')
    p.label(x,1140,'v231–251 原地左转 135°，随后倒行 48 步。',24,INK)
    p.label(x,1190,'v300、301 零动作，v302 仅里程与回读。',24,INK)
    p.label(x,1240,'每组实驶 11.753 m，均已正常清退。',24,INK)
    p.label(x,1290,'每组 299 次运动，含 35 次原地转动。',23,MUTED)


def events(p,d):
    ev=d['events']
    p.rule(75,1340,2085)
    p.label(75,1395,'03   548 次差额全部来自这 10 次直接搜索',33,INK,'Bold')
    p.label(2085,1395,'按搜索先后等距排列    ·    前 9 次只规划一段，v231 首次给出完整路径',24,MUTED,anchor='rm')
    p.key(78,1461,H,'直接 Hybrid A*',24);p.key(368,1461,G,'全格 A*',24)
    p.label(772,1461,'最大差额在 v231（+108）。若计入其他决策和维护，两组单帧峰值均在 v21（7,008 与 7,064）。',24,INK)
    baseline=1770;step=.80
    xs=[290+i*184 for i in range(10)]
    p.label(54,1528,'直接搜索',23,MUTED,'Medium');p.label(54,1566,'请求 / 次',23,MUTED)
    for tick in (0,100,200,300):
        y=baseline-tick*step;p.rule(212,y,2085,FRAME if tick==0 else GRID,2 if not tick else 1)
        p.label(198,y,tick,21,MUTED,anchor='rm')
    for x,e in zip(xs,ev,strict=True):
        for off,k,c in [(-31,'hybrid',H),(31,'grid',G)]:
            y=baseline-step*e[k];u=x+off
            p.d.rectangle((u-24,y,u+24,baseline-1),fill=c)
            p.d.rectangle((u-25,y-40,u+25,y-7),fill=BG)
            p.label(u,y-24,e[k],24,c,'Bold','mm')
        for y,txt,c,sz in ((1810,'v'+str(e['v']),INK,25),(1869,'+'+str(e['delta']),G,26),
                (1930,'v'+str(e['next_v']),MUTED,22),(1979,e['next_maintenance'],TEAL,25)):
            p.label(x,y,txt,sz,c,'Bold' if y!=1930 else 'Regular','mm')
    for y,t in [(1810,'搜索帧'),(1869,'全格多出'),(1930,'下一帧'),(1979,'共同维护')]:
        p.label(75,y,t,24,TEAL if y==1979 else INK,'Medium')
    p.rule(75,1840,2085,GRID,1);p.rule(75,1901,2085,GRID,1)
    p.label(75,2045,'两组维护逐帧相同。上列 10 个后续帧的维护请求超过 1 次，其余各帧均为 1 次。请求量与耗时分开记录。',25,MUTED)
    p.rule(75,2097,2085,FRAME)
    p.label(75,2148,'范围    同一已知目标，每种方法只运行一次。早期 baseline 因监督器中断，repair 因关停未通过验收，均不纳入本图或排名。',23,INK)
    p.label(75,2198,'来源    Indoor276 stdin01  ·  HT、里程、局部路径、状态原文和实体回读。独立复核首次读错文件路径，修正后只复读原档，两组均未重跑。',23,MUTED)


def draw(d):
    a,b=[d['arms'][k]['metrics'] for k in ARMS]
    require([a['total']['requests'],b['total']['requests']]==[53282,53830] and
            a['total']['maintenance']==b['total']['maintenance']==585 and
            a['total']['other_decision']==b['total']['other_decision']==51865 and
            d['exits']['body_m']==97 and d['frames'][-1]['cells']==59328 and
            a['peak']['v']==b['peak']['v']==21 and a['peak']['requests']==7008 and b['peak']['requests']==7064
            and a['outcomes']=={'shot':10} and b['outcomes']=={'goal':10} and len(d['events'])==10 and
            d['events'][-1]['delta']==max(x['delta'] for x in d['events'])==108 and d['events'][-1]['v']==231 and
            [(s['mode'],s['first'],s['last']) for s in d['spans']]==[('forward',1,72),('right',73,79),('forward',80,103),
             ('left',104,110),('forward',111,230),('left',231,251),('reverse',252,299),('stop',300,301)] and
            abs(a['distance_m']-11.752935)<1e-6 and abs(a['reverse_m']-2.71529)<1e-6 and
            abs(d['frames'][251]['pose'][2]-3*pi/4)<1e-8,'figure scope changed')
    p=Sheet(2160,2256)
    header(p,'Indoor276  |  两种搜索走同一条路，动作检查请求相差 548 次',
           '两组各有 301 帧规划回执、302 次实体回读。逐帧比对原始地图、里程和局部路径，三者均相同，车辆控制与实姿也一致。',
           '闭环仿真  ·  离线核验',TEAL)
    test=map_panel(p,d);costs(p,d);events(p,d)
    p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(page=p.im.size,labels=len(p.labels),text_bounds_and_collisions='pass',map=test,
            sha256={NAME+ext:digest(OUT/(NAME+ext)) for ext in ('.png','.json')}))


if __name__=='__main__':
    draw(run() if '--recheck' in sys.argv else json.loads((OUT/(NAME+'.json')).read_bytes()))
