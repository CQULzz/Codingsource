"""Publication views of the sealed six-method Tunnel193 archive."""
from pathlib import Path
from math import pi,sin,cos,hypot,degrees,dist
import json
import plot_common as P
from plot_common import INK as ink,SUB as sub,TEAL as teal,BLUE as blue,ORANGE as orange,DIM as dim
OUT=P.E/'visual/tunnel193_six';data=OUT/'six.json'
assert P.digest(data)=='613c6974f308f337d0932d40663a769671fba0f10c581b934232faeb9246b979'
q=json.loads(data.read_bytes());arms=q['arms']
base,repair,hyb,grid,mean,ps=ks=list(arms)
names={base:'稀疏路网',repair:'稀疏路网修补',hyb:'直接 Hybrid A*',grid:'完整格 A*',mean:'二维均值',ps:'二维均值 + 16 向简化'}
white='#FFFFFF';dark='#102F45';light='#E8F1F4';violet='#774699';green='#006A5B';gold='#A64711';prior='#E6F2E6'
layout={}
def new(n,title,subt,H):
    global p,t,axes
    P.W=2320;P.H=H;axes=[];p=P.Painter();t=p.txt
    p.rect((0,0,P.W,170),dark)
    t(65,36,'TUNNEL 193     /     同一目标     ·     六次闭环仿真',26,'#A9DED8',True)
    t(2255,36,'v32 终止规则     /     每种方法一次        '+str(n)+'  /  2',25,'#D6E9EF',False,'rm')
    t(65,93,title,48,white,True);t(65,145,subt,24,'#DBE8EE')
def save(name):
    path=OUT/(name+'.png');p.im.save(path)
    layout[name]=dict(size=p.im.size,checked_labels=len(p.textboxes),axes=axes,sha256=P.digest(path))
def hd(x,y,num,title):
    p.rect((x,y-22,x+62,y+22),teal);t(x+31,y,str(num),24,white,True,'mm');t(x+81,y,title,31,ink,True)
def ring(x,y,r,c=ink,w=3,bg=white):
    p.d.ellipse((x-r,y-r,x+r,y+r),fill=bg,outline=c,width=w)
def model(k):return arms[k]['summary']
def rows(k,lo=1,hi=None):return arms[k]['frames'][lo-1:hi]
def pathpoints(f):return [f[0]['pose']]+[x['after'] for x in f]
def gridbox(name,x,y,b,scale,xl,yl,radius=False,labels=20):
    a,z,c,d=b;w=(z-a)*scale;h=(d-c)*scale
    axes.append(dict(name=name,px_m=[scale,scale],bounds_px=[x,y,x+w,y+h],world=b))
    assert abs(w/(z-a)-h/(d-c))<1.e-9 and x>1 and x+w<P.W-1 and y+h<P.H-1
    def f(u,v,*args):
        assert a-1e-6<=u<=z+1.e-6 and c-1e-6<=v<=d+1e-6,(name,u,v)
        return x+(u-a)*scale,y+(d-v)*scale
    p.rect((x,y,x+w,y+h),white,dim,2)
    if radius:
        u,v=f(0,0);r=3*scale
        assert x<=u-r and u+r<=x+w and y<=v-r and v+r<=y+h
        ring(u,v,r,'#7F9D81',3,prior)
    for i in xl:
        u=f(i,c)[0];p.line([(u,y+1),(u,y+h-1)],'#A8BCC7' if i==0 else dim,2)
        t(u,y+h+22,f'{i:g}'.replace('-','−'),labels,sub,False,'mm')
    for i in yl:
        v=f(a,i)[1];p.line([(x+1,v),(x+w-1,v)],'#A8BCC7' if i==0 else dim,2)
        t(x-11,v,f'{i:g}'.replace('-','−'),labels,sub,False,'rm')
    return f
def drawpath(f,pts,col,w=6):
    ps=[f(*r) for r in pts];p.line(ps,col,w)
    for x,y in ps:p.dot(x,y,(w-1)/2,col)
def cmdtype(r):
    x,w=r['command'];return 'r' if x<0 else 'f' if x>0 else 't' if w else 's'
pal={'r':blue,'f':teal,'t':orange,'s':'#9DADB7'}
def small(k,x,y):
    m=model(k);name=names[k] if k!=base else '稀疏路网与修补 · 同轨'
    t(x,y,name,27,ink,True)
    t(x+665,y,f"{m['travel_m']:.3f} m    离圈 v{m['whole_out_v']}",22,sub,True,'rm')
    f=gridbox(name,x+22,y+40,(-8.28,3.59,-3.48,3.58),54,[-8,-6,-4,-2,0,2],[-3,0,3],True)
    rr=rows(k)
    for r in rr:
        if r['command'][0]:drawpath(f,[r['pose'],r['after']],pal[cmdtype(r)],7)
    # Give a short forward move a visible centreline even if its trace is retraced.
    for r in rr:
        if r['command'][0]>0:drawpath(f,[r['pose'],r['after']],teal,4)
    start,end=rr[0]['pose'],rr[-1]['after']
    ring(*f(*start),8,ink,3,ink);ring(*f(*end),9,ink,4)
    p.glyph(*f(*end),end[2],26,ink,4,11)
    u,v=f(-7.54,-1.48)
    t(u,v,f"倒行 {m['reverse_m']:.3f} m",23,blue,True)
    t(u,v+41,f"转动 {m['spin']} 拍    ·    {m['abs_deg']:.1f}°",23,orange,True)
def first_page():
    new(1,'二维路径简化后，原地转动从 231 拍降到 41 拍，倒行仍为 195 拍',
        '六种方法从 (0, 0, 0°) 到达 (−7.68, 2.88, −45°)，均有两拍静止确认。二维简化版路程最短，仍比稀疏路网和完整格多用 3 拍。',2020)
    hd(64,219,'01','各组实际车心轨迹')
    for x,c,lab in [(622,blue,'倒行'),(793,teal,'前进')]:
        p.line([(x,220),(x+46,220)],c,8);t(x+64,218,lab,24,ink)
    ring(993,219,10,'#7F9D81',3,prior);t(1016,219,'固定 3 m 先验',24,ink)
    t(2254,218,'XY 同比例，单位 m    ·    实心点起步，空心点到达，箭头为车头    ·    离圈按整车',24,sub,True,'rm')
    for k,x,y in [(base,81,286),(grid,834,286),(hyb,1587,286),(mean,81,799),(ps,834,799)]:small(k,x,y)
    x=1589;p.rect((x,780,2254,1252),light)
    t(x+30,827,'节省的 190 拍都来自转向',30,ink,True)
    for k,y in [(mean,898),(ps,1037)]:
        m=model(k);n=428
        t(x+30,y,names[k],25,ink,True)
        t(2222,y,f"{m['ticks']/10:.1f} s",26,ink,True,'rm')
        x0=x+30;w=596/n
        p.rect((x0,y+29,x0+596,y+67),white)
        for rr in rows(k):p.rect((x0+(rr['v']-1)*w,y+29,x0+rr['v']*w,y+67),pal[cmdtype(rr)])
    p.line([(x+32,1157),(x+74,1157)],orange,10);t(x+93,1155,'原地转动',22,ink)
    p.line([(x+247,1157),(x+289,1157)],blue,10);t(x+308,1155,'倒行',22,ink)
    p.line([(x+437,1157),(x+479,1157)],pal['s'],10);t(x+498,1155,'静止',22,ink)
    t(x+30,1210,'按实控先后排列，每拍为 0.1 仿真秒。',23,sub)
    hd(65,1336,'02','实走、确认与累计工作量')
    t(2253,1336,'请求总数已包含维护。每图上限 16,384 次，算法额外工作与耗时不同。',24,sub,True,'rm')
    xx=[87,500,697,872,1044,1241,1450,1640,1859,2100]
    headers=['方法','总拍 / 秒','倒行拍','前进拍','转动拍','绝对角 / °','总程 / m','层请求','其中维护','启动至结束 / s']
    p.rect((65,1382,2255,1438),dark)
    for i,(x,l) in enumerate(zip(xx,headers)):t(x,1410,l,23,white,True,'lm' if not i else 'mm')
    for i,k in enumerate([base,repair,grid,hyb,mean,ps]):
        m=model(k);y=1469+i*62
        p.rect((65,y-30,2255,y+30),light if i%2==0 else white)
        vals=[names[k],f"{m['ticks']} / {m['ticks']/10:.1f}",str(m['reverse']),str(m['forward']),str(m['spin']),f"{m['abs_deg']:.2f}",f"{m['travel_m']:.4f}",f"{m['counts']['requests']:,}",f"{m['counts']['maintenance']:,}",f"{m['wall_launch_s']:.3f}"]
        for idx,(x,z) in enumerate(zip(xx,vals)):
            c=blue if idx==2 else orange if idx in (4,5) else ink
            if k==ps and idx==6:p.rect((x-85,y-22,x+85,y+24),'#C8E8DE')
            t(x,y,z,25,c,idx in (0,2,4,6),'lm' if not idx else 'mm')
    p.line([(65,1845),(2255,1845)],dim,2)
    t(67,1888,'总拍含两拍静止。简化前后均无前进，倒行 8.9432 m 和 8.7580 m。相同倒行拍数并不要求里程相同，每拍的实际位移取决于路点。',24,ink)
    t(67,1935,'三米先验不计实测。各方法使用相同场景、目标与执行规则。二维两组来自另一个冻结安装，另计二维建图、A* 和视线检查，墙钟含启动与等待。',23,sub)
    t(67,1980,'每组末次回读只有实体和里程，无下一组 HT 与控制。原 v32 未保存独立控制器终锁和六话题终签。图中到达仅按原规则核对。',23,sub)
    save('six')
def second():
    new(2,'190 拍的差距中，182 拍出现在最后一段',
        '两种二维方法使用相同均值格图规则和八邻域 A*。简化版额外做 16 向视线简化，再按原方向、支撑和挡位逐动作复核。路线与实控分别取自各自原档。',1850)
    hd(64,225,'01','v28 签发不同路径，v53 才改变控制')
    t(2248,224,'两图为 v28 的 Path 局部，箭头为 v53 车头    ·    X 向右，Y 向上，单位 m',24,sub,False,'rm')
    for idx,k in enumerate([mean,ps]):
        x=95+idx*759; frame=arms[k]['dispatches']['28'];f=gridbox(k+' v28',x+45,347,(-2.07,-1.51,.535,1.09),765,[-2,-1.8,-1.6],[.6,.8,1],False)
        t(x,298,names[k],28,ink,True)
        t(x+297,298,f"{frame['xy']['xy_nodes']} 个 XY 点    ·    {len(frame['path'])} 个姿态",23,sub,True)
        route=[pt for pt in frame['path'] if pt[1]>=.56-1.e-7];c=orange if idx==0 else teal
        drawpath(f,route,c,6)
        for pt in route:ring(*f(*pt),5,c,2)
        start=rows(k,53,53)[0]['pose'];end=route[-1]
        u,v=f(*start);ring(u,v,9,ink,4);p.glyph(u,v,start[2],39,ink,4,14)
        ring(*f(*end),10,ink,4)
        t(*f(-1.77,1.025),'同一目标',22,ink,True,'mm')
        t(x+495,430,'v53 实控',24,ink,True)
        t(x+495,475,'倒行' if idx==0 else '原地右转',25,c,True)
        t(x+495,517,'5.66 cm' if idx==0 else '0.12 rad',24,c,True)
        t(x+495,606,'v54 车头',24,ink,True)
        t(x+495,649,'−45.00°' if idx==0 else '−51.88°',24,c,True)
        t(x+495,715,'实走 '+str(frame['executed']['ticks'])+' 拍',23,sub,True)
        t(u+40,v-45,'v53',22,ink,True)
    p.rect((1610,280,2255,789),light)
    for i,(v,title,lines) in enumerate([
        ('v28','原始 A* 格线相同',['中间目标 (−1.92, 0.96, 0°)。','两组首拍均为右转 0.12 rad。']),
        ('v53','同姿态，实控分叉',['车心 (−1.80, 0.72) m，朝向 −45°。','HT、里程和点云摘要仍相同。']),
        ('v54','第一次看到不同的位姿',['原版移至 (−1.84, 0.76) m。','简化版只改朝向，车心未动。'])]):
        y=319+161*i;t(1637,y,v,26,teal,True);t(1730,y,title,26,ink,True)
        for ii,l in enumerate(lines):t(1637,y+44+ii*40,l,23,sub)
    hd(64,861,'02','末段同样倒行 96 拍，转向分布不同')
    t(2250,861,'橙点是原地转向的位置，每处可能转多拍    ·    下面两图为实际回读局部，完全同尺度',23,sub,False,'rm')
    for idx,k in enumerate((mean,ps)):
        x=90+idx*1136;v=[142,134][idx];r=rows(k,v);met=arms[k]['dispatches'][str(v)]['executed']
        t(x,932,('原版  v142 起' if not idx else '简化版  v134 起'),27,ink,True)
        t(x+1017,932,f"转向 {met['spin']} 拍   /   {met['abs_deg']:.0f}°     ·     末段 {met['travel_m']:.4f} m",26,orange,True,'rm')
        f=gridbox(k+' last',x+49,982,(-7.84,-5.49,1.73,3.08),410,[-7.6,-7.2,-6.8,-6.4,-6,-5.6],[1.8,2.2,2.6,3])
        pts=[pt for pt in pathpoints(r) if pt[0]<=-5.49+1.e-8]
        drawpath(f,pts,blue,6)
        last=False;junctions=[]
        for z in r:
            spin=cmdtype(z)=='t'
            if spin and not last:junctions.append(z['pose'])
            last=spin
        assert len(junctions)==[27,2][idx]
        for pos in junctions:ring(*f(*pos),6,orange,3,white)
        ring(*f(*pts[-1]),10,ink,4)
        t(*f(-6.20,2.82),f"{len(junctions)} 处转向",29,orange,True,'mm')
        t(*f(-6.20,2.68),'连续多拍合记一处',22,sub,False,'mm')
        t(*f(-7.28,1.90),'目标在左上，车心由右向左移动',21,sub,False,'mm')
    p.line([(65,1605),(2254,1605)],dim,2)
    t(67,1653,'末段完整起姿均为 (−3.84, 1.92, 0°)。此前地图历史已经不同，原 A* 格线散列仍一致。两图取 X ≤ −5.49 m 的回读，统计覆盖整个末段。',25,ink)
    t(67,1700,'原版在不同位置交替转向。简化版以更长斜段连接，末段原地转动从 189 拍降到 7 拍。两组末段均另含两次静止确认。',25,ink)
    t(67,1747,'v28 段少 8 拍，末段少 182 拍。两组整轮净转均为 −45°，累计绝对角分别为 1,485° 和 261.87°。累计转角不能理解成在同一处打转。',24,sub)
    t(67,1796,'仅核各自实际执行。简化额外检查 5,934 对点，后处理读格从 528 次增至 75,540 次。动作层请求减少，没有涵盖全部计算。',24,sub)
    save('six_detail')
if __name__=='__main__':
    assert all(model(k)['stationary']==2 and abs(model(k)['net_deg']+45)<1.e-7 for k in ks)
    assert all(model(k)['reverse']==195 and not model(k)['forward'] for k in (mean,ps))
    assert model(mean)['spin']==231 and model(ps)['spin']==41 and model(ps)['ticks']-model(base)['ticks']==3
    assert min(ks,key=lambda k:model(k)['travel_m'])==ps and model(grid)['ticks']==model(base)['ticks']
    assert model(ps)['planar_counts']['post_pairs']==5934 and model(ps)['planar_counts']['post_grid_reads']==75540
    assert model(mean)['planar_counts']['post_grid_reads']==528
    for k,start,spin,first in ((mean,142,189,52),(ps,134,7,44)):
        z=arms[k]['dispatches'][str(start)]['executed']
        assert z['reverse']==96 and z['spin']==spin and z['stationary']==2
        assert arms[k]['dispatches']['28']['executed']['ticks']==first and rows(k,28,28)[0]['command']==[0,-.12]
        assert dist(rows(k,53,53)[0]['pose'],[-1.8,.72,-pi/4])<1e-7
        assert dist(rows(k,start,start)[0]['pose'],[-3.84,1.92,0])<1e-7
    assert abs(rows(mean,53,53)[0]['command'][0]+.0565685425)<1e-7 and rows(ps,53,53)[0]['command']==[0,-.12]
    first_page();second()
    (OUT/'six_layout.json').write_text(json.dumps(layout,ensure_ascii=False,indent=2)+'\n')
