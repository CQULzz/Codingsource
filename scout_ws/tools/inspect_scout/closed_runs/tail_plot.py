"""Plot only the independently joined, signed Tunnel tail01 triplet."""
from pathlib import Path
import sys,json
from math import pi,dist,sin,cos,atan2,fsum
ROOT=Path(__file__).resolve().parents[3]/'evidence/visual/tail_three_prep'
import plot_common as R
from plot_common import digest, need
from PIL import Image
BLUE='#245DA4';RED='#B5462A';G='#007565';ORANGE='#B35C0B';VIO='#774AA2';MUT='#476475'
INK='#132F42';GRAY='#F0F5F7';GRID='#D4E2E8';PAPER='#FBFDFC'
def data():
    src=ROOT/'tail_data.json'
    need(digest(src)=='b7a22457c364bfd5a895c0323d773df3c671ace4cdea812846479be62c698dd8','sealed data')
    d=json.loads(src.read_bytes())
    S,A,L=(d['arms'][k] for k in ('strict','guarded','local_only'))
    for q in (S,A,L):
        f=q['frames'];m=q['metrics']
        need(len(f)==1201 and f[-1]['control'] is None and len([r for r in f if r['control'] is not None])==1200 and
             all(r['area_m2']==S['frames'][j]['area_m2'] and r['t_s']==j/10 for j,r in enumerate(f))
             and [r['v'] for r in f if r['arrival']]==[22,63,86,150,254,368,475]==m['arrival_versions']
             and max(b['v'] for a,b in zip(f,f[1:]) if b['cells']>a['cells'])==307
             and abs(fsum((x['area_m2']+y['area_m2'])*.05 for x,y in zip(f,f[1:]))-11277.70224)<1e-8
             and abs(f[-1]['area_m2']-104.1152)<1e-8 and not m['relay_cuts_reached'],'curve')
    need(all(q['pose']==z['pose'] and q['control']==z['control'] and q['target']==z['target']
             for q,z in zip(A['frames'],L['frames'])),'pair')
    need([a['v'] for a,b in zip(A['frames'],S['frames']) if a['control']!=b['control']]==list(range(506,516))
        and all(abs(r['control'][0]+.04)<1e-7 and r['control'][1]==0 for r in A['frames'][505:515])
        and all(row['control']==[0,0] for row in A['frames'][515:-1]+S['frames'][505:-1])
        and all(abs(r['pose'][1]+.96)<1e-8 for r in A['frames'][474:]) and
        abs(S['frames'][-1]['pose'][0]+8.92)<1e-7 and abs(A['frames'][-1]['pose'][0]+8.52)<1e-7,'final corridor')
    need(A['events']['502']['path_xyyaw']==L['events']['502']['path_xyyaw'] and
         all(q['reviews']['516']['head_reason']=='remaining_route_invalid' and q['reviews']['516']['tail_reason']=='tail_unknown'
         for q in (A,L)),'issued and unissued')
    return d,S,A,L
def dash(p,a,b,c,width=5):
    dx,dy=b[0]-a[0],b[1]-a[1];l=dist(a,b)
    if l<.001:return
    pt=lambda t:(a[0]+t*dx/l,a[1]+t*dy/l)
    for i in range(0,int(l)+1,21):p.line([pt(i),pt(min(i+12,l))],c,width)
def dashed_path(p,points,c):
    pts=[]
    for q in points:
        if pts and dist(pts[-1],q)<1e-6:continue
        if len(pts)>1:
            a,b=pts[-2:]
            if abs(dist(a,q)-dist(a,b)-dist(b,q))<1e-5:pts.pop()
        pts.append(q)
    for a,b in zip(pts,pts[1:]):dash(p,a,b,c)
def dot(p,x,y,col,n=None):
    p.dot(x,y,17,'white');p.dot(x,y,14,col)
    if n is not None:p.txt(x,y-1,str(n),19,'white',True,'mm')
    else:p.dot(x,y,5,'white')
def map_plot(p,S,A):
    t=p.txt;ox=964;oy=591;u=84
    X=lambda x:ox+x*u;Y=lambda y:oy-y*u
    box=(117,275,1266,899);p.rect(box,GRAY)
    p.d.ellipse((X(-3),Y(3),X(3),Y(-3)),'#E0ECF6','#94B0C5',3)
    for x in range(-10,4,2):
        p.line([(X(x),box[1]),(X(x),box[3])],GRID,2)
        t(X(x),925,str(x).replace('-','−'),21,MUT,False,'mm')
    for y in (-3,-2,-1,0,1,2,3):
        p.line([(box[0],Y(y)),(box[2],Y(y))],GRID,2);t(97,Y(y),str(y).replace('-','−'),21,MUT,False,'rm')
    t(104,284,'Y / m',21,MUT,True,'rm');t(1263,925,'X / m',21,MUT,True,'rm')
    def pt(row):
        x,y=row['pose'][:2];need(box[0]<X(x)<box[2] and box[1]<Y(y)<box[3],'world bounds');return X(x),Y(y)
    f=S['frames'];line=list(map(pt,f[:506]));extra=list(map(pt,A['frames'][505:516]))
    p.line(line,'white',16);p.line(line,BLUE,9);p.line(extra,ORANGE,10)
    for v in [120,212,279,430]:
        x,y=line[v-1];a,b=line[v];p.glyph(x,y,atan2(y-b,a-x),14,BLUE,5,23)
    for j,v in enumerate(S['metrics']['arrival_versions'],1):
        x,y=pt(f[v-1]);dot(p,x,y,BLUE,j)
    x,y=line[0];dot(p,x,y,INK);p.flag(x-21,y-57,'起点',INK,22)
    x,y=line[306];dot(p,x,y,G);p.line([(x,y+14),(x+46,y+101)],G,3)
    p.flag(x+47,y+113,'v307  最后新增',G,23,'lm')
    x,y=line[474];p.flag(x+31,y+71,'v475  第七站',BLUE,23,'lm')
    x,y=extra[-1];p.line([(x,y-9),(x+54,y-62)],ORANGE,3)
    p.flag(x+60,y-68,'新两组多倒行 0.40 m',ORANGE,23,'lm')
    p.flag(982,401,'3 m 先验边界',MUT,22)
    t(119,977,'编号为实际到站顺序，蓝色为共同实走段。v198 整车离开 3 m 先验圈。',24,MUT)
    return dict(origin=[ox,oy],pixels_per_m_xy=[u,u],box=box)
def curve(p,f):
    t=p.txt;x=1412;y=319;w=731;h=383
    U=lambda s:x+s*w/120
    V=lambda a:y+h-a*h/115
    p.rect((x,y,x+w,y+h),GRAY)
    p.rect((U(30.6),y,x+w,y+h),'#E4F3EF')
    for a in range(0,101,25):
        p.line([(x,V(a)),(x+w,V(a))],GRID)
        t(x-16,V(a),str(a),22,MUT,False,'rm')
    for s in range(0,121,20):
        p.line([(U(s),y),(U(s),y+h)],GRID)
        t(U(s),y+h+29,str(s),22,MUT,False,'mm')
    t(x-11,y-34,'累计实测 / m²',23,MUT,True);t(x+w+63,y+h+29,'秒',22,MUT,True,'rm')
    path=[(U(r['t_s']),V(r['area_m2'])) for r in f]
    need(all(x<=i<=x+w and y<=j<=y+h for i,j in path),'chart bounds')
    p.line(path,G,7);px,py=path[306];p.dot(px,py,9,G)
    p.line([(px,py+9),(px,y+h)],G,2)
    t(px+23,412,'30.6 s 后未再增长',27,G,True)
    t(px+23,468,'末值 104.1152 m²',26,G,True)
    t(px+23,530,'连续 89.4 s 平台',25,MUT)
    t(1353,802,'三组逐帧相等，积分均为 11,277.70224 m²·s。',27,G,True)
    t(1353,863,'实测面积取历帧直接实测格的世界坐标并集。',24,MUT)
    t(1353,911,'面积保持不变时，当前局部支撑仍可能失效。',24,MUT)
    t(1353,967,'每组 1,201 个实体观测、1,200 拍，末帧无新动作。',24,MUT)
def fork(p,S,A):
    t=p.txt
    p.line([(70,1015),(2208,1015)],GRID,3)
    t(71,1066,'03   v502 改派后，两条计划从同一车心出发',33,INK,True)
    t(2207,1066,'虚线只画 v502 原始已发 Path，实线为实走。更远的未发尾段不补画。',24,MUT,False,'rm')
    box=(110,1141,1280,1470);p.rect(box,GRAY)
    a=173.;X=lambda x:210+(x+9.6)*a;Y=lambda y:1211-y*a
    for x in range(-10,-3):
        p.line([(X(x),box[1]),(X(x),box[3])],GRID)
        t(X(x),1500,str(x).replace('-','−'),22,MUT,False,'mm')
    for y in [-1,0]:
        p.line([(box[0],Y(y)),(box[2],Y(y))],GRID);t(93,Y(y),str(y).replace('-','−'),22,MUT,False,'rm')
    t(92,1140,'Y / m',21,MUT,True,'rm');t(1278,1500,'X / m',22,MUT,True,'rm')
    for q,hue in [(S,RED),(A,VIO)]:
        pts=[(X(x),Y(y)) for x,y,w in q['events']['502']['path_xyyaw']]
        need(all(box[0]<x<box[2] and box[1]<y<box[3] for x,y in pts),'plan bounds')
        dashed_path(p,pts,hue);x,y=pts[-1];dot(p,x,y,hue)
    p.flag(1025,1168,'strict 换至 (−3.68, 0)',RED,22)
    p.flag(945,1427,'另两组保留 (−4.20, −0.96)',VIO,22)
    y=Y(-.96);x0=X(-9.6);x1=X(-8.92);x2=X(-8.52)
    p.line([(x0,y),(x1,y)],BLUE,12);p.line([(x1,y),(x2,y)],ORANGE,12)
    for x,c in [(x0,BLUE),(x1,RED),(x2,ORANGE)]:dot(p,x,y,c)
    p.line([(x1,y-15),(x1-34,y-81)],RED,3);p.flag(x1-34,y-107,'v506  原组停点',RED,23)
    p.line([(x2+7,y-13),(x2+25,y-151)],ORANGE,3);p.flag(x2+25,y-178,'v516  新两组停点',ORANGE,23,'lm')
    p.glyph(431,1440,pi,142,INK,4,16);t(447,1438,'车头向西',22,INK,True)
    t(108,1553,'车头朝西，倒行向东。v506–515 共 10 拍，每拍多倒 4 cm。两条路线的切点均未到达。',24,INK,True)
    for i,(v,c,title,body) in enumerate([
        (502,RED,'首次改派，三组仍然同控','strict 因未发尾段缺分而换路，另两组保留原段。'),
        (506,RED,'首次实控分歧','strict 替代段也因尾段缺分撤销，另两组继续倒行。'),
        (507,BLUE,'首次读到不同实姿','strict 的 X 为 −8.92 m，另两组为 −8.88 m。'),
        (516,ORANGE,'新两组同时撤销，v517 读回静止','已发余段失效，未发尾段也缺支撑。')]):
        yy=1157+i*107
        t(1345,yy,'v'+str(v),28,c,True);t(1460,yy,title,26,INK,True)
        t(1345,yy+45,body,23,MUT)
    return dict(px_per_m_xy=[a,a],bounds=box,paths_at_version=502)
def render():
    d,S,A,L=data();R.W,R.H=2280,2028;p=R.Painter();t=p.txt
    p.rect((0,0,R.W,13),G);t(66,70,'尾段复核方式改变后，两组多倒行 0.40 m，实测面积相同',49,INK,True)
    t(2206,74,'TUNNEL  /  闭环仿真',26,G,True,'rm')
    t(71,146,'同一场景，各运行 120 秒。guarded 与 local_only 的全程实控和轨迹一致，合用一条线。三组都到达 7 站。',29,MUT)
    t(70,218,'01   实际轨迹与到站',33,INK,True);t(1349,218,'02   累计实测面积',33,INK,True)
    scale=map_plot(p,S,A);curve(p,S['frames']);window=fork(p,S,A)
    p.rect((69,1610,2210,1789),GRAY)
    for i,(x,head,a,b) in enumerate([(101,'策略（同实控合并）','strict','guarded 与 local_only'),(667,'实走 / m','19.13778','19.53778'),
        (998,'倒行 / m','14.45778','14.85778'),(1327,'拒发间隔','695','685'),(1640,'末姿 ( X, Y ) / m','(−8.92, −0.96)','(−8.52, −0.96)')]):
        t(x,1644,head,24,MUT,True);t(x,1701,a,27,RED,True);t(x,1754,b,27,ORANGE,True)
    t(73,1840,'v516 逐格复核',26,INK,True)
    t(343,1840,'guarded 已发余段扫体 2,527 格中有 19 格缺支撑，109 个方向键全通过。未发尾段首步也读到其中一格。',25,INK)
    t(73,1898,'原图世界格 x = −93、y = −33…−15 在 v516 重入窗口，两组至末帧均无当前实测。缺支撑不代表发生碰撞。',24,MUT)
    t(73,1950,'三组均已清退。local_only 的宿主核查晚了 44 分 17.80 秒，确切解锁时刻未知。此延迟不计入仿真时间。',24,MUT)
    t(73,1997,'依据为原始里程、HT、实体、回执和签收的对应记录。每种策略仅一次，未观察到达切点后的效果。',22,MUT)
    image=ROOT/'tail_three.png';p.im.save(image,compress_level=6)
    with Image.open(image) as im:im.verify()
    out=dict(figure=image.name,sha256=digest(image),source=digest(ROOT/'tail_data.json'),world_map=scale,
        actual_dispatch_map=window,labels=len(p.textboxes),labels_inside_and_nonintersecting=True,
        area_equal_all_stamps=1201,different_controls=list(range(506,516)))
    (ROOT/'tail_check.json').write_text(json.dumps(out,indent=2)+'\n')
    print(out)
if __name__=='__main__':render()
