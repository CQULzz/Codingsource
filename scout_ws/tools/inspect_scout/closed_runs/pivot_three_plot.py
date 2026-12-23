"""Render only the three signed Indoor 30 s returns. No new inference or navigation."""
import json,math
from pathlib import Path
from math import dist,cos,sin,pi
import plot_common as P
from plot_common import INK as ink,SUB as sub,TEAL as green,BLUE as blue,DIM as line,ORANGE as orange
OUT=P.E/'visual/pivot391_prep'
G=OUT/'pivot_three.json'
assert P.digest(G)=='4ad9e645737b3bb906e8433881c3c17d3819d42afa8c14cee2e3aa113d99bb33'
data=json.loads(G.read_bytes())
P.W,P.H=2280,1760
p=P.Painter();t=p.txt
white='#FFFFFF'; dark='#123248';violet='#7046A0';red='#AF3132';soft='#EAF2F6'; later='#7C6A89';cyan='#13797D'
def hd(x,y,num,z):
    p.rect((x,y-21,x+62,y+23),green);t(x+31,y,num,24,white,True,'mm');t(x+81,y,z,32,ink,True)
def ring(x,y,r,c,fill=white,w=4):
    p.d.ellipse((x-r,y-r,x+r,y+r),fill=fill,outline=c,width=w)
def segment(points,c,w=9):
    p.line(points,c,w)
    for x,y in points:p.dot(x,y,(w-1)/2,c)
def dashed(pts,c):
    phase=0.
    for (x,y),(u,v) in zip(pts,pts[1:]):
        span=math.hypot(x-u,y-v); pos=0
        while pos<span-1e-9:
            nxt=min(span,pos+(16 if phase<16 else 26)-phase)
            if phase<16:p.line([(x+(u-x)*k/span,y+(v-y)*k/span) for k in (pos,nxt)],c,5)
            phase+=nxt-pos;pos=nxt
            if abs(phase-16)<1e-7:phase=16
            if phase>26-1e-7:phase=0
def get(k,v):return data[k]['frames'][v-301]
def pos(k,v):return get(k,v)['pose']
def coord(x,y,*_):
    assert -.65<=x<=10.9 and -2.6<=y<=.75
    return 195+x*182,433-y*182
def track(k,x,y):return [coord(*pos(k,v)) for v in range(x,y+1)]
def arm(k):return data[k]['summary']
assert all(pos('progress',v)==pos('detour',v) for v in range(301,381))
assert all(dist(pos('progress',v),pos('pivot',v))<1e-7 for v in range(301,381))
assert all(get('progress',v)['command']==[0,0] for v in range(380,441))
assert all(get('pivot',v)['command']==[0,0] for v in range(455,516))
assert get('pivot',391)['old_readers']['old_failures']==34
assert get('pivot',424)['old_readers']['both_direct']
assert data['pivot']['expected_ticks']==14 and len(data['pivot']['selected_paths']['391']['local'])==256
p.rect((0,0,P.W,164),dark)
t(65,38,'INDOOR    /    30 秒后自动返航     ·     三次闭环仿真',26,'#B0E1D8',True)
t(2215,38,'实体回读  +  原始 Path  +  同戳控制',25,'#D4E7ED',False,'rm')
t(64,98,'原地转了 11 拍，新路接管后又走 1.66 m，仍未到家',49,white,True)
t(65,143,'三轮从相同初姿出发。v380 的车心、地图与里程仍一致，原版停车，重观版向右转，绕行版前进 6 cm。v381 起只看各自的回读。',24,'#DBEBF2')
hd(63,214,'01','三条实际返程，共同段只画一次')
for i,(name,c) in enumerate([('共同实走',blue),('重观后实走',orange),('绕行实走',green),('v391 当时计划',later)]):
    x=[910,1190,1490,1765][i]
    if i==3:dashed([(x,215),(x+80,215)],c)
    else:p.line([(x,215),(x+80,215)],c,9)
    t(x+98,214,name,24,c,True)
p.rect((76,274,2187,912),white,line,2)
for x in range(11):
    u,v=coord(x,0);p.line([(u,276),(u,910)],line,2)
    t(u,941,str(x),23,sub,False,'mm')
for y in (0,-1,-2):
    u,v=coord(0,y);p.line([(78,v),(2184,v)],line if y else '#B6CBD6',2)
    t(62,v,str(y).replace('-','−'),23,sub,False,'rm')
t(2183,942,'X / m',23,sub,True,'rm');t(91,301,'Y / m',23,sub,True)
dashed([coord(*q) for q in data['pivot']['selected_paths']['391']['local']],later)
segment(track('progress',301,380),blue,11)
segment(track('detour',380,747),green,11)
segment(track('pivot',391,455),orange,11)
for v in (410,482):ring(*coord(*pos('detour',v)),10,green)
for k,v,c in [('progress',301,blue),('progress',380,red),('pivot',455,orange),('detour',744,green)]:
    u,w=coord(*pos(k,v));ring(u,w,13,c,c,3);ring(u,w,16,white,None,3)
t(195,353,'家  (0, 0)',26,green,True)
p.line([(222,381),(195,416)],green,3)
t(948,350,'v391 签发的整路  10.019 m    ·    仅为当时计划，途中又重查两次',26,later,True,'mm')
p.line([(948,382),(948,421)],later,2)
t(1730,333,'重观版停点    (8.36, 0) m',26,orange,True)
t(1730,376,'v455 首拒，v516 末回读',24,sub)
p.line([(1717,416),(1682,369),(1612,369)],orange,3)
p.line([(1752,681),(1816,617),(2050,617)],red,3)
t(1812,582,'v380 原版停点',26,red,True)
t(1812,539,'(8.56, −1.36) m',24,sub)
t(2096,851,'v301 返航触发',25,blue,True,'rm')
t(2096,887,'(10.20, −1.92) m',22,sub,False,'rm')
p.line([(2051,804),(2051,823)],blue,3)
t(397,561,'v744 回到初姿',26,green,True)
t(397,519,'v745–747 静止回读',23,sub)
t(1086,556,'沿两个临时目标绕行',26,green,True,'mm')
for v,lab,dx in ((482,'v482 重接整路',-64),(410,'v410 换段',51)):
    x,y=coord(*pos('detour',v));p.line([(x,y+15),(x+dx,y+62)],green,2);t(x+dx,y+88,lab,23,green,True,'mm')
x,y=coord(*pos('pivot',424));ring(x,y,8,orange,white,3)
p.line([(x-13,y),(x-70,y+63),(x-165,y+63)],orange,2)
t(x-178,y+63,'v424',22,orange,True,'rm')
t(176,780,'绕行版实际经过两个实测未驶枢纽，v482 才重问并签发回家整路。',25,green,True)
t(176,832,'重观版 v391 的虚线指向家，v452 和 v453 又签发新计划。实走以橙线为准。',24,sub)
t(176,875,'X、Y 等比例。三组实发动作均未使用纯先验支撑。图内空白不表示可通过。',22,sub)
hd(64,1009,'02','原地重观与接管')
p.rect((65,1061,1111,1436),soft)
for k,w in enumerate((380,391,392)):
    x=238+338*k;y=1206
    src=get('pivot',w);angle=src['pose'][2];col=orange if k==1 else ink
    ring(x,y,69,'#B8CED8',white,2);p.line([(x-62,y),(x+62,y)],line,2);p.line([(x,y-62),(x,y+62)],line,2)
    p.glyph(x,y,angle,57,col,6,17);p.dot(x,y,7,col)
    t(x,1101,'v'+str(w)+'   '+f'{math.degrees(angle):.2f}°',26,col,True,'mm')
    t(x,1317,('开始右转','整路接管','首次平移')[k],26,col,True,'mm')
    t(x,1361,('右转 0.12 rad','左转 0.12 rad','前进 4 cm')[k],24,sub,False,'mm')
t(585,1408,'车心均为 (8.56, −1.36) m。箭头为当帧朝向，下方为随后一拍实控。',23,sub,False,'mm')
hd(1157,1009,'03','获准新路时，原来的缺口仍在')
for i,(v,label,descr) in enumerate([
('v380–390','原地右转 70.31°','计划 14 拍，实转 11 拍，未到预定静扫姿态。'),
('v391','新路接管','新路含 256 姿态。原余路仍有 34 个动作未通过。'),
('v424','两格重获支撑','车心到 (8.56, −0.16) m，原方向读格仍缺分。'),
('v455–515','连续 61 拍拒发','先触及 Hybrid 限额 1 次，再触及接边限额 60 次。')]):
    y=1090+i*92
    t(1160,y,v,26,orange if i in (1,2) else ink,True);t(1366,y,label,26,ink,True)
    t(1366,y+39,descr,23,sub)
p.rect((65,1470,2214,1521),dark)
X=[94,519,853,1175,1460]
for i,z in enumerate(['返航方式','返航实走 / m','其中倒行 / m','末距家 / m','任务结果与末帧']):t(X[i],1495,z,24,white,True,'lm' if i in (0,4) else 'rm')
for i,(k,lab,col,txt) in enumerate([('progress','原版  progress',red,'v380 起拒发，v441 末回读'),('pivot','原地重观  pivot',orange,'v455 再停，v516 末回读'),('detour','绕行  detour',green,'v744 到位，v746 确认，v747 再静止一拍')]):
    y=1551+i*54
    if i%2==0:p.rect((65,y-27,2214,y+27),soft)
    vals=[lab,f"{arm(k)['return_m']:.3f}",f"{arm(k)['reverse_m']:.3f}",f"{math.hypot(*data[k]['frames'][-1]['pose'][:2]):.3f}",txt]
    for z,l in enumerate(vals):t(X[z],y,l,25,col if z==0 else ink,z in (0,1),'lm' if z in (0,4) else 'rm')
t(65,1720,'原余路缺支撑格为 (94, −19) 和 (94, −18)。方向格 (94, −12) 的 s2 在 v380–515 未通过，不能将缺分当成低分。预算拒发也不能证明无路。',23,sub)
img=OUT/'pivot_three.png';p.im.save(img)
(OUT/'pivot_layout.json').write_text(json.dumps(dict(size=p.im.size,px_per_m=[182,182],labels_checked=len(p.textboxes),sha256=P.digest(img),source=P.digest(G)),indent=2)+'\n')
