"""Render main Tunnel launch from native Path, occupancy, HT and confirmed entity feedback."""
from math import sin,cos,pi,dist
from pathlib import Path
import sys,json
from draw import OUT,INK,MUTED,BG,require,font
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from tunnel_main_run import NAME,run,digest,write

GRAY='#D2DCE3';FREE='#EBF5F0';VETO='#845067';OLD='#91B9C9';NEW='#70CEB2'
NOSE='#B84A0D';FORWARD='#11815E';PIVOT='#E0A238';STOP='#657483'
S=.04


def box_label(p,u,v,label,color=INK,size=23):
    b=p.d.textbbox((u,v),label,font=font(size,'Bold'),anchor='mm')
    p.d.rounded_rectangle((b[0]-8,b[1]-5,b[2]+8,b[3]+5),6,fill=BG)
    p.label(u,v,label,size,color,'Bold','mm')


def raster(p,rows,bounds,canvas,x,y,w,xticks,yticks,pts):
    i,j,m,n=bounds;l,r,b,t=canvas
    width=(r-l+1)*w;height=(t-b+1)*w
    xb=((l-.5)*S,(r+.5)*S);yb=((b-.5)*S,(t+.5)*S)
    xy,box,scale=equal_xy_transform(xb,yb,x,y,width,height)
    check=check_xy_fit(pts,xb,yb,box,xy,16)
    require(len(rows)==n-m+1 and all(len(s)==j-i+1 for s in rows),'map registration')
    p.d.rectangle(box,fill=GRAY)
    for iy,line in enumerate(rows):
        for ix,ch in enumerate(line):
            q=i+ix;h=n-iy
            if q<l or q>r or h<b or h>t:continue
            a=x+(q-l)*w;c=y+(t-h)*w
            p.d.rectangle((a,c,a+w-1,c+w-1),fill=(GRAY,FREE,VETO,OLD,NEW)[int(ch)])
    for tick in xticks:
        u=xy(tick,0)[0]
        p.d.line((u,y,u,y+height),fill='#AFC7CA',width=1)
        p.label(u,y+height+27,f'{tick:g}'.replace('-','−'),22,MUTED,anchor='mm')
    for tick in yticks:
        q=xy(0,tick)[1];p.rule(x,q,x+width,'#AFC7CA',1)
        p.label(x-12,q,f'{tick:g}'.replace('-','−'),22,MUTED,anchor='rm')
    p.d.rectangle(box,outline=FRAME,width=2)
    return xy,dict(check=check,xb=xb,yb=yb,box=box)


def mainmap(p,d):
    frames=d['frames'];chart=d['observed_v236']
    p.label(76,248,'01   车身离开起点 3 m 先验圈，倒车驶向目标',33,INK,'Bold')
    p.label(2085,248,'v236 观测图上叠加原始实体轨迹   ·   世界坐标 / m，+x 向右，+y 向上',24,MUTED,anchor='rm')
    for x,c,t in [(76,FREE,'实测支撑'),(301,GRAY,'未知或图外'),(562,VETO,'否决'),(740,BLUE,'实际运动方向'),(1048,NOSE,'车头朝向')]:
        p.key(x,318,c,t,24)
    pts=[z['pose'][:2] for z in frames]+[(x,y) for x in (-3,3) for y in (-3,3)]
    xy,test=raster(p,chart['rows'],chart['bounds'],(-286,126,-93,139),120,365,3,range(-10,5,2),(-3,-2,0,2,4),pts)
    p.d.ellipse((*xy(-3,3),*xy(3,-3)),outline='#586C80',width=4)
    seq=[xy(*z['pose'][:2]) for z in frames]
    p.d.line(seq,fill='white',width=14,joint='curve')
    p.d.line(seq,fill=BLUE,width=8,joint='curve')
    def position(v):return seq[v-1]
    for a,b in ((10,21),(41,55),(76,88),(143,158),(173,190),(214,228)):
        p.arrow(position(a),position(b),BLUE,7,21)
    for ver in (1,111,167,234):
        x,y,a=frames[ver-1]['pose'];v=position(ver)
        corners=[xy(x+u*cos(a)-w*sin(a),y+u*sin(a)+w*cos(a)) for u,w in ((.465,.35),(.465,-.35),(-.465,-.35),(-.465,.35))]
        p.d.polygon(corners,outline=INK,width=3)
        # Offset both endpoints equally, keeping actual yaw separate from travel direction.
        ox,oy=(.18*sin(a),-.18*cos(a)) if ver in (1,167) else (-.18*sin(a),.18*cos(a))
        first=xy(x+ox,y+oy);last=xy(x+ox+.46*cos(a),y+oy+.46*sin(a))
        p.arrow(first,last,NOSE,5,16)
        p.dot(v,6,BLUE,'white',2)
    for ver,dx,dy,label in [(1,-24,73,'v1  起点'),(111,-83,105,'v111  整车离圈'),
            (131,63,-122,'v131  首条完整路径'),(234,-81,-101,'v234  到达')]:
        a,b=position(ver);c=a+dx;e=b+dy
        p.d.line((a,b,c,e),fill=INK,width=2);p.dot((a,b),8,INK,BG,2)
        box_label(p,c,e,label)
    box_label(p,*xy(1.20,3.49),'3 m 先验边界',MUTED,22)
    p.label(122,1144,'框为 0.93 × 0.70 m 车体。末段车头朝东南，车心向西北倒行。',25,INK,'Medium')
    x=1429
    p.label(x,319,'计划与回读',29,INK,'Bold')
    for i,(ver,title,sub,tail) in enumerate([
        (93,'车心先出圈','车心在 (−2.88, 0.96) m。','此时车体仍与先验圈重叠。'),
        (111,'整车首次离圈','v110 车体最近点仍在圈内 9.2 mm。','v111 最近点已在圈外 44.2 mm。'),
        (131,'首次直达最终目标的规划','全局 5 姿态，局部 99 姿态。','余下 4.23765 m 全由实测支撑。'),
        (234,'实体到达并连续静止','目标 (−7.68, 2.88) m，朝向 −45°。','v234–236 连续静止，末次回读 v237。')]):
        y=403+183*i
        p.label(x,y,f'v{ver}',28,BLUE,'Bold')
        p.label(x+104,y,title,27,INK,'Bold')
        p.label(x,y+55,sub,24,INK)
        p.label(x,y+101,tail,24,MUTED)
        if i!=3:p.rule(x,y+144,2085,GRID)
    p.label(x,1144,'v237 有里程、HT 与回读，没有新路径。',23,MUTED)
    p.rule(75,1201,2085)
    return test


def focus(p,d):
    plan=d['full'];fr=d['frames'][130];nodes=fr['global_path'];path=fr['path']
    p.label(75,1254,'02   v131 的 4 段连接，2,182 格已经测到但车体尚未驶过',32,INK,'Bold')
    p.label(2085,1254,'仅用 v131 及以前的观测判别格子   ·   回读时刻单独核对',24,MUTED,anchor='rm')
    for x,c,t in ((78,NEW,'计划内已测未驶'),(439,OLD,'计划内已驶'),(741,INK,'全局节点'),(1007,BLUE,'局部路径')):
        p.key(x,1323,c,t,24)
    pts=[u[:2] for u in nodes+path]+[(x*S,y*S) for x,y in plan['body']]
    xy,test=raster(p,plan['rows'],plan['crop'],plan['crop'],120,1376,9,(-8,-7,-6,-5,-4),(1.5,2,2.5,3,3.5),pts)
    seq=[xy(*z[:2]) for z in path]
    p.d.line(seq,fill=BG,width=13,joint='curve')
    p.d.line(seq,fill=BLUE,width=6,joint='curve')
    for q in seq:p.dot(q,4,BLUE,BG,1)
    for i,j in ((6,17),(30,41),(54,65),(81,91)):p.arrow(seq[i],seq[j],BLUE,5,19)
    for i,z in enumerate(nodes):
        a,b=xy(*z[:2])
        p.dot((a,b),19,INK,BG,2)
        p.label(a,b-1,i+1,22,'white','Bold','mm')
        dx,dy=(0,55) if i!=4 else (7,-61)
        box_label(p,a+dx,b+dy,'v'+str(plan['global_hits'][i]),INK,22)
    p.label(123,2037,'编号从右向左。节点标注为后来读到该姿态的帧号。节点 4 的两个右转基元实际耗时 7 拍。',24,MUTED)
    x=1428
    p.label(x,1323,'原始全局路径  ·  含首尾 5 姿态',27,INK,'Bold')
    for x0,text in ((x,'节点'),(x+155,'x / m'),(x+321,'y / m'),(x+465,'朝向'),(2080,'局部序号')):
        p.label(x0,1391,text,22,MUTED,'Medium','lm' if x0==x else 'rm')
    p.rule(x,1424,2084,FRAME)
    for i,(z,j) in enumerate(zip(nodes,plan['global_at_local'])):
        y=1461+58*i
        for xx,s in zip((x+12,x+155,x+321,x+465,2080),(str(i+1),f'{z[0]:.2f}'.replace('-','−'),
                      f'{z[1]:.2f}','−45°' if i==4 else '0°',str(j))):
            p.label(xx,y,s,25,INK,'Bold' if xx==x+12 else 'Regular','lm' if xx==x+12 else 'rm')
        p.rule(x,y+29,2084,GRID,1)
    p.label(x,1779,'98 个运动基元',27,INK,'Bold')
    p.label(x,1834,'前 3 段各倒行 24 格，共 2.88 m。',24,INK)
    p.label(x,1886,'末段右转 45°，再斜向倒行 24 步。',24,INK)
    p.label(x,1938,'99 个局部姿态均按序出现在回读中。',24,INK)
    p.label(x,1990,'148 次方向检查通过，未使用先验。',24,INK)
    p.label(x,2042,'计划扫体 2,693 格中，511 格此前已驶。',23,MUTED)
    p.rule(75,2092,2085)
    return test


def bottom(p,d):
    p.label(76,2148,'03   236 个控制间隔',32,INK,'Bold')
    for x,c,t in ((625,BLUE,'倒车 195'),(970,FORWARD,'前进 3'),(1260,PIVOT,'原地转动 35'),(1680,STOP,'到位后静止 3')):
        p.key(x,2148,c,t,24)
    for j,q in enumerate(d['frames'][:-1]):
        x=135+8*j;p.d.rectangle((x,2210,x+7,2247),fill=dict(R=BLUE,F=FORWARD,S=STOP).get(q['next']['mode'],PIVOT))
    for v in (1,28,66,93,111,131,155,179,203,234):
        x=135+(v-1)*8;p.d.line((x,2248,x,2259),fill=MUTED,width=2)
        p.label(x,2284,'v'+str(v),22,MUTED,anchor='mm')
    p.label(76,2352,'v66–68 前进 0.120 m，其余平移均为倒行。v131 的 2,182 个已测未驶格中，2,175 格后来被回读扫体覆盖，另 7 格只在计划包络内。',25,INK)
    p.label(76,2406,'本轮主安装直接保存全局与局部路径，独立旁录 3,074 份消息。图为离线复核，未使用旧 v32 推断路点。倒车里程不能证明 HT 已完成倒行安全标定。',23,MUTED)


def draw(d):
    q=d['metrics'];f=d['frames'];z=d['full']
    require(q['motion_count']=={'R':195,'F':3,'+':14,'-':21,'S':3} and q['whole_out']==111 and
        q['centre_out']==93 and q['full']==131 and q['terminal']==[234,235,236] and
        [r['v'] for r in f[:-1] if r['next']['mode']=='F']==[66,67,68] and
        [round(r['body_margin_m']*1000,1) for r in f[109:111]]==[-9.2,44.2] and
        z['global_hits']==[131,155,179,203,234] and z['global_at_local']==[1,25,49,73,99]
        and [len(a['word']) for a in z['legs']]==[24,24,24,26] and
        z['transition_later']==2175 and len(z['plan_only'])==7 and all(r['next']['mode']=='-' for r in f[202:209]) and
        [round(q[k],3) for k in ('metres','reverse','forward')]==[9.113,8.993,.120],'main run captions')
    p=Sheet(2160,2470)
    header(p,'Tunnel 主安装闭环仿真  |  实驶 9.113 m，其中倒车 8.993 m',
        'v111 整车驶出先验圈，v131 首次规划到最终目标，v234 到位。以每帧原始地图、路径和下一次实体回读核对。',
        '主安装 32d4079',TEAL)
    maps=[mainmap(p,d),focus(p,d)];bottom(p,d);p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(page=p.im.size,labels=len(p.labels),text_bounds_and_collisions='pass',
        maps=maps,sha256={NAME+ext:digest(OUT/(NAME+ext)) for ext in ('.png','.json')}))

if __name__=='__main__':
    if '--recheck' in sys.argv:run()
    draw(json.loads((OUT/(NAME+'.json')).read_bytes()))
