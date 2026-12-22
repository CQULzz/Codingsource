"""Draw the v31a rate prefix only. Run --recheck to audit both input archives first."""
from math import dist,hypot
from pathlib import Path
import json,sys
from PIL import Image
import numpy as np
from draw import WS,OUT,BG,INK,MUTED,rgb,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,PURPLE,GRID,FRAME
from frontier_plot import check_xy_fit,equal_xy_transform
from tunnel120_run import audit,read,digest

PREFIX=OUT/'tunnel120_prefix.json'
PALE='#D6F0E9';SWEPT='#9DCDBE';VETO='#987584';PLAIN='#EFF3F5';GREY='#627987'
ORANGE='#B5480C';ROUTE='#973A8F';MOTION='#144EAC'
POS='#C64B04'


def dashed(p,points,color,width=4,dash=14,space=9):
    prior=0.
    for (x,y),(u,v) in zip(points,points[1:]):
        n=hypot(u-x,v-y)
        if n==0:continue
        t=0
        while t<n-1.e-6:
            phase=(prior+t)%(dash+space)
            delta=(dash-phase if phase<dash else dash+space-phase)
            if delta<1.e-6:delta=.0001
            nxt=min(t+delta,n)
            if phase<dash:
                p.d.line((x+(u-x)*t/n,y+(v-y)*t/n,x+(u-x)*nxt/n,y+(v-y)*nxt/n),fill=color,width=width)
            t=nxt
        prior+=n


def diamond(p,q,color,r):
    x,y=q
    p.d.polygon([(x-r,y),(x,y-r),(x+r,y),(x,y+r)],fill=color,outline='#FFFFFF')


def mapping(p,d):
    s=d['snapshot'];g=s['grid'];fr=d['frames'];r=s['candidates'][0];best=s['nearest_positive']
    p.label(75,248,'01   前七站的实际轨迹与停车后的候选路线',35,INK,'Bold')
    p.label(2085,250,'v528 同版地图  ·  4 cm 世界格  ·  +x 向右，+y 向上  ·  横纵等比例',24,MUTED,'Medium','rm')
    pal=np.array([rgb(k) for k in (PLAIN,PALE,SWEPT,VETO)],dtype=np.uint8)
    arr=np.array([list(row) for row in g['raster']],dtype=np.uint8)
    a,b=arr.shape
    require((a,b)==(208,425),'map revision')
    xb=(.04*(g['xmin']-.5),.04*(g['xmax']+.5));yb=(.04*(g['ymin']-.5),.04*(g['ymax']+.5))
    # Retain the native crop and reserve a real margin around the full prior circle.
    top=345;left=148
    w=b*3;h=a*3
    xy,box,scale=equal_xy_transform(xb,(yb[0]-.6,yb[1]),left,top,w,h+45)
    p.im.paste(Image.fromarray(pal[arr]).resize((w,h),getattr(Image,'Resampling',Image).NEAREST),(left,top))
    p.d.rectangle((left,top+h,left+w,top+h+45),fill=BG)
    p.d.rectangle(box,outline=FRAME,width=2)
    for x in range(-10,6,2):
        u,v=xy(x,yb[0]-.6);p.d.line((u,v,u,v+9),fill=FRAME,width=2)
        p.label(u,v+35,str(x).replace('-','−'),22,MUTED,anchor='mm')
    for y in (-3,-2,-1,0,1,2,3,4,5):
        u,v=xy(xb[0],y);p.rule(u-9,v,u,FRAME)
        p.label(u-18,v,str(y).replace('-','−'),22,MUTED,anchor='rm')
    p.label(left-18,top-28,'y / m',22,MUTED,'Medium','rm')
    p.label(left+w-1,box[3]+34,'x / m',22,MUTED,'Medium','rm')
    p.d.ellipse([xy(-3,3),xy(3,-3)],outline='#657B89',width=3)
    actual=[xy(*q['pose'][:2]) for q in fr]
    candidate=[xy(*q) for q in r['center_xy_m']]
    for q in s['sites']:
        u,v=xy(*q['xy_m'])
        if not q['first_unknown_cells']:
            if q['unvisited']: p.dot((u,v),5,BG,'#326F70',2)
            else:p.dot((u,v),4,'#678783',BG,1)
    p.d.line(actual,fill=BG,width=12,joint='curve')
    p.d.line(actual,fill=MOTION,width=7,joint='curve')
    dashed(p,candidate,ROUTE,5,15,9)
    for q in s['sites']:
        if q['first_unknown_cells']:diamond(p,xy(*q['xy_m']),POS,10)
    p.dot(xy(0,0),8,INK,BG,2)
    x0,y0=xy(0,0)
    p.d.line((x0,y0-7,x0-32,y0-50,x0-76,y0-50),fill=INK,width=2)
    p.label(x0-84,y0-51,'起点',23,INK,'Bold','rm')
    arrows=[(8,39),(16,97),(107,135),(185,216),(280,304),(402,421)]
    for i,j in arrows:
        # Use local orientation of recorded translations only.
        k=next((k for k in range(i,j) if dist(actual[k],actual[k+1])>.8),None)
        if k is not None:
            u,v=actual[k];u1,v1=actual[k+1];n=hypot(u1-u,v1-v)
            p.arrow((u,v),(u+14*(u1-u)/n,v+14*(v1-v)/n),MOTION,3,14)
    for r0 in d['arrival_stations']:
        x,y=xy(*r0['pose'][:2])
        p.dot((x,y),20,MOTION,BG,3);p.label(x,y-2,r0['id'],22,'white','Bold','mm')
    x,y=xy(*best['xy_m']);p.d.ellipse((x-16,y-16,x+16,y+16),outline=ORANGE,width=3)
    p.d.line((x,y+16,x,y+118,x+25,y+118),fill=ORANGE,width=3)
    p.label(x+35,y+118,'最近正收益站',22,ORANGE,'Bold')
    qx,qy=xy(4.32,.52)
    p.d.line((qx,qy-12,qx-24,qy-204,qx-45,qy-204),fill=ORANGE,width=3)
    p.label(qx-55,qy-204,'相距 8 cm 的两站',22,ORANGE,'Bold','rm')
    for x,c,t in [(80,PALE,'已扫未驶'),(295,SWEPT,'实测且已驶'),(529,VETO,'地图否决'),(747,PLAIN,'其他格')]:
        p.key(x,1110,c,t,23)
    p.dot((969,1110),7,BG,'#326F70',2);p.label(988,1110,'未驶站',23,MUTED)
    p.dot((1167,1110),6,'#678783',BG,1);p.label(1186,1110,'其余站',23,MUTED)
    p.rule(82,1167,121,MOTION,7);p.label(137,1167,'实际车心',23,MUTED)
    dashed(p,[(303,1167),(373,1167)],ROUTE,5);p.label(387,1167,'核验候选，未执行',23,MUTED)
    diamond(p,(696,1167),POS,11);p.label(721,1167,'预测有收益的未驶站',23,MUTED)
    p.d.ellipse((1040,1157,1060,1177),outline=GREY,width=3);p.label(1077,1167,'3 m 先验边界',23,MUTED)
    geometry=[t['pose'][:2] for t in fr]+r['center_xy_m']+[q['xy_m'] for q in s['sites']]+[(i,j) for i in (-3,3) for j in (-3,3)]
    return check_xy_fit(geometry,xb,(yb[0]-.6,yb[1]),box,xy,17)


def stations(p,d):
    x=1494
    p.label(x,334,'七次静止到站确认',29,INK,'Bold')
    xs=[x+18,x+155,x+343,x+536]
    for u,t in zip(xs,['站','回读帧','任务时刻','累计实测']):
        p.label(u,396,t,23,MUTED,'Medium','mm')
    p.rule(x-5,425,2085,FRAME)
    for j,r in enumerate(d['arrival_stations']):
        y=462+57*j
        for i,t in enumerate([r['id'],'v'+str(r['ack_v']),f"{r['ack_s']:.1f} s",f"{r['area_m2']:.2f} m²"]):
            p.label(xs[i],y,t,24,BLUE if i==0 else INK,'Bold' if i==0 else 'Medium','mm')
        p.rule(x-5,y+29,2085,GRID)
    p.label(x,908,'实走 18.46 m，其中倒行 13.78 m。',25,INK,'Medium')
    p.label(x,966,'v198 整车首次离开起点先验圆。',25,TEAL,'Bold')
    p.label(x,1020,'v60 起，已驶扫体全部由实测支撑。',24,INK)
    p.label(x,1074,'v110 起，计划的方向门不再用先验。',24,INK)
    p.label(x,1129,'v528 有 103 站，其中 74 站未驶。',24,INK)
    p.label(x,1183,'已扫未驶 54,734 格，合 87.57 m²。',24,MUTED)


def timeline(p,d):
    p.rule(75,1233,2085)
    p.label(75,1291,'02   面积先停止增长，车辆又驶至第六、七站',34,INK,'Bold')
    p.label(2085,1293,'累计实测按世界格去重  ·  先验不计入  ·  横轴从首帧起算',23,MUTED,'Medium','rm')
    l,t,r,b=160,1410,2000,1670
    x=lambda v:l+(r-l)*(v-1)/579
    y=lambda value:b-value/115*(b-t)
    p.d.rectangle((x(475),t,r,b),fill='#FBE9E2')
    for a in (0,25,50,75,100):
        p.rule(l,y(a),r,GRID)
        p.label(l-24,y(a),a,22,MUTED,anchor='rm')
    for sec in (0,10,20,30,40,50,57.9):
        u=x(sec*10+1)
        p.d.line((u,b,u,b+9),fill=FRAME,width=2)
        p.label(u,b+31,sec,23,MUTED,anchor='mm')
    p.label(80,t-47,'实测面积 / m²',23,MUTED,'Medium')
    p.label(2082,b+75,'任务时间 / s',23,MUTED,'Medium','rm')
    for v,s,col in [(307,'v307  最后新增 2 格',TEAL),(475,'v475  第七站确认，开始拒绝',AMBER)]:
        u=x(v);p.d.line((u,t,u,b),fill=col,width=3)
        p.label(u,t-44,s,25,col,'Bold','mm')
    path=[(x(q['v']),y(q['measured_m2'])) for q in d['frames']]
    p.d.line(path,fill=TEAL,width=6,joint='curve')
    for i in [0,306,474,579]:p.dot(path[i],8,TEAL,BG,2)
    p.label(x(375),y(104.1152)+43,'104.1152 m²',24,TEAL,'Bold','mm')
    p.label(x(527),y(64),'连续拒绝 10.5 s',24,AMBER,'Bold','mm')
    p.label(x(527),y(45),'最后回读 v580',23,AMBER,'Medium','mm')
    p.label(79,1767,'v474 完成最后一次平移，下一步静止确认到站。v475–579 连续 105 次拒绝，路径与动作串均为空，v476–580 全部静止。',26,INK,'Medium')
    p.label(79,1822,'到截尾时，实测面积已连续 27.3 s 未增长。105 次拒绝的候选菜单相同，地图证据摘要逐帧变化。',25,MUTED)


def budget(p,d):
    p.rule(75,1874,2085)
    p.label(75,1933,'03   v528 最近有预测收益的站点也超出 150 个控制周期',34,INK,'Bold')
    p.label(2085,1934,'每周期 0.1 s  ·  仅核对当时的两条未执行候选',23,MUTED,'Medium','rm')
    l=371;step=3.02
    for j,(n,lab,co) in enumerate([(150,'允许的周期',GREY),(327,'离散运动下界',MUTED),(335,'两条候选各需',ROUTE)]):
        y=2028+j*84
        p.label(78,y,lab,25,INK,'Medium')
        p.d.rectangle((l,y-14,l+step*n,y+14),fill=co)
        p.label(l+step*n+20,y,str(n),26,co,'Bold')
    p.d.line((l+step*150,1997,l+step*150,2224),fill=AMBER,width=3)
    p.label(78,2271,'每条候选均需 312 个平移周期、22 个转向周期和 1 个到站确认周期。',25,INK,'Medium')
    p.label(78,2325,'两条候选的车心轨迹重合，均长 12.499 m。到站时一条朝东前进，另一条朝西倒行。',24,MUTED)
    p.label(78,2379,'同图复核两串的扫体和方向门均无需先验。名义代价 14.19 s，逐步控制需 33.5 s。',24,MUTED)
    x=1501
    p.label(x,2012,'近处 54 站没有预测收益',27,INK,'Bold')
    p.label(x,2067,'这些站可提名，运动下界不超过 150。',23,MUTED)
    p.label(x,2130,'有预测收益的 8 站都在远处',27,ORANGE,'Bold')
    p.label(x,2185,'最近一站直距 12.48 m，150 个周期',23,INK)
    p.label(x,2229,'即使全速直行也最多走 9.00 m。',23,INK)
    p.label(x,2292,'该站预计可见 15 格，沿途合计 41 格。',23,INK)
    p.label(x,2336,'预测只计射线触及的首批未知格，',23,MUTED)
    p.label(x,2380,'实际新增面积没有得到验证。',23,MUTED)
    p.rule(75,2436,2085)
    p.label(77,2492,'异常退出  ·  ExternalShutdownException  ·  原始触发方未记录。缺终回执与封存，v580 只有观测与实体回读，没有该帧的导航授权。',24,AMBER,'Medium')
    p.label(77,2545,'来源  ·  tunnel120_v31a / rate_path_ticks   |   580 对观测，两档逐包一致   |   579 个执行间隔   |   v528 站点清单来自探索组，按当帧证据复核',22,MUTED)


def main():
    if '--recheck' in sys.argv:
        data=audit()
        PREFIX.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    d=read(PREFIX)
    require(not d['closed'] and d['formal_120s_score'] is None and d['zero_motion_on_all_denials']
            and d['observed_pairs_each']==580 and d['issued_receipts']==579 and
            d['last_prior_body_v']==59 and d['last_prior_gate_in_plan_v']==109 and
            d['first_outside_v']['body_distance_m']==198 and d['snapshot']['distinct_evidence_hashes_during_refusal']==105
            and d['last_translation_read_v']==474 and d['last_new_cells_v']==307 and
            d['frames'][306]['cells']-d['frames'][305]['cells']==2 and d['frames'][-1]['cells']==65072 and
            d['snapshot']['untraversed_cells']==54734 and d['refusals_by_status']=={'no_verified_service':105}
            and round(d['distance_m'],2)==18.46 and round(d['reverse_m'],2)==13.78,'caption invariants')
    p=Sheet(2160,2610)
    header(p,'Tunnel 闭环仿真  |  到达七站后，连续 105 次未获运动许可',
           '单步策略 rate_path_ticks  ·  原定 120 s，实录止于 57.9 s  ·  仅作截尾诊断，未计算正式成绩或组间差值。',
           '首臂异常退出    /    未封存',AMBER)
    layout=mapping(p,d);stations(p,d);timeline(p,d);budget(p,d)
    p.save('tunnel120_prefix')
    out=dict(source_sha256=digest(PREFIX),png_sha256=digest(OUT/'tunnel120_prefix.png'),
             map_check=layout,text_boxes_checked=len(p.labels))
    (OUT/'tunnel120_layout.json').write_text(json.dumps(out,indent=2)+'\n')
    print(out)


if __name__=='__main__':main()
