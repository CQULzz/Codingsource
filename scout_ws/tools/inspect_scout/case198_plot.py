"""Verify two saved production queries without planning, playback, ROS or motion.

The mean arm is a retrospective query. Only the directional Path is in the original
navigation publication. Compare symbols, Path, controller substeps and HT directly.
"""
from math import dist, remainder, tau, degrees, atan2, cos, sin
from pathlib import Path
import json,sys
import numpy as np
from PIL import Image
from draw import OUT,WS,BG,INK,MUTED,rgb,require
from indoor391_plot import Sheet,header,near,BLUE,TEAL,AMBER,RED,PURPLE,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from door_run import aligned,digest
from sensor_run import command
from real667_grid import load_grid,cell
from indoor391_map import read_wire
from ingress_wire import decode
sys.path.insert(0,str(WS/'src/scout_navigation'))
from scout_navigation.motion import geometry,advance,centre
sys.path.pop(0)

REF=WS/'evidence/navigation/reversibility/case198_01.json'
ARCH=Path('/mnt/data/scout_research_20261219/real86.3mx6dmo1')
FROZEN=WS/'evidence/perception/real_second_full.vX2DyW3E'
D,M='directional','mean'
SOURCES={}


def check_wire(v,ref,grid):
    d=ARCH/'frames'/f'{v:04d}';ns=ref['info']['stamp_ns']
    blobs={}
    for key in ('odom','actions','ht','navigation_status','path','global_path'):
        p=d/(key+'.cdr')
        h=digest(p);SOURCES[str(p)]=h
        require(h==ref['sha256'][key],key+' CDR digest')
        blobs[key]=p.read_bytes()
    require(ref['sha256']['ht']==grid[2]['sha256'] and grid[2]['stamp_ns']==ns,'independent HT record')
    n=decode(blobs['navigation_status'],'navigation_status',ns)
    a=read_wire(blobs['actions'],'actions',ns)[0]
    od=decode(blobs['odom'],'odom',ns)
    require(n['version']==v and n['word']==a['word'] and
            all(n.get(k)==val for k,val in ref['info'].items()) and
            aligned(n['measured_pose'],[*od['xyz'][:2],od['yaw']]) and
            n['changes']==ref['changes'] and n['stats']==ref['stats'] and
            n['measured_pose']==grid[2]['nav']['measured_pose'] and
            n['status']==grid[2]['nav']['status'] and n['prior_cells']==0,'actual receipt')
    paths={}
    for key in ('path','global_path'):
        raw=read_wire(blobs[key],'path',ns)[0]
        paths[key]=[[x,y,angle] for x,y,z,angle in raw]
    return n,paths


def measure(xy,gg):
    x,y=xy
    a,(x0,y0),_=gg
    i,j=y-y0,x-x0
    require(0<=i<241 and 0<=j<241,'sweep outside recorded map')
    return bool(a['me'][i,j] and not a['ob'][i,j] and not a['hard'][i,j])


def steps(arm):
    path=arm['local'];route=arm['route']
    require(len(arm['word'])+1==len(path) and route['integrated'] and
            route['count']==len(route['steps']) and all(any(aligned(u,v) for u in path) for v in arm['waypoints']),
            'waypoint witness')
    for c,p,q in zip(arm['word'],path,path[1:]):
        d=dist(p[:2],q[:2]);a=remainder(q[2]-p[2],tau)
        along=(q[0]-p[0])*cos(p[2])+(q[1]-p[1])*sin(p[2])
        require((near(d,0) and (c=='+' if a>0 else c=='-')) or
                (near(a,0) and near(d,abs(along)) and (c=='F' if along>0 else c=='R')),'control word')
    idx=1;p=route['pose'];rows=[]
    for j,cmd in enumerate(route['steps'],1):
        idx,d,a=command(p[:3],path,idx)
        require(dist((d,a),cmd)<1e-8 and (d or a) and idx<len(path),'step calculation')
        body,gates=geometry((0,0),p,cmd)
        body|={k[:2] for k in gates}|{centre(k) for k in gates}
        q=advance(p,cmd)
        rows.append(dict(j=j,pose=p,command=cmd,next_pose=q,waypoint_index=idx,
                         body=body,gates=sorted(gates)))
        p=q
    require(command(p[:3],path,idx)[0]==len(path) and aligned(p,route['terminal']) and
            near(sum(abs(e['command'][0]) for e in rows),route['length']) and
            near(sum(abs(e['command'][1]) for e in rows),route['turn']),'terminal geometry')
    return rows


def validate(rows,gg,mode,ref):
    m2=mode==M
    lo=1.;checks=0;unmeasured=set();bad=None
    for r in rows:
        missing=[q for q in r['body'] if not measure(q,gg)]
        unmeasured.update(missing)
        for x,y,k,l in r['gates']:
            read=cell(gg,(x,y))
            require(read['valid'],'missing current HT, historical lookup not allowed')
            s=read['s0_s7']; avg=float(np.mean(np.asarray(s,dtype=np.float32)))
            val=avg if m2 else s[k]
            checks+=1;lo=min(lo,val-l*.01)
            if val<l*.01:
                bad=dict(step=r['j'],at=r['pose'],key=[x,y,k],score=val,mean=avg,
                         selected=s[k],threshold=l*.01,cell=read,command=r['command'])
                break
        if bad:break
    require(bool(bad)!=ref['ok'] and not unmeasured,'step gate or missing measured support')
    if not bad:
        require(near(lo,ref['margin'],1e-6),'margin')
    else:
        key=ref['check']['key']; r=rows[bad['step']-1]
        require(key[:3]==bad['key'] and near(key[3],bad['score'],1e-6) and near(key[4]/100,bad['threshold'])
                and ref['step']==bad['step'] and aligned(ref['at'],bad['at']) and ref['check']['reason']=='direction'
                and ref['ht']==bad['cell']['s0_s7'] and ref['fresh']==bad['cell']['fresh'] and
                len(r['body'])==ref['check']['required'] and ref['check']['unsupported']==0,'failure evidence')
    return dict(first_rejection=bad,checks_before_or_at_stop=checks,min_margin_through_stop=lo)


def audit():
    q=json.loads(REF.read_bytes());SOURCES[str(REF.relative_to(WS))]=digest(REF)
    require(q['source']==str(ARCH),'replay directory')
    for k in ('lattice.py','motion.py'):
        p=WS/'src/scout_navigation/scout_navigation'/k
        require(digest(p)==q['modules'][k],'geometry version')
        SOURCES[str(p.relative_to(WS))]=digest(p)
    grids={v:load_grid(v)for v in (198,199)}
    n,path=check_wire(198,q['archive'][0],grids[198])
    m,empty=check_wire(199,q['archive'][1],grids[199])
    a,b=q['arms'].values()
    require(n['ok'] and n['status']=='verified' and n['word']==a['word'] and n['target']==m['target']
        and not m['ok'] and m['status']=='hybrid_budget' and not m['word'] and not any(empty.values())
        and m['changes']=={'rechecked':1,'withdrawn':1} and
        all(aligned(x,y) for key,col in [('path','local'),('global_path','waypoints')]
            for x,y in zip(path[key],a[col],strict=True)), 'published path versus offline query')
    require(a['port_sha256']==b['port_sha256'] and a['route']['pose']==b['route']['pose']==n['measured_pose']
            and all(a['route']['bridge'][k]==b['route']['bridge'][k] for k in ('root','points','word','actions'))
            and a['route']['bridge']['word']=='+F+' and
            all(aligned(arm['route']['terminal'],n['target']) for arm in (a,b)),'common query')
    out={}
    for kind,arm in q['arms'].items():
        r=steps(arm)
        checks={v:{mode:validate(r,gg,mode,(arm['route']['current'] if v==198 else arm['next'])[mode])
                   for mode in (D,M)} for v,gg in grids.items()}
        out[kind]=dict(path=arm['local'],word=arm['word'],waypoints=arm['waypoints'],
                       ticks=len(r),length_m=arm['route']['length'],turn_rad=arm['route']['turn'],
                       reverse_m=sum(-min(0,e['command'][0])for e in r),checks=checks,
                       substeps=[{k:v for k,v in e.items() if k!='body'} for e in r])
    first=next(i for i,(x,y) in enumerate(zip(out[D]['substeps'],out[M]['substeps']),1) if dist(x['command'],y['command'])>1e-8)
    require(first==q['first_command_difference']['step']==12 and out[D]['ticks']==74 and out[M]['ticks']==95
            and near(out[D]['length_m'],2.16515,5e-6) and near(out[M]['length_m'],2.54779,5e-6)
            and out[M]['checks'][198][D]['first_rejection']['step']==49 and
            near(dist(n['measured_pose'][:2],m['measured_pose'][:2]),.0834,.0001),'geometry summary')
    return dict(scope='Recorded directional Path versus an additional offline 2-D mean Roadmap query. No execution.',
        input_sha256=SOURCES,common_port_digest=a['port_sha256'],common_bridge=a['route']['bridge']['points'],
        first_difference=q['first_command_difference'],arms=out,pose_shift_m=dist(n['measured_pose'][:2],m['measured_pose'][:2]),
        archive=q['archive']),grids


def mapping(p,data,gg):
    aa=data['arms']; a=aa[D];b=aa[M]
    p.label(75,252,'01   相同起点和目标的两条计划路径',33,INK,'Bold')
    p.label(76,311,'v198 原始 HT 底图  ·  世界坐标等比例  ·  每格 4 cm',24,MUTED)
    x0,y0,n=-310,-217,60
    step=16; l,t=163,401; w=step*n
    xb=((x0-.5)*.04,(x0+n-.5)*.04);yb=((y0-.5)*.04,(y0+n-.5)*.04)
    xy,box,s=equal_xy_transform(xb,yb,l,t,w,w)
    z=b['checks'][198][D]['first_rejection']
    pts=[q[:2]for arm in (a,b)for q in arm['path']]+[z['cell']['xy_m']]
    result=check_xy_fit(pts,xb,yb,box,xy,12)
    mask,(ox,oy),meta=gg
    crop=np.s_[y0-oy:y0-oy+n,x0-ox:x0-ox+n]
    key=np.zeros((n,n),np.uint8)
    for j,k in enumerate(('me','valid','ob','hard'),1):key[mask[k][crop]]=j
    pal=['#E3E7EA','#D7E3DD','#ECF4F2','#D4BBC4','#A78E9C']
    buf=np.array([rgb(c)for c in pal],np.uint8)[key[::-1]]
    p.im.paste(Image.fromarray(buf).resize((w,w),getattr(Image,'Resampling',Image).NEAREST),(l,t))
    for i in range(-310,-250,10):
        u=xy(i*.04,0)[0]
        if u<=l+18:continue
        p.d.line((u,t,u,t+w),fill='#CADCD9',width=1)
        p.label(u,t+w+24,f'{i*.04:.1f}',21,MUTED,'Medium','mm')
    for j in range(-210,-157,10):
        v=xy(0,j*.04)[1];p.rule(l,v,l+w,'#CADCD9',1)
        p.label(l-17,v,f'{j*.04:.1f}',21,MUTED,'Medium','rm')
    p.d.rectangle(box,outline=FRAME,width=2)
    p.label(l-14,t-30,'y / m',22,MUTED,'Medium','rm')
    p.label(l+w+12,t+w+23,'x / m',22,MUTED,'Medium')
    for cur,col in [(a,BLUE),(b,AMBER)]:
        nodes=[xy(*q[:2]) for q in cur['path']]
        p.d.line(nodes,fill=BG,width=13,joint='curve')
        p.d.line(nodes,fill=col,width=7,joint='curve')
        for q in cur['waypoints'][1:2]:p.dot(xy(*q[:2]),13,BG,col,5)
    p.d.line([xy(*q[:2]) for q in data['common_bridge']],fill=INK,width=8)
    # Draw arrowheads in order of traversal, even on reverse gear.
    for cur,j,col in [(a,11,BLUE),(a,33,BLUE),(b,13,AMBER),(b,28,AMBER),(b,50,AMBER)]:
        f=cur['path'][j-1];e=cur['path'][j]
        if dist(e[:2],f[:2])>.01:p.arrow(xy(*f[:2]),xy(*e[:2]),col,6,17)
    def tag(q,dx,dy,txt,c=INK,shape='dot'):
        u,v=xy(*q[:2]);x=u+dx;y=v+dy
        p.d.line((u,v,x,y),fill=c,width=2)
        if shape=='dot':p.dot((u,v),10,c,BG,2)
        elif shape=='ring':p.dot((u,v),13,BG,c,5)
        elif shape=='square':p.d.rectangle((u-10,v-10,u+10,v+10),fill=c,outline=BG,width=2)
        p.label(x,y+(23 if dy>0 else -23),txt,22,c,'Bold','mm')
    tag(a['path'][0],114,-44,'记录起姿')
    tag(a['waypoints'][0],-76,63,'共同接入点')
    tag(a['waypoints'][1],-133,-39,'方向层中间点',BLUE,'ring')
    tag(b['waypoints'][1],125,-32,'均值路径第 49 步车心',AMBER,'ring')
    tag(z['cell']['xy_m'],-207,13,'第 49 步前缘读格',RED,'square')
    tag(a['path'][-1],-154,-59,'共同目标',TEAL)
    # Distinct marker for gear change at westernmost x.
    a1=min(b['path'],key=lambda q:q[0])
    tag(a1,-87,51,'改为倒行',AMBER,'ring')
    for j,(c,label) in enumerate(zip(pal,['未知','实测缺分','实测有分','当前否决','硬障'])):
        x=125+197*j
        p.d.rectangle((x,1442,x+28,1465),fill=c,outline=FRAME)
        p.label(x+40,1453,label,21,MUTED,'Medium')
    return dict(world_m=[xb,yb],pixels_per_cell=step,check=result,
        counts=dict(zip(('unknown','me_no_score','valid','veto_not_hard','hard'),np.bincount(key.ravel(),minlength=5).tolist())))


def right(p,data):
    p.label(1228,253,'02   同一查询的两种评分方式',32,INK,'Bold')
    p.label(1228,326,'同一实姿、接入动作 +F+、站点与朝向端口。',25,INK,'Medium')
    p.label(1228,376,'终点 (−10.60, −6.72) m，航向 +63.43°。',24,MUTED)
    for j,(col,title,txt,sub) in enumerate([(BLUE,'方向层   /   原始回放存档','2.16515 m   ·   74 步   ·   无倒行','中间点 (−11.52, −7.68) m'),
                                       (AMBER,'二维均值   /   额外离线规划','2.54779 m   ·   95 步   ·   倒行 0.962 m','中间点 (−10.96, −7.60) m')]):
        y=470+180*j
        p.rule(1228,y,1278,col,7);p.label(1296,y,title,26,col,'Bold')
        p.label(1228,y+56,txt,29,INK,'Bold')
        p.label(1228,y+106,sub,23,MUTED)
    p.label(1228,834,'前 11 步相同。第 12 步方向层右转 0.12 rad，',24,INK)
    p.label(1228,877,'均值方案向前 4 cm。步数由跟踪器规则离线展开。',24,INK)
    p.rule(1228,927,2080)
    p.label(1228,986,'03   第 49 步的同格八向分数',30,INK,'Bold')
    p.label(1228,1042,'均值路径在此原地转向，前缘读格为 (−283, −199)。',23,MUTED)
    z=data['arms'][M]['checks'][198][D]['first_rejection']
    x0,dx,y0,h=1242,101,1321,191
    for i,val in enumerate(z['cell']['s0_s7']):
        x=x0+dx*i;col=RED if i==5 else '#94B9C6'
        p.d.rectangle((x,y0-val*h,x+68,y0),fill=col)
        p.label(x+34,y0+61,f'{val:.3f}',20,RED if i==5 else INK,'Bold' if i==5 else 'Medium','mm')
        p.label(x+34,y0+29,'s'+str(i),21,RED if i==5 else MUTED,'Bold' if i==5 else 'Medium','mm')
    y=y0-.65*h
    for x in range(x0-7,x0+dx*8-22,18):p.rule(x,y,x+11,INK,2)
    p.label(1228,1090,'虚线为转向门槛 0.65',21,MUTED,'Medium')
    p.label(1228,1439,'s5 为 0.540527，低于转向门槛 0.65。',25,RED,'Bold')
    p.label(1228,1490,'八向均值为 0.790270，均值判据会放行这一步。',23,INK,'Medium')


def lower(p,data):
    p.rule(75,1534,2084)
    p.label(75,1602,'04   换成 v199 地图后，固定旧起点复核两条旧路径',32,INK,'Bold')
    p.label(75,1662,'下表是同一旧动作串在两种评分下首次不通过的步号。复核从 v198 实姿开始，不代表车辆走到了这些位置。',24,MUTED)
    for x,lab in [(80,'旧路径'),(540,'按对应方向检查'),(1253,'按八向均值检查')]:
        p.label(x,1731,lab,24,MUTED,'Medium')
    p.rule(76,1768,2080,GRID,2)
    for j,(name,c,title) in enumerate([(D,BLUE,'方向层原路径'),(M,AMBER,'二维均值路径')]):
        y=1816+j*66;p.label(80,y,title,26,c,'Bold')
        for x,mode in [(540,D),(1253,M)]:
            f=data['arms'][name]['checks'][199][mode]['first_rejection']
            lab='转向' if f['command'][1] else '平移'
            p.label(x,y,f"第 {f['step']} 步    {lab}    {f['score']:.6f} < {f['threshold']:.2f}",25,INK,'Medium')
    p.rule(76,1932,2080)
    p.label(75,1990,'v199 从新实姿重新搜索',29,INK,'Bold')
    p.label(76,2048,'两次记录的车心相距 8.34 cm。原导航复核并撤销 1 条边，在搜索预算内未找到路径，局部和全局路径都为空。',25,INK)
    p.label(76,2102,'这是固定实录上的规划对照。两条计划均未执行，不能用它们推断实际通行、安全性或闭环成败。',24,MUTED)
    p.rule(76,2159,2080)
    p.label(76,2211,'来源   第二份真实记录  ·  v198、v199 原始 HT / 里程 / 路径 / 动作 / 状态  ·  额外查询来自导航组 case198_01.json  ·  无起点先验',22,MUTED)


def main():
    report,grids=audit()
    p=Sheet(2160,2280)
    header(p,'同一目标下，八向均值改变了路线和转向判断',
           '第 198 帧的方向层路径来自原始回放。二维均值路径由导航组用同版 Roadmap 另行离线规划，沿用原支撑和缺测掩码。',
           '真实记录回放   /   无执行',TEAL)
    report['map']=mapping(p,report,grids[198])
    right(p,report);lower(p,report)
    p.save('real198_direction_mean')
    report['checked_text_boxes']=len(p.labels)
    report['png_sha256']=digest(OUT/'real198_direction_mean.png')
    (OUT/'real198_direction_mean.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(report['png_sha256'])


if __name__=='__main__':main()
