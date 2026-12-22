"""October v22–24. Map-backed evidence, original replay vs offline alternatives."""
import json,sys
from math import cos,sin,dist
from draw import WS,OUT,INK,MUTED,BG,require
from indoor391_plot import Sheet,header,BLUE,TEAL,RED,AMBER,GRID,FRAME
from frontier_plot import equal_xy_transform,check_xy_fit
from oct86_reselect_run import NAME,run,digest,write,GOAL

PALETTE=('#A9B8C4','#E8F4EE','#D62D44','#D99334','#48333D')
BODY='#B8DED2'
ALT=[.96,-1.92,1.1071487177940904]
W=8
STEP=.04


def outline(p,x,y,cells,col,w=3):
    cells=set(map(tuple,cells))
    for i,j in cells:
        a,b=x+i*W,y-j*W
        for dx,dy,line in [(-1,0,(a,b,a,b+W)),(1,0,(a+W,b,a+W,b+W)),
                           (0,-1,(a,b+W,a+W,b+W)),(0,1,(a,b,a+W,b))]:
            if (i+dx,j+dy) not in cells:p.d.line(line,fill=col,width=w)


def arrow(p,xy,z,c):
    x,y,t=z;u,v=xy(x,y)
    p.dot((u,v),9,c,BG,2)
    p.arrow((u+6*cos(t),v-6*sin(t)),(u+40*cos(t),v-40*sin(t)),c,5,16)


def panel(p,windows,j):
    f=windows[j];v=f['v'];x=135+669*j;y=443
    l,r,b,t=f['world_cells'];side=W*(r-l+1)
    require(t-b==r-l and len(f['rows'])==t-b+1 and all(len(line)==r-l+1 for line in f['rows']),'grid crop')
    xb=((l-.5)*STEP,(r+.5)*STEP);yb=((b-.5)*STEP,(t+.5)*STEP)
    xy,box,scale=equal_xy_transform(xb,yb,x,y,side,side)
    path=(f['raw_path'],f['auto_path'],windows[1]['auto_path'])[j]
    shade=f['new_body'] if j<2 else f['old_body']
    tests=[z[:2] for z in path]+[f['pose'][:2],f['target'][:2]]+[
        (a*STEP,h*STEP) for a,h in shade+f['prior_stop_cells']+f['final_stop_cells']]
    test=check_xy_fit(tests,xb,yb,box,xy,19)
    xt=(-.5,0,.5,1,1.5);yt=(-3.5,-3,-2.5,-2,-1.5)
    p.label(x,394,('v22  原站通过','v23  同帧换站通过','v24  上一条路径失效')[j],29,
        (BLUE,TEAL,RED)[j],'Bold')
    p.label(x+side,394,f"+{f['t_s']:.6f} s",24,MUTED,'Medium','rm')
    body=set(map(tuple,shade))
    for row,line in enumerate(f['rows']):
        for col,s in enumerate(line):
            i,jj=col+l,t-row
            left=x+col*W;top=y+row*W
            fill=BODY if (i,jj) in body and s=='1' else PALETTE[int(s)]
            p.d.rectangle((left,top,left+W-1,top+W-1),fill=fill)
    for tick in xt:
        u=xy(tick,0)[0]
        p.d.line((u,y,u,y+side),fill='#A1C4B9',width=1)
        p.label(u,y+side+29,f'{tick:g}'.replace('-','−'),22,MUTED,anchor='mm')
    for tick in yt:
        a=xy(0,tick)[1];p.rule(x,a,x+side,'#A1C4B9',1)
        p.label(x-12,a,f'{tick:g}'.replace('-','−'),22,MUTED,anchor='rm')
    if j<2:
        outline(p,x-l*W,y+t*W,f['prior_stop_cells'],AMBER)
        p.dot(xy(*GOAL[:2]),9,AMBER,BG,2)
    if j>0:outline(p,x-l*W,y+t*W,f['final_stop_cells'],TEAL)
    seq=[xy(*z[:2]) for z in path]
    if j==2:
        for i in range(0,len(seq)-1,4):
            p.d.line(seq[i:i+3],fill='#536074',width=6,joint='curve')
    else:
        p.d.line(seq,fill=BG,width=11,joint='curve')
        p.d.line(seq,fill=(BLUE,TEAL)[j],width=7,joint='curve')
    arrow(p,xy,f['pose'],INK)
    arrow(p,xy,f['target'],TEAL if j else AMBER)
    # Red rings call out the actual cell. Leader labels refer to the full coordinates in the text.
    for ident,(cx,cy),dx,dy in ([(1,(27,-73),-42,41)] if j==1 else
        [(2,(9,-52),-88,-55),(3,(11,-68),90,56)] if j==2 else []):
        require([cx,cy] in f['old_geometry']['missing'] and [cx,cy] not in f['final_stop_cells'],'path-only veto')
        u,a=xy(cx*.04,cy*.04)
        p.d.rectangle((u-4,a-4,u+3,a+3),fill=PALETTE[2])
        p.d.ellipse((u-13,a-13,u+13,a+13),outline=RED,width=4)
        norm=(dx*dx+dy*dy)**.5
        p.d.line((u+13*dx/norm,a+13*dy/norm,u+dx,a+dy),fill=RED,width=3)
        p.dot((u+dx,a+dy),20,RED,BG,2)
        p.label(u+dx,a+dy-1,ident,23,'white','Bold','mm')
    p.d.rectangle(box,outline=FRAME,width=2)
    return dict(v=v,box=box,bounds_m=[xb,yb],check=test)


def window(p,d):
    f=d['window']
    p.label(75,247,'01   同一世界坐标下的三次观测',34,INK,'Bold')
    p.label(2085,247,'水平 x、竖直 y，单位 m   ·   4 cm 世界格   ·   黑箭头为实录车头   ·   时间取扫描头戳相对首帧',24,MUTED,anchor='rm')
    for x,c,txt in ((77,PALETTE[1],'实测支撑'),(312,BODY,'所示路径的扫体'),(704,PALETTE[0],'未知'),
                    (913,PALETTE[2],'当前质量否决'),(1260,AMBER,'原站停车包络'),(1657,TEAL,'替代站停车包络')):
        p.key(x,319,c,txt,25)
    tests=[panel(p,f,j) for j in range(3)]
    for j,lines in enumerate((
        ('原始规划  ·  34 姿态，1.10178 m','原站 (0.96, −2.88) m，停车支撑 513 / 513。','蓝线为存档路径，扫体 1,364 格。'),
        ('离线替代  ·  36 姿态，1.57228 m','新站 (0.96, −1.92) m，停车支撑 513 / 513。','绿线为同帧新路径，扫体 1,583 格。'),
        ('当帧无路径  ·  替代站仍有支撑','灰虚线为 v23 的路径，在 v24 失效。','从当帧实姿搜索耗尽预算，未再换站。'))):
        for n,s in enumerate(lines):
            p.label(423+669*j,1101+n*47,s,26 if not n else 23,
                 (BLUE,TEAL,RED)[j] if not n else INK,'Bold' if not n else 'Regular','mm')
    p.rule(75,1244,2085)
    return tests


def explanation(p,d):
    p.label(75,1298,'02   把停车支撑、旧路径和当帧新搜索分开核对',33,INK,'Bold')
    p.label(2085,1298,'编号为图上红圈，括号内是世界格索引',24,MUTED,anchor='rm')
    p.label(77,1363,'v23   原站少 1 格，触发重新选点',28,AMBER,'Bold')
    p.label(1101,1363,'v24   新站仍有 513 / 513 格，旧路却少 2 格',28,RED,'Bold')
    left=('1 号格 (27, −73) 位于原站包络，旧路的 36 次方向检查全过。',
          '原回放在搜索前报 unsupported_pose，撤销 1 条边，未给路径。',
          '离线策略在同一张图改选新站，35 个动作、85 次方向检查通过。',
          '首个动作是原地左转 0.03364 rad，随后计划前进 9.23 cm。')
    right=('2 号格 (9, −52) 和 3 号格 (11, −68) 都在新站停车包络外。',
           '旧路径的 85 次方向检查全过，路网仍撤销 1 条边。',
           '从 v24 实姿向新站搜索报 hybrid_budget，路径和动作均为空。',
           '同期原回放仍锁定原站，报 unsupported_pose。')
    for x,lines in ((77,left),(1101,right)):
        for i,t in enumerate(lines):p.label(x,1424+i*48,t,24,INK)
    p.label(77,1637,'三处编号格均被当帧质量检查否决，无硬障标记，八方向均缺分。v25、26 两组都在接入时遇到未知格 (3, −91)，离线策略到 v41 才再次给出路径。',24,MUTED)
    p.rule(75,1694,2085)


def timeline(p,d):
    p.label(75,1748,'03   358 帧中，哪些帧给出了路径',33,INK,'Bold')
    p.label(2085,1748,'两轮离线复核逐帧一致  ·  205 帧可接入  ·  比较的是给出路径的帧数，目标会变化',24,MUTED,anchor='rm')
    failed='#D6E0E5';blocked='#778899'
    for x,c,label in ((79,BLUE,'原站通过'),(374,TEAL,'其他站通过'),(739,blocked,'接入被拒'),(1055,failed,'其余无路径'),(1460,AMBER,'触发同帧重选')):
        p.key(x,1814,c,label,24)
    a=294
    for z,(field,label) in enumerate((('recorded','原始回放   3'),('selected','离线重选   120'))):
        y=1879+65*z
        p.label(a-23,y,label,25,INK,'Bold','rm')
        for q in d['frames']:
            x=a+(q['v']-1)*5
            col=BLUE if (field=='recorded' or q['selected_goal']==GOAL) else TEAL
            col=col if q[field]=='verified' else blocked if q[field]=='unsafe_ingress' else failed
            p.d.rectangle((x,y-17,x+4,y+17),fill=col)
            if z and q['trigger']:p.d.rectangle((x,y-30,x+4,y-21),fill=AMBER)
    for tick in (1,50,100,150,200,250,300,358):
        x=a+(tick-1)*5+2
        p.label(x,1994,tick,23,MUTED,anchor='mm')
    p.label(76,1994,'观测帧号',24,MUTED)
    p.label(76,2063,'原站仅 v20–22 通过。离线策略另有 117 帧对其他站给出路径。27 次触发重选，21 次当帧通过，4 次接入被拒，2 次没有通过核验的站。',25,INK,'Medium')
    p.label(76,2118,'将 120 条离线路径逐条放到下一帧复查，69 条失效。其中 20 条仅缺支撑，30 条仅方向分数不足，19 条两者兼有。失效后有 42 帧另获路径。',24,INK)
    p.rule(75,2173,2085)
    p.label(76,2227,'原始回放逐帧同戳签收，无先验。头戳插值位姿，未逐点去畸变。原回放放行至签收中位 537.76 ms，不能据此推算离线策略时延。',24,MUTED)


def draw(d):
    r,s,t,u,v=d['window']
    require([z['v'] for z in d['window']]==list(range(22,27)) and
        len(r['raw_path'])==34 and round(r['stats']['translation_m'],5)==1.10178 and
        s['auto_status']=='verified' and len(s['auto_path'])==36 and len(s['auto_word'])==35 and
        s['trigger'] and s['target']==t['target']==ALT and not t['trigger'] and
        round(s['stats']['translation_m'],5)==1.57228 and s['first_control']['symbol']=='+' and
        round(s['first_control']['dyaw_rad'],5)==.03364 and round(s['first_translation']['ds_m']*100,2)==9.23 and
        s['raw_status']==t['raw_status']=='unsupported_pose' and t['auto_status']=='hybrid_budget' and
        all(z['why'][:2]==['unknown',[3,-91]] and z['raw_status']==z['auto_status']=='unsafe_ingress' for z in (u,v)) and
        d['adjacent']==dict(tested=120,valid=51,invalid=69,invalid_then_verified=42,support=20,gate=30,both=19,invalid_then_empty=27)
        and d['trigger_result']==dict(verified=21,unsafe_ingress=4,no_verified_hub=2),'printed claims')
    for f,loss,count in ((s,[[27,-73]],36),(t,[[9,-52],[11,-68]],85)):
        require(f['old_geometry']['missing']==loss and not f['old_geometry']['failed_gates']
            and f['old_geometry']['readers']==count and f['final_stop']['supported']==513
            and len(f['withdrawn'])==1 and all(z['ob'] and not z['hard_history'] and not z['scored']
                for z in f['focus'] if z['cell'] in loss),'current denial vs scores')
    p=Sheet(2160,2298)
    header(p,'v23 换站后有路，下一帧站点支撑完整，路径却已失效',
        '十月实车记录按原位姿回放。原规划锁定首站，离线策略只在当前站的停车包络失去支撑时重选。两者均未驱动车辆。',
        '十月回放   /   无执行',TEAL)
    tests=window(p,d);explanation(p,d);timeline(p,d)
    p.save(NAME)
    write(OUT/(NAME+'_layout.json'),dict(page=p.im.size,labels=len(p.labels),map_checks=tests,
        text_bounds_and_collisions='pass',sha256={NAME+ext:digest(OUT/(NAME+ext)) for ext in ('.png','.json')}))

if __name__=='__main__':
    if '--recheck' in sys.argv:run()
    draw(json.loads((OUT/(NAME+'.json')).read_bytes()))
