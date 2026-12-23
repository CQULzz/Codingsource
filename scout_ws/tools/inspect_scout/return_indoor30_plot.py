"""Offline rendering of a sealed failed Indoor 30 s return.
The displayed floor is locked at the trigger. All travelled lines are based on
entity receipts. A dashed suffix is an original Path, not an inferred extension.
"""
from pathlib import Path
from math import cos,sin,dist,pi,fsum
import json,gzip,base64,re
from draw import OUT,INK,MUTED,require,font
from indoor391_plot import Sheet
from frontier_plot import equal_xy_transform,check_xy_fit
from return_indoor20 import S,read,save,digest,near
from return20_plot import (txt,heading,boxkey,linekey,AMBER_BG,OLD,ADDED,BLUE,TEAL,
        GREEN,DARK,AMBER,PLUM,VETO,LIGHT,FR,GRAY,BG)
NAME='indoor30_return'
SIZE=(2640,2070);L=68;R=2572
RED='#AA293D';PURPLE='#6941A6';JADE='#005947';RUST='#BB5904';INKBLUE='#25465B'
C={'reverse':'#146153','forward':'#008B74','left':'#3267A0','right':'#8151A6','rejected':'#A23547'}
def load():
    source=OUT/(NAME+'.json');pkg=OUT/(NAME+'_frames.json.gz')
    r=read(source);require(digest(pkg)==r['frame_pack_sha256'],'changed ledger')
    with gzip.open(pkg,'rt') as f:d=json.load(f)
    a=d['frames'];s={k:set(map(tuple,val)) for k,val in d['sets'].items()}
    m=r['metrics'];t=m['trigger'];ch=m['first_different_command'];plans=d['plans']
    require(len(a)==441 and [q['v'] for q in a]==list(range(1,442)) and
            [q['v'] for q in a[300:379] if q['status']=='verified']==m['verified_sources']==list(map(int,plans))
            and len(plans)==10 and all(q['status']=='revalidated' or q['status']=='verified' for q in a[300:379])
            and all(q['status']=='no_candidate' and not q['path_count'] and q['next']==[0.,0.] for q in a[379:440])
            and all(q['pose']==a[379]['pose'] for q in a[379:]) and not a[440]['next'] and not m['returned']
            and len(s['out'])==t['outbound_body'] and len(s['direct']-s['out'])==t['undriven']
            and len(s['return_sweep'])==m['actual_return_sweep'] and s['return_sweep']-s['out']==s['new_body']
            and len(s['new_body'])==m['body_outside']==m['outside_body_direct_both']==367 and s['new_body']<=s['direct']
            and len(s['new_ground'])==m['new_since_trigger']==406 and not s['new_ground']&s['measured']
            and not m['whole_separate_m'] and not m['centre_outside_m'] and not m['return_step_prior']
            and not m['remaining_plan_used_prior'] and m['first_verified_again']==325 and ch['v']==334
            and near(ch['reference'][0],-.04*2**.5) and near(ch['issued'][1],.12) and
            near(ch['issued'][0],0) and near(ch['reference'][1],0),'receipts and map')
    require(all(not f['prior_gates'] and not f['prior_in_plan'] for f in a[300:440])
            and near(fsum(dist(q['pose'][:2],w['pose'][:2]) for q,w in zip(a[300:],a[301:])),m['return_m'])
            and a[379]['incoming']==a[378]['next'] and m['refusal']['changes']=={'rechecked':7,'withdrawn':2}
            and m['refusal']['why'] is None and m['first_outside']==103,'terminal transition')
    for v in [301,379]:
        route=plans[str(v)]['route'];require(dist(route[0][:2],a[v-1]['pose'][:2])<1e-7 and
            dist(route[-1][:2],a[0]['pose'][:2])<1e-7,'actual plan')
    require(dist(plans['379']['route'][1][:2],a[379]['pose'][:2])<1e-7,'last released step')
    return r,m,t,s,a,plans
def dash(p,pts,col,width=5,on=15,off=10):
    """Continuous dash phase across all original 4 cm segments, including turns."""
    phase=0.;period=on+off
    for (x,y),(u,v) in zip(pts,pts[1:]):
        length=dist((x,y),(u,v))
        if length<1e-8:continue
        pos=0.
        while pos<length-1e-8:
            draw=phase<on;end=min(length,pos+(on if draw else period)-phase)
            if draw:p.d.line((x+(u-x)*pos/length,y+(v-y)*pos/length,x+(u-x)*end/length,y+(v-y)*end/length),fill=col,width=width)
            phase+=end-pos;pos=end
            if phase>period-1e-8:phase=0.
            elif abs(phase-on)<1e-8:phase=float(on)
def badge(p,x,y,cap,col,sz=24):
    l,u,r,b=p.d.textbbox((x,y),cap,font=font(sz,'Bold'),anchor='mm')
    p.d.rounded_rectangle((l-9,u-6,r+9,b+7),6,fill='white')
    txt(p,x,y,cap,sz,col,'Bold','mm')
def panel(p,s,a,plans,zoom):
    w,j,n,h,k,x,y=(191,-69,83,73,10,1734,314) if zoom else (-84,-92,370,183,4,126,314)
    xb=((w-.5)*S,(w+n-.5)*S);yb=((j-.5)*S,(j+h-.5)*S)
    xy,box,scale=equal_xy_transform(xb,yb,x,y,n*k,h*k)
    require(near(scale,k/S),'scale');l,u,r,b=box
    p.d.rectangle(box,fill='white');cnt={}
    for name,cells,col in [('direct_untraversed',s['direct']-s['out'],LIGHT),('prior',s['prior'],AMBER_BG),
            ('veto',s['veto'],VETO),('outbound',s['out'],OLD),('return_outside',s['new_body'],ADDED)]:
        cnt[name]=0
        for i,t in cells:
            if w<=i<w+n and j<=t<j+h:
                xx=x+(i-w)*k;yy=y+(j+h-1-t)*k
                p.d.rectangle((xx,yy,xx+k-1,yy+k-1),fill=col);cnt[name]+=1
    require(cnt['return_outside']==len(s['new_body']) and (zoom or cnt['outbound']==len(s['out'])),'display swept cells')
    points=[f['pose'][:2] for f in a[300 if zoom else 0:]]+[(i*S,t*S) for i,t in s['return_sweep']]
    if not zoom:points+=[z[:2] for z in plans['301']['route']]+[(i*S,t*S) for i,t in s['out']]+[(xx,yy) for xx in (-3,3) for yy in (-3,3)]
    fit=check_xy_fit(points,xb,yb,box,xy,15)
    for xx in ([8,8.5,9,9.5,10,10.5] if zoom else range(-3,12)):
        cx=xy(xx,0)[0];p.d.line((cx,b,cx,b+7),fill=FR,width=2);txt(p,cx,b+30,f'{xx:g}',22,MUTED,a='mm')
    for yy in ([-2.5,-2,-1.5,-1,-.5,0] if zoom else range(-3,4)):
        cy=xy(0,yy)[1];p.rule(l-8,cy,l,FR);txt(p,l-15,cy,f'{yy:g}',22,MUTED,a='rm')
    txt(p,l-5,u-26,'Y / m',22,MUTED,'Medium','rm');txt(p,r,u-26,'X / m',22,MUTED,'Medium','rm')
    p.d.rectangle(box,outline=FR,width=2)
    P=lambda v:xy(*a[v-1]['pose'][:2])
    q=[xy(*f['pose'][:2]) for f in a[300:]]
    if not zoom:
        ox,oy=P(1);rad=3*scale
        for angle in range(0,360,5):p.d.arc((ox-rad,oy-rad,ox+rad,oy+rad),angle,angle+2.5,fill='#956928',width=3)
        old=[xy(*f['pose'][:2]) for f in a[:301]]
        p.d.line(old,fill='white',width=10,joint='curve');p.d.line(old,fill=BLUE,width=6,joint='curve')
        for i,z in [(20,34),(66,75),(118,130),(175,182),(202,216),(239,247)]:p.arrow(P(i),P(z),BLUE,6,20)
        badge(p,*xy(4.8,2.65),'去程  11.791 m',BLUE)
        p.d.line((ox,oy-10,ox,oy-92),fill=INK,width=2)
        badge(p,*xy(0,1.18),'初姿与返航目标',DARK)
        badge(p,*xy(4.70,-2.42),'v301 原计划  10.995 m',RUST)
        badge(p,*xy(-.2,-2.36),'3 m 先验圈','#805616',22)
        p.dot(P(1),11,DARK)
    def prefix(path):
        # Stop drawing at the left edge instead of clamping off-map points.
        arr=[]
        for q1,q2 in zip(path,path[1:]):
            if q1[0]<xb[0]:break
            arr.append(xy(*q1[:2]))
            if q2[0]<xb[0]:
                z=(xb[0]-q1[0])/(q2[0]-q1[0]);arr.append(xy(xb[0]+.01,q1[1]+(q2[1]-q1[1])*z));break
        else:arr.append(xy(*path[-1][:2]))
        return arr
    orig=prefix(plans['301']['route']);dash(p,orig,RUST,6,18,11)
    for z in plans['301']['global_path'][1:-1]:
        if z[0]>xb[0]+.08:p.dot(xy(*z[:2]),7,'white',RUST,3)
    if zoom:
        # The first v379 action reaches the final pose. Only the remaining
        # original path is dashed; the shared released step is solid below.
        tail=prefix(plans['379']['route'][1:]);dash(p,tail,PURPLE,5,8,8)
        body=[];cx,cy,ang=a[379]['pose']
        for dx,dy in [(.465,.35),(.465,-.35),(-.465,-.35),(-.465,.35)]:
            body.append(xy(cx+dx*cos(ang)-dy*sin(ang),cy+dx*sin(ang)+dy*cos(ang)))
        p.d.line(body+[body[0]],width=4,fill=DARK,joint='curve')
        h1,h2=body[:2];p.d.line([h1,h2],width=8,fill=RED)
    p.d.line(q,fill='white',width=12,joint='curve');p.d.line(q,fill=JADE,width=7,joint='curve')
    for i,z in ([(303,312),(324,331),(342,348),(374,377)] if zoom else [(302,313),(325,331)]):
        p.arrow(P(i),P(z),JADE,6,18)
    if zoom:
        qx,qy=P(334)
        p.d.line((qx+7,qy-9,qx+106,qy-185,qx+156,qy-185),fill=JADE,width=3)
        badge(p,qx+173,qy-211,'v334 首次改动作',JADE,23);p.dot(P(334),10,JADE)
        xx,yy=P(380);p.d.line((xx-7,yy+9,xx-21,yy+235),fill=RED,width=2)
        badge(p,xx+14,yy+264,'v380 停处',RED,23)
        badge(p,*xy(8.65,-.31),'停姿车头朝西北  153.4°',DARK,22)
        u0,v0=P(301);p.d.line((u0,v0+10,u0,v0+85),fill=AMBER,width=2)
        badge(p,u0,v0+111,'v301 触发',AMBER,22)
    else:
        xx,yy=P(380)
        p.d.line((xx-8,yy-9,xx-85,yy-180),fill=RED,width=2)
        badge(p,xx-106,yy-207,'v380 停止返程',RED)
        xx,yy=P(301);p.d.line((xx,yy+10,xx,yy+74),fill=AMBER,width=2)
        badge(p,xx-26,yy+103,'v301 触发',AMBER,22)
    p.dot(P(301),11,AMBER);p.dot(P(380),12,RED)
    return dict(box_px=box,bounds_m=[xb,yb],fit=fit,displayed_cells=cnt)
def strip(p,a,m):
    heading(p,L,1359,'03','按动作来源帧对齐，下一帧才读到位姿变化')
    txt(p,R,1359,'每拍 0.1 s   ·   获准 79 拍，连续拒绝 61 拍',25,RED,'Bold','rm')
    X=lambda v:84+(v-301)*17.55;Y=1452
    modes={'reverse':'倒行','forward':'前进','right':'右转','left':'左转','rejected':'无候选，保持静止'}
    spans=sorted((i,j,k) for k,q in m['mode_spans'].items() for i,j in q)
    require([k for i,j,k in spans for _ in range(i,j+1)]==[f['mode'] for f in a[300:440]],'motion bar coverage')
    for i,j,k in spans:
        x=X(i);xx=X(j+1);p.d.rectangle((x,Y-30,xx-2,Y+30),fill=C[k])
        label=modes[k]+('  '+str(j+1-i)+' 拍' if j-i>=12 else '')
        txt(p,(x+xx)/2,Y,label,23,'white','Bold','mm')
        p.d.line((x,Y+33,x,Y+42),fill=FR,width=2);txt(p,x,Y+69,'v'+str(i),22,MUTED,'Medium','mm')
    x=X(441);p.d.line((x,Y+33,x,Y+42),fill=FR,width=2);txt(p,x,Y+69,'v441',22,MUTED,'Medium','mm')
    for v in m['verified_sources']:p.dot((X(v+.5),Y-43),6,DARK,'white',1)
    txt(p,X(388),Y-50,'深色圆点为 10 次 verified，其余 69 次获准为原路复核通过',21,MUTED)
    p.rule(L,1572,R)
    for x,tag,line1,line2,line3,col in [
        (L,'v334  首次偏离初始动作','前 33 拍与固定 v301 计划一致。','按初始计划将继续倒行 5.66 cm，','实际左转 0.12 rad，v335 读回。',JADE),
        (923,'v379 → v380  末次平移','v379 仍有 9.381 m 计划，只发出第一拍。','v380 回读前进 2.94 cm，随即无候选。','9 条边中 7 条复验通过，2 条撤销。',RED),
        (1803,'v380 → v441  返航未完成','v380–440 全局和局部路径都为空。','到 v440 已静止 6.0 s，v441 只回读。','静止共 6.1 s，未再沿旧路径移动。',RED)]:
        txt(p,x,1628,tag,29,col,'Bold')
        for i,z in enumerate((line1,line2,line3)):txt(p,x,1690+49*i,z,25,INK)
def build():
    r,m,t,s,a,plans=load();p=Sheet(*SIZE)
    why=read(OUT/'indoor30_reason.json')
    require(digest(OUT/'indoor30_reason.json')=='a66fa5e33d21574b9696b1d8f050f6a4d0e7340246e1d25437c1299bf5e67a9a' and why['ht_through']==380 and not why['old_prefix']['issued'] and round(why['old_prefix']['length_m'],3)==4.342 and len(why['failure']['missing_xy'])==len(why['edges'])==2,'sealed retrospective')
    txt(p,L,64,'探索 30 秒后，车在返航转角停下，距初姿仍有 8.67 m',47,DARK,'Bold')
    txt(p,R,63,'Indoor   /   闭环仿真   /   未到达',27,RED,'Bold','rm')
    txt(p,L,134,'v301 开始返航，原路线通向初姿。实际只走了 1.851 m，其中倒行 1.582 m、前进 0.268 m。停在 (8.56, −1.36) m，此后没有再移动。',27,MUTED)
    p.rule(L,182,R);heading(p,L,235,'01','全程与 v301 首次返航计划')
    txt(p,1605,235,'世界坐标  ·  右东上北  ·  底图冻结于 v301',23,MUTED,'Medium','rm')
    heading(p,1685,235,'02','转角放大  2.5 倍')
    txt(p,2564,235,'红边为停姿车头',23,RED,'Medium','rm')
    maps=[panel(p,s,a,plans,q) for q in (False,True)]
    y=1132
    for x,col,t1 in [(L,LIGHT,'直测未驶'),(270,OLD,'去程整车扫体'),(528,ADDED,'返航新驶过'),(765,AMBER_BG,'仅靠先验'),(965,VETO,'否决'),(1110,'white','无当前支撑')]:boxkey(p,x,y,col,t1)
    linekey(p,1342,y,BLUE,'去程');linekey(p,1509,y,JADE,'实际返航')
    for x,c,title,j in [(1755,RUST,'v301 计划与全局点',0),(2170,PURPLE,'v379 未执行余路',1)]:
        dash(p,[(x,y),(x+79,y)],c,5,8 if j else 16,8)
        if not j:p.dot((x+39,y),7,'white',c,3)
        txt(p,x+93,y,title,22,INK)
    txt(p,L,1202,'v301 有 52,125 格直测未驶。返程扫体共 1,764 格，其中 367 格在去程扫体外，触发及签发时均有直测支撑。',25,INK,'Medium')
    txt(p,L,1258,'车心始终在去程扫体内，整车与去程完全分离的行程为 0 m。重合处优先画实际返航。',24,MUTED)
    txt(p,R,1202,'原计划 264 姿态  /  12 个全局点',24,AMBER,'Bold','rm')
    txt(p,R,1258,'余路与实发均未使用先验',24,JADE,'Bold','rm')
    p.rule(L,1307,R);strip(p,a,m);p.rule(L,1844,R)
    txt(p,L,1896,'原档  ·  Indoor 30_01 的 HT、里程、动作、Path 与实体回执。v1 消息戳 0.1 s，v301 任务经过 30.0 s、观测戳 30.1 s、RViz 底栏 30.20 s。',24,MUTED)
    txt(p,L,1952,'去程与返程按逐拍闭格扫体统计，每格 4 cm。停姿外框按 0.93 × 0.70 m 绘制。触发后新增实测 406 格，其中首次拒绝后新增 2 格，未回填底图。',24,MUTED)
    txt(p,L,2008,'按 v380 地图离线复核，旧余路可过 4.342 m，下一步车身扫体缺 2 格支撑。该段未下发，未发生相应实走。',24,DARK,'Medium')
    txt(p,R,2008,'441 帧观测   /   440 个动作间隔',23,TEAL,'Bold','rm')
    p.save(NAME);embeds=gallery(r,a)
    save(OUT/(NAME+'_layout.json'),dict(dimensions=SIZE,labels_checked=len(p.labels),maps=maps,figure=digest(OUT/(NAME+'.png')),
        proof=digest(OUT/(NAME+'.json')),embedded_png_sha256=embeds))
def gallery(r,a):
    def raw(file):return 'data:image/png;base64,'+base64.b64encode(file.read_bytes()).decode('ascii')
    doc=['''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Indoor 30 秒返航 · 转角停车</title><style>body{font:17px/1.65 system-ui,sans-serif;background:#eef4f6;color:#193648;margin:0}
main{max-width:1450px;margin:auto;padding:1.2rem}h1{font-size:1.7em}summary{cursor:pointer;font-weight:700;color:#006957}img{display:block;max-width:100%;margin:auto}section,details{padding:1em;background:white;margin:1rem 0;border-radius:10px}small{overflow-wrap:anywhere;color:#526e7b}</style>
<main><h1>Indoor 在探索 30 秒后返航，转角处未能继续</h1><p>下方保留五张原始 RViz 截图。面板显示任务经过时间，面积轴末值对应观测戳，底栏为截图时的 ROS 时钟。显示异步更新，不能据截图推断全部图层同时冻结。原图未打开 Scanned, undriven，数据图的未驶格来自原始栅格与逐帧复核。</p>
<p>v1 的消息戳为 0.1 s。第一张留图为 v2。v379 签发最后一拍前进，v380 才读到这 2.94 cm。v380 当拍已没有候选，之后 61 个间隔静止。v441 无新导航。</p>''']
    files=[OUT/(NAME+'.png')];doc.append('<section><img alt="完整轨迹与转角放大数据图" src="'+raw(files[0])+'"></section>')
    for key,f in sorted(r['photos'].items(),key=lambda e:int(e[0])):
        v=int(key);src=Path(f['file']);files.append(src);fr=a[v-1]
        require(digest(src)==f['sha256'] and v==f['trigger']==f['panel_version'],'photo original')
        label={2:'首张留图',103:'整车首次离开先验圈',301:'返航触发',380:'收到末次平移，当拍无候选',440:'相同停姿，仍未到达'}[v]
        def movement(ds,da):
            if ds:return ('前进' if ds>0 else '倒行')+f' {abs(ds)*100:.2f} cm'
            return f'转动 {da:+.3f} rad' if da else '静止'
        outgoing=movement(*fr['next']) if fr['path_count'] else '无候选，局部和全局路径均为空，保持静止'
        doc.append(f'<details{" open" if v in (301,380) else ""}><summary>v{v}　{label}　·　经过 {f["elapsed_s"]:.1f} s　·　观测戳 {f["observation_ns"]/1e9:.1f} s　·　底栏 {f["visible_ros_clock_s"]:.2f} s</summary>')
        doc.append(f'<p>触发与面板均为 v{v}，右下横轴末值 {f["area_axis_last_s"]:.1f} s。实测 {fr["measured"]/625:.4f} m²，直测未驶 {fr["untraversed"]/625:.4f} m²。上一步回读{movement(*fr["incoming"])}。本步为{outgoing}。</p>')
        doc.append(f'<img alt="{label}原图" loading="lazy" src="{raw(src)}"><small>{src.name} · SHA-256 {digest(src)}</small></details>')
    doc.append('</main></html>');dest=OUT/(NAME+'_rviz.html');dest.write_text(''.join(doc))
    import hashlib
    ids=[hashlib.sha256(base64.b64decode(z,validate=True)).hexdigest() for z in re.findall(r'src="data:image/png;base64,([^"]+)"',dest.read_text())]
    require(ids==list(map(digest,files)) and len(ids)==6,'original unmodified gallery bytes')
    return ids
if __name__=='__main__':build()
