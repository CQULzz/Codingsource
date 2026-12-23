"""Two sealed, single-scenario 30 s returns. Same scale, different policies.
Independent time-aligned entity/Path evidence above. The lower-left diagram is
a nonexecuted v380 reread of Indoor. No closed-loop extension is synthesized.
"""
from pathlib import Path
from math import dist,fsum,pi
import json,gzip,base64,hashlib,re
from draw import OUT,WS,INK,MUTED,require
from indoor391_plot import Sheet
from frontier_plot import equal_xy_transform,check_xy_fit
from return_indoor20 import S,read,save,digest,near,aligned
from return20_plot import (txt,heading,boxkey,linekey,AMBER_BG,OLD,ADDED,BLUE,TEAL,
        GREEN,DARK,AMBER,PLUM,VETO,LIGHT,FR,GRAY,BG)
from return_indoor30_plot import RED,PURPLE,JADE,RUST,badge,dash
NAME='return30_pair';SIZE=(2640,2445);L=68;R=2572;RIGHT=1360;BAND='#1B8D76'
PEER={'indoor':'3451e089f675e661e80808d6a2a3800db75b5d04f7f250e97a0f8b8b4cd0ae0d',
      'tunnel':'678ca77ba1cb41996025f5ada8c68b62da98a8088c8ddcff6dfbe6a0b8f00c84'}
def get(scene):
    ind=scene=='indoor';stem=scene+'30_return';j=OUT/(stem+'.json');pkg=OUT/(stem+'_frames.json.gz')
    r=read(j);require(digest(pkg)==r['frame_pack_sha256'],'frame pack change')
    with gzip.open(pkg,'rt') as f:d=json.load(f)
    m=r['metrics'];t=m['trigger'];a=d['frames'];s={k:set(map(tuple,u)) for k,u in d['sets'].items()}
    p=d['plans']['301'];root=WS/'evidence/navigation'/('return_'+scene+'30_01')
    require(digest(root/'final01.sha256')==PEER[scene],'signed summaries')
    for line in (root/'final01.sha256').read_text().splitlines():
        sha,key=line.split('  ');require(sha==digest(root/key),'independent evidence '+key)
    ref=read(root/'receipt01.json');geo=read(root/'checked01.json');check=read(root/'follow01.json')
    require(r['name']==ref['archive']==geo['archive']==check['archive'] and
        check['receipt']==geo['source']==digest(root/'receipt01.json') and a[300]['raw']['path']==[check['trigger_cdr']] and
        ref['switch']==t['v']==301 and ref['zero_ns']==a[0]['ns']==100000000 and
        all(q['ns']==q['v']*100000000 and near(q['t_s'],(q['v']-1)/10) for q in a)
        and len(a)==ref['versions']==m['final_observation'] and m['returned']==ref['returned_and_still']==(not ind)
        and m['stop']==ref['stop'] and all(aligned(f['pose'],g['pose']) for f,g in zip(a[-3:],a[-4:-1]))
        and all(dist(f['next'],g['incoming'])<1e-7 for f,g in zip(a[:-1],a[1:]))
        and a[-1]['next'] is None and not m['return_step_prior'] and len(p['route'])==check['route_points']==t['local_poses']
        and check['first_different_command']==ref['first_actual_command_change_from_trigger_plan']==(334 if ind else None)
        and check['all_original_points_match']==(not ind) and geo['new_cells']==len(s['new_body'])==m['outside_body_direct_both']
        and geo['old_cells']==len(s['out'])==t['outbound_body'] and near(geo['strict_m'],m['centre_outside_m'])
        and near(fsum(it['distance_m'] for it in geo['full_sweep_ranges']),m['whole_separate_m'])
        and geo['new_centre']==m['centre_outside_cells'] and t['undriven']==len(s['direct']-s['out']) and
        s['new_body']==s['return_sweep']-s['out'] and s['new_body']<=s['direct'] and len(s['prior'])==t['prior_only']
        and near(m['return_m'],fsum(abs(f['next'][0]) for f in a[300:-1])) and
        near(t['length_m'],fsum(dist(x[:2],y[:2]) for x,y in zip(p['route'],p['route'][1:]))),'actual geometry cross-check')
    if ind:
        require(all(q['status']=='no_candidate' and q['path_count']==0 and not any(q['next']) for q in a[379:440]) and
            not any(q['prior_in_plan'] or q['prior_gates'] for q in a[300:440]) and check['first_different_pose']==335 and
            near(m['terminal_distance_m'],8.667364074503851) and m['approved_intervals']==79 and m['refused_intervals']==61,
            'no stale controls')
    else:
        require(len(m['route_poses_read_back_v'])==193 and all(aligned(a[v-1]['pose'],q) for v,q in zip(m['route_poses_read_back_v'],p['route'],strict=True))
            and m['events']['stationary_receipts']==ref['stationary_receipts']==[514,515,516]
            and check['all_motion_poses_match'] and ref['arrived_issue']==513 and m['events']['confirmed']==515
            and near(a[505]['pose'][2],-pi/4) and near(dist(a[505]['pose'][:2],[0,0]),0.)
            and all(not any(f['incoming']) for f in a[513:]) and
            s['whole_segment']<=s['new_body'] and not s['whole_segment']&s['out'] and
            [q['v'] for q in a[300:-1] if q['return_step']['whole_separate']]==list(range(415,486)) and
            near(m['whole_separate_m'],fsum(abs(q['next'][0]) for q in a[414:485])) and
            all(not q['return_step']['step_prior'] and not q['return_step']['step_prior_gates'] for q in a[300:-1]),
            'plan, arrival and whole chassis')
    return dict(scene=scene,ind=ind,r=r,m=m,t=t,a=a,s=s,plan=p,proof=dict(source=digest(j),pack=digest(pkg),nav=PEER[scene]))
def axes(p,xy,box,xs,ys,axis_label=True):
    l,u,r,b=box;p.d.rectangle(box,outline=FR,width=2)
    for xx in xs:
        x=xy(xx,0)[0];p.d.line((x,b,x,b+6),fill=FR,width=2);txt(p,x,b+27,f'{xx:g}',21,MUTED,a='mm')
    for yy in ys:
        y=xy(0,yy)[1];p.rule(l-6,y,l,FR,2);txt(p,l-14,y,f'{yy:g}',21,MUTED,a='rm')
    if axis_label:
        txt(p,l,u-20,'Y / m',21,MUTED,'Medium','rm');txt(p,r,u-20,'X / m',21,MUTED,'Medium','rm')
def grid(p,x,y,w,h,i0,j0,k,layers):
    xb=((i0-.5)*S,(i0+w-.5)*S);yb=((j0-.5)*S,(j0+h-.5)*S)
    xy,box,scale=equal_xy_transform(xb,yb,x,y,w*k,h*k)
    require(near(scale,k/S),'square cells');counts={};p.d.rectangle(box,fill='white')
    for name,items,col in layers:
        count=0
        for i,j in items:
            if i0<=i<i0+w and j0<=j<j0+h:
                u=x+(i-i0)*k;v=y+(j0+h-1-j)*k
                p.d.rectangle((u,v,u+k-1,v+k-1),fill=col);count+=1
        counts[name]=count
    return xy,box,dict(bounds_m=[xb,yb],box_px=box,displayed_cells=counts,scale=scale)
def sensor_map(p,z,x):
    m=z['m'];a=z['a'];t=z['t'];s=z['s'];ind=z['ind'];r=z['plan']
    heading(p,x,234,'01' if ind else '02','Indoor  ·  转角停车' if ind else 'Tunnel  ·  回到初姿')
    txt(p,x+1184,234,('v103 整车离圈' if ind else 'v198 整车离圈'),23,MUTED,'Medium','rm')
    west=-87 if ind else -265
    layers=[('undriven',s['direct']-s['out'],LIGHT),('prior',s['prior'],AMBER_BG),('veto',s['veto'],VETO),
            ('out',s['out'],OLD),('new_body',s['new_body'],ADDED)]
    if not ind:layers.append(('whole_segment',s['whole_segment'],BAND))
    xy,b,f=grid(p,x+55,305,379,199,west,-99,3,layers)
    axes(p,xy,b,range(-3,12) if ind else range(-10,5),range(-3,4))
    pts=[q['pose'][:2] for q in a]+[q[:2] for q in r['route']]+[(i*S,j*S) for i,j in s['out']|s['return_sweep']]
    pts.extend((i,j) for i in [-3,3] for j in [-3,3])
    f['fit']=check_xy_fit(pts,*f['bounds_m'],b,xy,15)
    require(f['displayed_cells']['out']==len(s['out']) and f['displayed_cells']['new_body']==len(s['new_body']),'map extent')
    P=lambda i:xy(*a[i-1]['pose'][:2])
    ox,oy=P(1);radius=3*f['scale']
    for deg in range(0,360,6):p.d.arc((ox-radius,oy-radius,ox+radius,oy+radius),deg,deg+3,fill='#996E28',width=3)
    out=[xy(*q['pose'][:2]) for q in a[:301]];back=[xy(*q['pose'][:2]) for q in a[300:]]
    p.d.line(out,fill='white',width=10,joint='curve');p.d.line(out,fill=BLUE,width=6,joint='curve')
    for i,j in ([(14,31),(61,75),(110,133),(175,186),(204,219),(236,249)] if ind else
                [(3,17),(37,44),(68,79),(114,133),(166,180),(207,230),(267,282)]):
        p.arrow(P(i),P(j),BLUE,6,17)
    if ind:
        dash(p,[xy(*q[:2]) for q in r['route']],RUST,5,14,9)
        for q in r['global_path'][1:-1]:p.dot(xy(*q[:2]),6,'white',RUST,2)
    p.d.line(back,fill='white',width=11,joint='curve');p.d.line(back,fill=JADE,width=6,joint='curve')
    for i,j in ([(302,314),(325,331)] if ind else [(302,314),(326,341),(355,375),(408,431),(442,468),(486,501)]):
        p.arrow(P(i),P(j),JADE,6,17)
    p.dot(P(301),10,AMBER);p.dot(P(1),10,DARK)
    if ind:
        xx,yy=P(380);p.dot((xx,yy),11,RED)
        p.d.line((xx+13,yy+1,xx+140,yy+1,xx+140,yy-78),fill=RED,width=2)
        badge(p,xx+103,yy-107,'v380 停处',RED,22)
        p.d.line((ox,oy-14,ox,oy-68),fill=DARK,width=2);badge(p,ox,oy-94,'初姿与目标',DARK,22)
        badge(p,*xy(4.25,-2.62),'原计划 10.995 m',RUST,22)
        xx,yy=P(301);p.d.line((xx,yy+10,xx,yy+58),fill=AMBER,width=2);badge(p,xx-25,yy+84,'v301',AMBER,21)
    else:
        for v in (415,486):p.dot(P(v),7,'white',JADE,3)
        xx,yy=P(301);p.d.line((xx-13,yy,xx-52,yy),fill=AMBER,width=2);badge(p,xx-97,yy,'v301',AMBER,21)
        p.d.line((ox+13,oy-4,ox+75,oy-38),fill=DARK,width=2);badge(p,ox+118,oy-62,'初姿与终姿',DARK,22)
        xx,yy=xy(-2.4,.96);p.d.line((xx,yy-39,xx,yy-108),fill=JADE,width=2)
        badge(p,xx,yy-135,'整车分离 2.626 m',JADE,22)
        badge(p,*xy(-6.80,-1.81),'实走与原计划重合',JADE,22)
    return f
def card(p,z,x):
    m=z['m'];t=z['t'];ind=z['ind'];c=RED if ind else JADE
    txt(p,x,1039,f"去程  {m['outbound_m']:.3f} m",27,BLUE,'Bold')
    txt(p,x+377,1039,f"返航实走  {m['return_m']:.3f} m",27,c,'Bold')
    txt(p,x+1188,1039,'距初姿 8.667 m' if ind else '终姿偏差 < 0.001 m',25,c,'Bold','rm')
    p.rule(x,1078,x+1188)
    rows=[f"v301 直测未驶 {t['undriven']:,} 格，仅靠先验 {t['prior_only']:,} 格。返程新驶过 {m['body_outside']:,} 格。",
          '车心始终在去程扫体内，整车分离 0 m。' if ind else '车心在去程扫体外行驶 5.280 m，其中整车分离 2.626 m。',
          'v334 首次改动作。倒行 1.582 m，前进 0.268 m。' if ind else '原计划 193 个姿态均依序读回，184 拍前进，28 拍转动，无倒行。',
          'v379 发出最后一拍前进。v380 回读 2.94 cm，当拍无候选。' if ind else 'v506 回到原点时朝向仍为 −45°，v513 恢复初始朝向 0°。',
          'v380–440 全部空路，v441 末读。静止 6.1 s，未到达。' if ind else 'v514、515 连续两拍确认静止，v516 追加回读仍静止。']
    for i,val in enumerate(rows):txt(p,x,1122+50*i,val,24,c if i==4 else INK,'Bold' if i==4 else 'Regular')
def reason(p):
    j=OUT/'indoor30_reason.json';require(digest(j)=='a66fa5e33d21574b9696b1d8f050f6a4d0e7340246e1d25437c1299bf5e67a9a','reason ledger')
    d=read(j);pre=d['old_prefix'];alt=d['alternative'];bad=d['failure'];loc=d['local_v380']
    require(not pre['issued'] and not alt['issued'] and not bad['issued'] and d['actual']['next_control']==[0.,0.] and
        all(aligned(q,u) for q,u in zip(pre['points'][:15],alt['points'],strict=True)) and
        pre['atoms']==100 and pre['ticks']==141 and alt['ticks']==30 and bad['tick']==142 and
        all(q['last_in_window']['v']==253 and q['last_in_window']['flags']['fresh'] and q['previous']['direct'] and
            not q['current']['direct'] and not q['current']['veto'] and q['current']['cumulative_measured'] for q in d['cells'])
        and set(map(tuple,bad['missing_xy']))<=set(map(tuple,loc['historical_only'])) and
        len(bad['directional_gates'])==4 and bad['margin']>0 and d['topology']['gap_m']>d['topology']['limit_m'],
        'old suffix vs offline prefix')
    heading(p,L,1435,'03','Indoor v380   ·   旧余路离线复核')
    txt(p,L+1186,1435,'虚线均未执行',23,RED,'Bold','rm')
    layers=[('direct',loc['direct'],'#ECEFF4'),('veto',loc['veto'],VETO),('history',loc['historical_only'],'white'),
            ('sweep',bad['first_tick_sweep'],'#BFBCD7'),('missing',bad['missing_xy'],RED)]
    xy,b,f=grid(p,L+65,1505,159,53,77,-47,7,layers)
    axes(p,xy,b,range(4,10),[-1.5,-1,-.5,0])
    pt=lambda q:xy(*q[:2]);arr=[pt(z) for z in pre['points']]
    f['fit']=check_xy_fit([q[:2] for q in pre['points']]+[(i*S,j*S) for i,j in bad['first_tick_sweep']],*f['bounds_m'],b,xy,8)
    dash(p,arr[14:],PURPLE,6,16,9);dash(p,arr[:15],RUST,7,11,8)
    p.dot(arr[0],10,RED);p.dot(arr[14],9,'white',RUST,3);p.dot(arr[-1],8,'white',PURPLE,3)
    cx,cy=arr[0];p.d.line((cx,cy+11,cx,cy+45),fill=RED,width=2);badge(p,cx,cy+69,'实际停处',RED,21)
    xx,yy=arr[14];p.d.line((xx,yy-9,xx,yy-79),fill=RUST,width=2)
    badge(p,xx+53,yy-103,'备选 0.974 m',RUST,22)
    xx,yy=xy(5.95,-.96);badge(p,xx,yy+66,'含备选，共可过 4.342 m',PURPLE,22)
    xx,yy=xy(3.76,-.74);p.d.rectangle((xx-6,yy-10,xx+6,yy+10),outline=RED,width=2)
    p.d.line((xx,yy+12,xx,yy+109),fill=RED,width=2);badge(p,xx+23,yy+135,'缺 2 格',RED,22)
    badge(p,*xy(4.74,-.14),'下一拍拟扫范围',PURPLE,21)
    f['source']=digest(j);return f
def prior(p,z):
    heading(p,RIGHT,1435,'04','Tunnel   ·   余路使用先验，实际每拍都有实测')
    a=z['a'];x=lambda v:RIGHT+92+5.02*(v-301);data={}
    for i,(key,tag,colour,v0,v1,peak) in enumerate([('prior_gates','余路方向检查',PURPLE,314,401,33),
            ('prior_in_plan','余路车身支撑',RUST,335,383,18)]):
        y=1631+i*164
        vals=[it[key] for it in a[300:-1]]
        require([301+k for k,val in enumerate(vals) if val]==list(range(v0,v1+1)) and max(vals)==peak,'prior timeline')
        data[key]=vals
        txt(p,RIGHT,y-108,tag,25,colour,'Bold')
        txt(p,RIGHT+1174,y-108,f'v{v0}–{v1}   ·   {v1-v0+1} 帧，峰值 {peak}'+(' 项' if i==0 else ' 格'),23,colour,'Medium','rm')
        p.d.rectangle((x(301),y-71,x(516),y),fill=BG)
        for j,val in enumerate(vals):
            if val:p.d.rectangle((x(j+301),y-val*71/peak,x(j+302)-.7,y),fill=colour)
        p.rule(x(301),y,x(516),FR,2);txt(p,x(301)-13,y,'0',20,MUTED,a='rm');txt(p,x(301)-13,y-71,str(peak),20,MUTED,a='rm')
        dash(p,[(x(380),y-77),(x(380),y)],DARK,2,4,3)
    for v in [301,335,360,380,401,430,465,490,515]:
        cx=x(v);p.d.line((cx,1797,cx,1804),fill=FR,width=2);txt(p,cx,1830,'v'+str(v),20,MUTED,'Medium','mm')
    r=a[379];u=r['return_step'];require(r['prior_gates']==30 and r['prior_in_plan']==3 and
        near(r['next'][0],.04) and u['step_body']==494 and len(u['step_gate_details'])==2,'example')
    txt(p,RIGHT,1894,'以 v380 为例，余路有 30 项方向检查、3 格车身支撑依赖先验。',24,INK)
    return data
def html(zs):
    files=[];proof=[]
    def blob(path):
        files.append(path)
        return 'data:image/png;base64,'+base64.b64encode(path.read_bytes()).decode('ascii')
    html=['''<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>探索 30 秒后的两次返航 · 轨迹与 RViz 原件</title><style>
body{font:17px/1.65 system-ui,sans-serif;color:#18364a;background:#edf3f5;margin:0}main{margin:auto;padding:1.2rem;max-width:1480px}
section,details{margin:1rem 0;background:white;border-radius:8px;padding:1.1rem}summary,a{color:#006952;font-weight:650;cursor:pointer}
img{width:100%;height:auto;display:block;margin:auto}small{color:#536977;overflow-wrap:anywhere}nav a{margin-right:1.2rem}
h1{font-size:1.75rem}h2{font-size:1.35rem}p{margin:.65em 0}.zoom{display:block;cursor:zoom-in}input{position:absolute;left:-9999px}
input:checked+img{width:auto;max-width:none}input:checked+img:hover{cursor:zoom-out}.pan{overflow:auto}
</style><main><h1>探索 30 秒后，Indoor 停在转角，Tunnel 回到初姿</h1>
<nav><a href="#pair">同尺度对照</a><a href="#detail">室内转角放大</a><a href="#indoor">Indoor 原图</a><a href="#tunnel">Tunnel 原图</a></nav>
<p>点击数据图可按原分辨率显示，横向滚动查看局部。下方可展开十张原始 RViz 截图。原图未开启 Scanned, undriven，HT 只显示 s0。数据图以已发布栅格和原始 HT 重绘，实际路线逐拍核对实体回执。</p>
<p>首个同步消息的观测戳是 0.1 s，以此计任务经过时间。截图时底栏 ROS 时钟独立推进，面积曲线右端是观测戳，左上面板是任务秒数。显示异步，不能推断各图层同时冻结。两场各运行一次，场景和选点策略都不同。</p>''']
    for name,title,tag in [(NAME,'Indoor 与 Tunnel 实际返航对照','pair'),('indoor30_return','Indoor 转角与逐拍动作','detail')]:
        html.append(f'<section id="{tag}"><h2>{title}</h2><div class="pan"><label class="zoom"><input type="checkbox" aria-label="原尺寸查看{title}"><img alt="{title}" src="{blob(OUT/(name+".png"))}"></label></div></section>')
    for z in zs:
        r=z['r'];a=z['a'];ind=z['ind'];k=z['scene']
        html.append(f'<section id="{k}"><h2>{k.title()}  ·  {r["name"]}</h2>')
        html.append('<p>'+('v380 面板为上一拍前进 2.94 cm。v380 当拍无候选。余路可过长度与备选取自事后固定图复核，原场次没有下发。' if ind else
            'v301 面板为上一步倒行 4 cm。该拍已签发向东前进 4 cm。v506 位置回到原点，v513 才恢复朝向，v515 确认停稳。')+'</p>')
        for key,q in sorted(r['photos'].items(),key=lambda it:int(it[0])):
            v=int(key);fr=a[v-1];f=Path(q['file']);require(q['trigger']==q['panel_version']==v and digest(f)==q['sha256']
                and q['observation_ns']==fr['ns'] and near(fr['t_s'],q['elapsed_s']),'original capture link')
            label={2:'首张留图',103:'整车离开先验圈',198:'整车离开先验圈',301:'返航触发',380:'首次拒绝',440:'停滞终点',471:'接近初姿',515:'到位确认'}[v]
            def motion(ds,da):
                if abs(ds)>1e-9:return ('前进' if ds>0 else '倒行')+f' {abs(ds)*100:.2f} cm'
                return f'转动 {da:+.4f} rad' if abs(da)>1e-9 else '静止'
            s=motion(*fr['next']) if fr['path_count'] else '无候选，空路，保持静止'
            html.append(f'<details{" open" if v in (301,380,515) else ""}><summary>v{v}　{label}　·　经过 {fr["t_s"]:.1f} s　·　观测戳 {fr["ns"]/1e9:.1f} s　·　底栏 {q["visible_ros_clock_s"]:.2f} s</summary>')
            html.append(f'<p>面板与截图触发均为 v{v}。上一步回读{motion(*fr["incoming"])}。本拍为{s}。实测 {fr["measured"]/625:.4f} m²，直测未驶 {fr["untraversed"]/625:.4f} m²。</p>')
            html.append(f'<img alt="{k} v{v} 原图" loading="lazy" src="{blob(f)}"><small>{f.name} · SHA-256 {q["sha256"]}</small></details>')
        html.append(f'<p>最后一份观测为 v{len(a)}，只有 HT、里程和执行反馈，没有新规划或截图。</p></section>')
    html.append('</main></html>');dst=OUT/(NAME+'_rviz.html');dst.write_text(''.join(html))
    proof=[hashlib.sha256(base64.b64decode(v,validate=True)).hexdigest() for v in re.findall(r'src="data:image/png;base64,([^"]+)"',dst.read_text())]
    require(proof==list(map(digest,files)) and len(proof)==12 and 'http' not in dst.read_text(),'embedded proof')
    return proof
def build():
    zs=[get('indoor'),get('tunnel')];p=Sheet(*SIZE)
    txt(p,L,63,'同样探索 30 秒，室内在转角停下，隧道回到初姿',46,DARK,'Bold')
    txt(p,R,64,'闭环仿真  /  每场各一轮',27,TEAL,'Bold','rm')
    txt(p,L,130,'两图同尺度。底图冻结在返航触发帧 v301，箭头沿车心实移方向。去程与返程重合处优先画返程，隧道原计划与实走重合，只画一条线。',26,MUTED)
    p.rule(L,178,R)
    maps=[sensor_map(p,z,x) for z,x in zip(zs,[L,RIGHT])]
    y=977
    for x,c,t in [(L,LIGHT,'直测未驶'),(268,OLD,'去程整车扫体'),(510,ADDED,'返航新驶过'),(740,BAND,'整车分离段'),(971,AMBER_BG,'仅靠先验'),(1152,VETO,'否决'),(1291,'white','无当前支撑')]:
        boxkey(p,x,y,c,t)
    linekey(p,1510,y,BLUE,'去程');linekey(p,1668,y,JADE,'实走返航')
    dash(p,[(1895,y),(1965,y)],RUST,5);txt(p,1977,y,'室内初始计划',22,INK)
    dash(p,[(2219,y),(2287,y)],'#996E28',3,9,8);txt(p,2300,y,'3 m 先验边界',22,INK)
    for x,z in zip([L,RIGHT],zs):card(p,z,x)
    p.rule(L,1372,R)
    inset=reason(p);prior_data=prior(p,zs[1])
    lines=[('图窗西缘两格重入时失去支撑，红格在淡紫色拟扫体内。浅灰为直测。','当拍只前进 4 cm，494 格车身扫体和 2 项方向检查均有实测。'),
        ('旧余路前 141 拍仍可过。第 142 拍拟倒行 6 cm，4 项方向检查均通过。','v415–485 整车离开去程扫体，先向东，再原地转 45°，最后向东南。'),
        ('9 条路网边中 2 条撤销。橙段是同图备选，与旧余路前 30 拍重合。','全部 215 个实发间隔均未用先验。室内的余路和实发也均未用先验。'),
        ('仿真中保持静止。虚线只说明当帧可通过的近段，无法据此判断能否返抵。','隧道与室内各新增实测 158 和 406 格，均未回填到触发图。')]
    for n,(left,right) in enumerate(lines):
        y=1960+n*48
        txt(p,L,y,left,23,INK if n!=3 else RED,'Medium' if n==3 else 'Regular')
        txt(p,RIGHT,y,right,23,INK if n!=2 else JADE,'Medium' if n==2 else 'Regular')
    p.rule(L,2151,R)
    txt(p,L,2204,'返航新驶过指超出去程整车并集的车身格，均在触发和签发时有直测支撑。整车分离按每拍闭格完全不相交计算，长度为车心行程，两种口径不相加。',23,INK)
    txt(p,L,2259,'每格 4 cm。v1 观测戳 0.1 s。两场 v301 任务经过 30.0 s，观测戳 30.1 s，RViz 底栏 30.20 s。原始画面与按帧数据图在离线页分列。',23,MUTED)
    txt(p,L,2314,'Indoor 用 pair_path_ticks，Tunnel 用 rate_path_ticks。场景与去程选点策略均有差异，无法据这两次返航判断策略优劣。',23,MUTED)
    txt(p,L,2369,'取自两场 30_01 的原始 HT、里程、全局与局部路径、执行反馈及实体位姿。左下仅用室内 v380 及此前地图，未运行替代动作。',23,MUTED)
    txt(p,R,2369,'CPU 离线复核',22,TEAL,'Medium','rm')
    p.save(NAME)
    save(OUT/(NAME+'_layout.json'),dict(dimensions=SIZE,figure=digest(OUT/(NAME+'.png')),labels_checked=len(p.labels),
        inputs=[z['proof'] for z in zs],maps=maps,local_380=inset,prior_by_version_from_301=prior_data,embedded_png_sha256=html(zs)))
if __name__=='__main__':build()
