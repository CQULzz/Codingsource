"""Two sealed, distinct 20 s simulations. Plot geometry from the CDR/receipt ledgers.
The optional companion HTML contains only the original unmodified screenshot bytes
and the rendered data figure, with explicitly separate clocks. No external scripts.
"""
from pathlib import Path
from math import cos,sin,dist
from html import escape
import base64,json,gzip
from hashlib import sha256
from draw import OUT,INK,MUTED,require
from indoor391_plot import Sheet
from frontier_plot import equal_xy_transform,check_xy_fit
from return_indoor20 import read,save,digest,near,S
from return20_read import PRIOR

NAME='return20_pair';SIZE=(2440,2180)
L,R=68,2372
BLUE='#225C9C';TEAL='#007564';GREEN='#086D5C';DARK='#16364B';AMBER='#A65706';PLUM='#754395'
BG='#EEF4F6';VETO='#9D6D78';LIGHT='#D4EFE6';OLD='#A6C9E9';ADDED='#5DC1A7';AMBER_BG='#F6E6BF'
GRID='#D5E2E5';FR='#8BA1AB';GRAY='#526E7B';GOLD='#F39A23'
def txt(p,x,y,t,sz=24,c=INK,w='Regular',a='lm'):p.label(x,y,t,sz,c,w,a)
def heading(p,x,y,j,t):
    txt(p,x,y,j,27,TEAL,'Bold');txt(p,x+55,y,t,33,DARK,'Bold')
def dashed(p,a,b,c,width=3,gap=8):
    d=dist(a,b)
    def at(i):return tuple(x+(y-x)*i/d for x,y in zip(a,b))
    for k in range(0,int(d),gap*2):p.d.line([at(k),at(min(d,k+gap))],fill=c,width=width)
def load(name):
    fname=OUT/(name+'20_return.json');z=OUT/(name+'20_return_frames.json.gz')
    r=read(fname);require(digest(z)==r['frame_pack_sha256'],'frame pack')
    with gzip.open(z,'rb') as f:q=json.load(f)
    s={k:set(map(tuple,v)) for k,v in q['sets'].items() if isinstance(v,list)}
    m=r['metrics'];t=m['trigger'];a=q['frames'];j=m['events']
    require(len(a)==j['final'] and len(s['out'])==t['footprint'] and
        len(s['new_body'])==m['new_body'] and s['return_sweep']-s['out']==s['new_body'] and
        s['whole_segment']<=s['new_body']<=s['direct'] and not s['out']&s['whole_segment']
        and len(s['direct']-s['out'])==t['undriven'] and len(s['prior'])==t['prior_only']
        and len(s['new_ground'])==m['post_switch_gained_cells'] and not s['new_ground']&s['measured']
        and not m['prior_ground_in_issued'] and not m['prior_gate_in_issued']
        and j['arrived']+2==j['confirmed']==j['final']-1 and j['stationary_receipts']==list(range(j['arrived']+1,j['final']+1)),
        'actual support and terminal receipt')
    require(all(not f['return_step']['step_prior'] and not f['return_step']['step_prior_gates'] for f in a[200:-1]),'actual prior')
    return dict(report=r,m=m,t=t,a=a,s=s,key=name,proof=digest(fname))
def boxkey(p,x,y,c,t):
    p.d.rectangle((x,y-11,x+24,y+11),fill=c,outline=FR)
    txt(p,x+37,y,t,22,INK)
def linekey(p,x,y,c,t):
    p.arrow((x,y),(x+49,y),c,5,15);txt(p,x+63,y,t,22,INK)
def map_panel(p,z,x):
    m,t,a,s=z['m'],z['t'],z['a'],z['s'];ind=z['key']=='indoor'
    heading(p,x,246,'01' if ind else '02','Indoor  室内' if ind else 'Tunnel  隧道 · 第二轮')
    txt(p,x+1107,246,'v103 整车离圈' if ind else 'v198 整车离圈',23,MUTED,'Medium','rm')
    # Nearest-neighbour closed-cell map with exactly four screen pixels per cell.
    # A common viewport extent keeps the prior disk and every trajectory in frame.
    west=-80 if ind else -166;south=-84;width=270;height=169
    xb=((west-.5)*S,(west+width-.5)*S);yb=((south-.5)*S,(south+height-.5)*S)
    xy,box,scale=equal_xy_transform(xb,yb,x+54,316,4*width,4*height)
    l,b,r,d=box
    require(near(scale,100),'common map scale')
    points=[f['pose'][:2] for f in a]+[u[:2] for u in t['path']]+[(u*S,v*S) for u,v in s['out']|s['return_sweep']]
    points+=[(u,v) for u in (-3,3) for v in (-3,3)]
    fit=check_xy_fit(points,xb,yb,box,xy,15)
    p.d.rectangle(box,fill='white')
    def cellset(q,col):
        shown=0
        for i,j in q:
            if west<=i<west+width and south<=j<south+height:
                u=round(l)+(i-west)*4;v=round(b)+(south+height-1-j)*4
                p.d.rectangle((u,v,u+3,v+3),fill=col);shown+=1
        return shown
    counts={}
    for name,cells,col in [('direct_untraversed',s['direct']-s['out'],LIGHT),('prior',s['prior'],AMBER_BG),
            ('veto',s['veto'],VETO),('outbound',s['out'],OLD),('return_outside',s['new_body'],ADDED)]:
        counts[name]=cellset(cells,col)
    require(counts['outbound']==len(s['out']) and counts['return_outside']==len(s['new_body']),'full swept bodies')
    for xx in (range(-3,8) if ind else range(-6,4)):
        u=xy(xx,0)[0];p.d.line((u,d,u,d+7),fill=FR,width=2)
        txt(p,u,d+27,str(xx),21,MUTED,a='mm')
    for yy in range(-3,4):
        v=xy(0,yy)[1];p.rule(l-7,v,l,FR,2);txt(p,l-14,v,str(yy),21,MUTED,a='rm')
    txt(p,l-9,b-19,'Y / m',21,MUTED,'Medium','rm');txt(p,r-3,b-20,'X / m',21,MUTED,'Medium','rm')
    p.d.rectangle(box,outline=FR,width=2)
    ox,oy=xy(0,0);radius=3*scale
    for angle in range(0,360,5):p.d.arc((ox-radius,oy-radius,ox+radius,oy+radius),angle,angle+2.5,fill='#9B722C',width=3)
    # Exact straight 0.93 x 0.70 m vehicle envelope of the fully separated run.
    # The length annotation below always denotes centre travel, not rectangle width.
    p1,p2=m['whole_segment_endpoints'];u0,u1=sorted([p1[0],p2[0]])
    require(near(u1-u0,m['whole_segment_m']) and all(near(pose[1],0) and near(pose[2],0) for pose in (p1,p2)),'straight body')
    X1,Y1=xy(u0-.465,.350);X2,Y2=xy(u1+.465,-.350)
    p.d.rectangle((X1,Y1,X2,Y2),fill='#188970',outline='#03604F',width=2)
    # Original planned line and subsequent actual travel coincide except for
    # intermediate rotations: use one line and independently checked caption.
    out=[xy(*q['pose'][:2]) for q in a[:201]]
    back=[xy(*q['pose'][:2]) for q in a[200:]]
    p.d.line(out,fill='white',width=10,joint='curve');p.d.line(out,fill=BLUE,width=6,joint='curve')
    for i,j in ([(60,69),(102,115),(141,153),(168,177)] if ind else [(51,60),(73,81),(114,127),(161,170),(180,188)]):
        p.arrow(out[i-1],out[j-1],BLUE,6,18)
    if ind:
        # Incoming track and return overlap by the home point. A white casing
        # keeps the wider, underlying outbound blue visible on both edges.
        p.d.line(out[:50],fill=BLUE,width=14)
    p.d.line(back,fill='white',width=9,joint='curve');p.d.line(back,fill='#003F37',width=5,joint='curve')
    for i,j in ([(206,217),(253,266),(316,328)] if ind else [(216,226),(248,260),(290,300)]):
        p.arrow(back[i-201],back[j-201],'#003F37',5,17)
    # Segment boundaries are centre positions at the two real readbacks.
    ax0,ax1=xy(u0,0)[0],xy(u1,0)[0];mid=(ax0+ax1)/2
    sign=1 if ind else -1
    for u in (ax0,ax1):
        p.d.line((u,oy-8,u,oy+8),fill='white',width=3)
        p.d.line((u,oy+sign*39,u,oy+sign*68),fill=GREEN,width=3)
    p.rule(ax0,oy+sign*62,ax1,GREEN,3)
    caption=f"整车分离  {m['whole_segment_m']:.2f} m"
    bb=p.d.textbbox((mid,oy+sign*93),caption,font=__import__('draw').font(23,'Bold'),anchor='mm')
    p.d.rounded_rectangle((bb[0]-8,bb[1]-6,bb[2]+8,bb[3]+6),6,fill='white')
    txt(p,mid,oy+sign*93,caption,23,GREEN,'Bold','mm')
    xh,yh=xy(*t['pose'][:2])
    p.dot((xh,yh),11,AMBER);p.dot((ox,oy),11,INK)
    if ind:
        p.d.line((xh+4,yh+12,xh+4,yh+150,xh-14,yh+150),fill=AMBER,width=2)
        txt(p,xh-24,yh+150,'v201 返航',22,AMBER,'Bold','rm')
        p.d.line((ox,oy+12,ox,oy+80),fill=INK,width=2)
        txt(p,ox,oy+104,'初姿与返回点',22,INK,'Bold','mm')
        txt(p,*xy(3.62,2.34),'去程向东',22,BLUE,'Bold','mm')
        txt(p,*xy(4.18,-2.31),'车头向东，倒行向西',22,GREEN,'Bold','mm')
    else:
        p.d.line((xh-13,yh,xh-116,yh),fill=AMBER,width=2)
        txt(p,xh-126,yh,'v201 返航',22,AMBER,'Bold','rm')
        p.d.line((ox,oy-13,ox,oy-112),fill=INK,width=2)
        txt(p,ox-30,oy-135,'初姿与返回点',22,INK,'Bold','mm')
        txt(p,*xy(-1.17,-2.60),'去程向西',22,BLUE,'Bold','mm')
        txt(p,*xy(-1.72,1.98),'转正后向东前进',22,GREEN,'Bold','mm')
    return dict(box_px=box,bounds_m=[xb,yb],fit=fit,displayed_cells=counts,
        physical_swept_rectangle=[u0-.465,-.35,u1+.465,.35],centre_interval_m=[u0,u1])
def receipt(p,z,x):
    m,t,a=z['m'],z['t'],z['a'];ind=z['key']=='indoor';e=m['events'];v,w=m['whole_segment_intervals'][0]
    txt(p,x,1082,f"去程 {m['outbound_m']:.3f} m",28,BLUE,'Bold')
    txt(p,x+334,1082,f"返航实走 {m['return_m']:.3f} m",28,GREEN,'Bold')
    txt(p,x+1102,1082,f"比原路短 {m['saved_vs_static_reversal_m']:.3f} m",26,INK,'Bold','rm')
    p.rule(x,1117,x+1106)
    txt(p,x,1159,f"车心有 {m['centre_lengths_m']['direct_outside_sweep']:.2f} m 位于去程扫体外，返航新增驶过 {m['new_body']:,} 格。",25,INK,'Medium')
    txt(p,x,1210,f"整车分离的动作源为 v{v}–{w}，连续 {w-v+1} 拍，末次位移在 v{w+1} 读回。",24,INK)
    text='全程 169 拍倒行，车头始终朝东。' if ind else '先倒行 0.226 m，用 7 拍左转 45°，再前进 3.840 m。'
    txt(p,x,1261,text,24,INK)
    txt(p,x,1312,f"触发时实测 {t['measured']/625:.4f} m²，返程新增 {m['post_switch_gained_cells']:,} 格（{m['post_switch_gained_cells']/625:.4f} m²）。",24,MUTED)
    txt(p,x,1363,f"v{e['arrived']} 首达，v{e['confirmed']} 确认停稳，v{e['final']} 多一拍静止回读。",24,TEAL,'Bold')
    txt(p,x,1414,f"原计划 {len(t['path'])} 个姿态均依序读回。初姿与终姿均为 (0, 0) m、朝东 0°。",23,MUTED)
def prior_panel(p,z):
    heading(p,L,1519,'03','Indoor 余路曾用先验，实发下一拍均未使用')
    txt(p,R,1519,'两个场景均保留起点 3 m 仿真先验，去程初段都依赖过它。',23,MUTED,'Medium','rm')
    x=lambda v:437+(v-201)*9.
    rows=[('Indoor  余路方向检查','plan_prior_gate_xy',PLUM,'v214–254，最多 17 项'),
          ('Indoor  余路车身扫体','plan_prior',AMBER,'v228–268，最多 45 格')]
    for i,(cap,k,col,tag) in enumerate(rows):
        y=1600+i*67
        txt(p,L,y,cap,24,INK,'Medium')
        p.d.rectangle((x(201),y-21,x(373),y+21),fill=BG)
        arr=[len(f['return_step'][k]) for f in z['a'][200:-1]]
        for j,val in enumerate(arr):
            if val:p.d.rectangle((x(201+j),y+21-42*val/max(arr),x(202+j)-1,y+21),fill=col)
        txt(p,x(274),y,tag,22,col,'Bold')
    for v in [201,214,228,244,254,268,300,333,370]:
        u=x(v);p.d.line((u,1695,u,1703),fill=FR,width=2);txt(p,u,1724,'v'+str(v),20,MUTED,a='mm')
    txt(p,R,1600,'实发使用 0 项',23,GREEN,'Bold','rm')
    txt(p,R,1667,'实发使用 0 格',23,GREEN,'Bold','rm')
    txt(p,L,1788,'v244 的余路有 45 格车身支撑和 11 项方向检查依赖先验。当拍仅倒行 4 cm，494 格扫体和 2 项方向检查均有实测。',25,INK)
    txt(p,L,1842,'Indoor 的 172 拍、Tunnel 的 110 拍返航指令均未使用先验，含各自 3 拍静止。Tunnel 的剩余路线也未使用先验。',24,MUTED)
def build():
    zs=[load(tag) for tag in ('indoor','tunnel')]
    p=Sheet(*SIZE)
    txt(p,L,62,'探索 20 秒后，两场均穿过已测未驶区，回到初姿并停稳',45,DARK,'Bold')
    txt(p,R,62,'闭环仿真   /   两场各一轮',26,TEAL,'Bold','rm')
    txt(p,L,127,'两图等比例，底图冻结在返航触发帧 v201。实线箭头为车心实际平移方向，深绿带按 0.93 × 0.70 m 车身绘制，标尺量的是车心行程。',25,MUTED)
    p.rule(L,176,R)
    layouts=[map_panel(p,z,x) for z,x in zip(zs,[L,1266])]
    for z,x in zip(zs,[L,1266]):receipt(p,z,x)
    # Separate legend from map frames and notes.
    p.rule(L,1463,R);prior_panel(p,zs[0]);p.rule(L,1890,R)
    y=1941
    for x,col,t in [(L,LIGHT,'触发时直测未驶'),(314,OLD,'去程整车扫体'),(550,ADDED,'返航新驶过'),(774,'#188970','整车分离段'),
        (995,AMBER_BG,'仅靠先验'),(1185,VETO,'否决'),(1325,'white','无当前支撑')]:boxkey(p,x,y,col,t)
    linekey(p,1545,y,BLUE,'去程');linekey(p,1710,y,'#003F37','返程')
    dashed(p,(1886,y),(1953,y),'#9B722C',3);txt(p,1968,y,'起点 3 m 先验边界',22,INK)
    txt(p,L,1999,'整车分离要求每拍保守闭格扫体与去程整车并集无交集，且在触发与签发时都有直测支撑。图为局部，去程反序仅作静态长度参照。',23,INK)
    txt(p,L,2052,'首帧 v1 的消息戳为 0.1 s。v201 任务已过 20.0 s，观测戳 20.1 s，RViz 底栏可见 20.20 s。原截图未开启“已扫未驶”层，此处按原始栅格重绘。',23,MUTED)
    txt(p,L,2106,'来源  ·  Indoor 20_01、Tunnel 20_02 的 HT、里程、路径、执行回执及实体位姿。Tunnel 20_01 中断，单独保留，未拼入第二轮。',23,MUTED)
    txt(p,R,2106,'世界坐标  ·  单位 m',22,TEAL,'Medium','rm')
    p.save(NAME)
    save(OUT/(NAME+'_layout.json'),dict(dimensions=SIZE,map_layout=layouts,checked_text=len(p.labels),
        summaries=[z['proof'] for z in zs],render=digest(OUT/(NAME+'.png'))))
    gallery(zs)
def gallery(zs):
    def raw(src):
        blob=src.read_bytes();return 'data:image/png;base64,'+base64.b64encode(blob).decode('ascii')
    doc=['''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>20 秒返航 · 同一时刻核对原始 RViz</title><style>
body{font:17px/1.65 system-ui,sans-serif;background:#f1f6f7;color:#18364a;margin:0}main{max-width:1420px;margin:auto;padding:1.3em}
h1{font-size:1.7em}h2{font-size:1.25em}h1,h2,summary{font-weight:700}section,details{background:white;border-radius:10px;padding:.9em 1.2em;margin:1em 0}summary{cursor:pointer;color:#006957}img{display:block;max-width:100%;height:auto;margin:auto}a{color:#006957}nav a{margin-right:1.2em}details p{margin:.5em 0}.proof{overflow-wrap:anywhere;color:#466173;font-size:.8em}
</style><main><h1>探索 20 秒后的返航 · 数据图与原始 RViz 核对</h1>
<nav><a href="#indoor">Indoor 原图</a><a href="#tunnel">Tunnel 原图</a></nav>
<p>展开各帧可看完整截图。标题数字取自同版原消息与实体回读。左上任务经过时间以 v1 为零，右下面积横轴显示观测戳，底栏显示独立推进的 ROS 时钟。截图是异步显示，不能据此断言全部图层同时冻结。</p>
<p>原图仅勾选 HT 的 s0，未开启 Scanned, undriven。下方数据图按原始 HT 和已发布的未驶栅格核对。没有 v1 截图，v2 已前进 4 cm。各自末观测只有 HT、里程及执行状态。</p>''']
    doc.append('<section><img alt="两场返航等比例数据图" src="'+raw(OUT/(NAME+'.png'))+'"></section>')
    for z in zs:
        m=z['m'];a=z['a'];ind=z['key']=='indoor'
        doc.append(f'<section id="{z["key"]}"><h2>{z["key"].title()} · {escape(z["report"]["name"])}</h2>')
        doc.append(f'<p>首帧实测 {m["trigger"]["initial_measured"]/625:.4f} m²。v201 计划长 {m["return_m"]:.4f} m，共 {len(m["trigger"]["path"])} 个局部姿态。返航路点均依序实走。未执行去程倒放参照。</p>')
        for j,(sv,f) in enumerate(z['report']['photos'].items()):
            v=int(sv);fr=a[v-1];src=Path(f['file']);require(digest(src)==f['sha256'],'photo changed')
            title=['首张留图','整车首出 3 m 圈','返航触发','接近初姿','两拍静止确认'][j]
            d=fr['incoming'][0];s=fr['next'][0]
            motion=lambda val:('倒行' if val<0 else '前进')+f' {abs(val)*100:.2f} cm' if val else '无平移'
            doc.append(f'<details{" open" if v==201 else ""}><summary>v{v}　{title}　·　经过 {f["elapsed_s"]:.1f} s　·　观测戳 {f["observation_ns"]/1e9:.1f} s　·　底栏 {f["visible_ros_clock_s"]:.2f} s</summary>')
            doc.append(f'<p>截图触发与左上面板均为 v{v}，右下面积轴末值 {f["area_axis_last_s"]:.1f} s。实测 {fr["measured"]/625:.4f} m²，直测未驶 {fr["untraversed"]/625:.4f} m²。上拍回读{motion(d)}，此拍签发{motion(s)}。余路车身仅靠先验 {fr["prior_in_plan"]} 格。</p>')
            doc.append(f'<img loading="lazy" alt="{title}原始 RViz" src="{raw(src)}"><p class="proof">{src.name} · SHA-256 {f["sha256"]}</p></details>')
        e=m['events'];doc.append(f'<p>v{e["arrived"]} 首达，v{e["confirmed"]} 确认，v{e["final"]} 又收到一拍静止。该末帧没有新导航或截图。</p></section>')
    doc.append('</main></html>')
    (OUT/(NAME+'_rviz.html')).write_text(''.join(doc))
if __name__=='__main__':build()
