"""Publish the 11 unaltered, SHA-bound RViz captures from the two Indoor30 runs.
Offline only. Resolve local image links without a service or a network request.
"""
from collections import defaultdict
from datetime import datetime
from math import dist
from pathlib import Path
import json
from PIL import Image
from return_indoor20 import (WS,OUT,TICK,require,digest,read,rows,ingest_packets,
                             wire_pose,read_wire,path,validate_motion,aligned,near)
DEST=OUT/'return380_prep'
SRC=Path('/mnt/data/scout_research_20261219')
# Manually read the actual panel time, coverage-plot right edge, ROS Time and
# ROS Elapsed, in seconds, on each SHA-bound PNG. Never inferred from a tick.
OLD={2:(.1,.2,.30,.20),103:(10.2,10.3,10.40,10.30),301:(30.,30.1,30.20,30.10),
     380:(37.9,38.,38.10,38.),440:(43.9,44.,44.10,44.)}
NEW={2:(.1,.2,.30,.20),103:(10.2,10.3,10.40,10.30),301:(30.,30.1,30.20,30.10),
     380:(37.9,38.,38.10,38.),702:(70.1,70.2,70.30,70.20),746:(74.5,74.6,74.70,74.60)}
RUNS={
 'old':('review02','return30_01','fb540446127142d8630304a54eaca118829d8f00746427c189e761a45e647b34',441,7107,OLD),
 'new':('detour01','return_detour_01','3594194cb94cfd964a76e581e05487c51ef1bbead9d7a105f5ecc309fd4e28f6',747,11947,NEW)}
def collect(k):
    name,review,pin,N,count,visible=RUNS[k]
    root=SRC/(name+'_return_indoor_30_01')
    ref=WS/'evidence'/'replay'/review/'ORIGINALS.sha256'
    require(digest(ref)==pin,'retired archive index')
    hashes={Path(f):s for s,f in (z.split(None,1) for z in ref.read_text().splitlines()) if f.startswith(str(root)+'/')}
    def checked(p):
        require(p.is_relative_to(root) and digest(p)==hashes[p],str(p))
        return p
    trace=rows(checked(root/'sim/trajectory.jsonl'))
    panels=rows(checked(root/'panels.jsonl'))
    photos=read(checked(root/'milestones.json'))['photos']
    arr=rows(checked(root/'arrival.jsonl'))
    group=defaultdict(lambda:defaultdict(list))
    for r in arr:
        v=r['version']; require(v*TICK==r['stamp_ns'] and Path(r['file']).name==r['file'],'index')
        group[v][r['topic']].append(r)
    wire={root/'wire'/r['file']:r['sha256'] for r in arr}
    require(len(trace)==N and [r['v'] for r in panels]==list(range(1,N)) and
            set(group[N])==({'ht','odom','execution_status'} | ({'observed','untraversed'} if k=='new' else set())) and len(arr)==len(wire)==count and
            wire=={p:s for p,s in hashes.items() if p.suffix=='.cdr'} and
            set(visible)=={q['trigger'] for q in photos} and len(photos)==len(visible) and
            {root/q['file'] for q in photos}=={p for p in hashes if p.suffix=='.png'},'inventory')
    def raw(v,keys):
        return ingest_packets({q:group[v][q] for q in keys},v*TICK,ROOT=root)
    saved={}
    for r in photos:
        v=r['trigger'];image=checked(root/r['file']);a,b,c,e=visible[v]
        label=r['overlay'];ns=v*TICK
        require(read(checked(image.with_suffix('.json')))==r and r['sha256']==hashes[image] and
                r['last_panel']==v and panels[v-1]['text']==label and f'v{v} ' in label and
                f'{a:.1f} s' in label and near(b,ns/1e9) and near(a,b-.1) and
                datetime.fromisoformat(r['requested'])<=datetime.fromisoformat(r['captured']),'panel and timing')
        with Image.open(image) as im:
            require(im.size==(1310,860) and im.format=='PNG','native raster')
            im.verify()
        src,fb,h=raw(v,['odom','execution_status','navigation_status','path','global_path','ht'])
        nxt,fb2,h2=raw(v+1,['odom','execution_status'])
        first,second=trace[v-1:v+1]
        pose=wire_pose(src,v,first,fb);post=wire_pose(nxt,v+1,second,fb2)
        validate_motion(pose,post,second['signed_m'],second['turn_rad'])
        nav=read_wire(src['navigation_status'],'navigation_status',ns)[0]
        loc=path(src['path'],ns);glob=path(src['global_path'],ns)
        require(nav==second['source_status'] and nav['version']==second['source_version']==v and
                nav['plan_ns']==nav['map_ns']==second['source_plan_ns']==second['nav_ack_ns']==ns and
                nav['ok']==bool(loc)==bool(glob) and nav['path_poses']==len(loc) and
                f"实测 {nav['measured_cells']/625:.2f} m²" in label and
                f"未驶 {nav['untraversed_cells']/625:.2f} m²" in label and
                (v<301 or (nav['handoff']['return_trigger_ns']==301*TICK and
                aligned(nav['target'],[0,0,0]))),'source plan vs panel and next receipt')
        filename=f'rviz_{k}_v{v}.png'
        target=DEST/filename
        if not target.exists():target.write_bytes(image.read_bytes())
        require(digest(target)==hashes[image],'unaltered PNG')
        saved[v]=dict(original=r['file'],sha256=hashes[image],copy=filename,
            milestone=r['milestone'],trigger=v,last_panel=r['last_panel'],requested=r['requested'],captured=r['captured'],
            observation_ns=ns,panel_elapsed_s=a,plot_right_edge_s=b,visible_ros_time_s=c,visible_ros_elapsed_s=e,
            panel_text=label,source_cdr=h,readback_cdr=h2,pose=pose,readback_pose=post,
            incoming=[first['signed_m'],first['turn_rad']],outgoing=[second['signed_m'],second['turn_rad']],
            received_v=v+1,status=nav['status'],path_count=len(loc),global_count=len(glob),
            prefix_source=nav.get('prefix_source'),intermediate_target=nav.get('intermediate_target'),
            measured_cells=nav['measured_cells'],untraversed_cells=nav['untraversed_cells'])
    q=saved[380]
    require(near(q['incoming'][0],.02944271909999247) and '上步实测  前进 2.94 cm' in q['panel_text']
            and q['incoming'][1]==0 and q['measured_cells']==59545 and q['untraversed_cells']==51661,'same incoming')
    if k=='new':
        require(q['status']=='verified_prefix' and q['prefix_source']=='measured_hub' and
                q['path_count']==15 and q['outgoing']==[.06,0] and
                dist(q['intermediate_target'][:2],[7.68,-.96])<1e-9 and
                next(i+1 for i,t in enumerate(trace) if i>=300 and aligned(t['odom_xyyaw'],[0,0,0]))==744 and
                all(t['state']=='reached' and t['signed_m']==t['turn_rad']==0 and
                    aligned(t['odom_xyyaw'],[0,0,0]) for t in trace[744:747]),'new result')
    else:
        require(q['status']=='no_candidate' and not q['path_count'] and
                all(t['state']=='stopped' and t['source_status']['status']=='no_candidate' and
                    t['signed_m']==t['turn_rad']==0 and aligned(t['odom_xyyaw'],q['pose']) for t in trace[380:441]),
                'old result')
    return dict(archive=str(root),manifest=str(ref.relative_to(WS)),manifest_sha256=pin,
                indexed_cdr=count,frames=N,panels=N-1,terminal_topics=sorted(group[N]),captures=saved)
LABEL={2:'首张留图',103:'整车离开 3 m 先验圈',301:'接管返航',380:'首处分歧',
       440:'停滞终点',702:'接近初姿',746:'确认停稳'}
def card(k,q):
    v=q['trigger'];old=k=='old';arm='原版' if old else '绕行版'
    title=LABEL[v];info={2:'探索开始后首张原图，v1 未留图。',103:'整车已离开先验范围，目标仍属探索任务。',
        301:'探索满 30 秒，改以任务初姿为目标。首拍倒行 4 cm。',
        380:('无连接候选，路径为空。实发零动作，v381 保持原位。' if old else
             '签发通往首个实测枢纽的 15 个姿态。v381 回读前进 6 cm。'),
        440:'v380 至 v440 连续 61 拍拒发，v441 最后回读仍停在转角。',
        702:'面板显示距初姿 1.48 m。车头朝东，本拍继续倒行 4 cm。',
        746:'v744 首次回到初姿，v745、746 静止回读后确认。v747 再次静止。'}[v]
    if v==380:title='停在转角' if old else '先到实测枢纽'
    alt=f'Indoor 闭环仿真 · {arm} v{v} {title}的 RViz 原始截图'
    timing=f"任务 {q['panel_elapsed_s']:.1f} s　观测 {q['observation_ns']/1e9:.1f} s　底栏 {q['visible_ros_time_s']:.2f} s"
    return f'''<figure class="{k}" id="{k}-{v}">
    <figcaption><h3>{arm} <span>v{v}</span> · {title}</h3><p>{info}</p></figcaption>
    <a class="photo" href="{q['copy']}" aria-label="打开{alt}"><img src="{q['copy']}" alt="{alt}" width="1310" height="860" loading="{'eager' if v==380 else 'lazy'}"></a>
    <div class="time"><span>{timing}</span><a href="{q['copy']}">原图 ↗</a></div></figure>'''
def render(data):
    def pair(a,b):
        return '<div class="pair">'+card('old',data['old']['captures'][a])+card('new',data['new']['captures'][b])+'</div>'
    out='''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src 'self' file:; style-src 'unsafe-inline'">
<title>Indoor 30 秒返航 · 两轮 RViz 原图对照</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f4f7f7;color:#142f40;font:16px/1.62 system-ui,"Noto Sans CJK SC",sans-serif}
main{margin:auto;max-width:1530px;padding:20px clamp(16px,3vw,48px) 44px}a,summary{color:#00685e;font-weight:650;text-underline-offset:.2em}
a:focus-visible,summary:focus-visible{outline:3px solid #9b6700;outline-offset:4px}header{display:flex;gap:10px 22px;align-items:center;justify-content:space-between;flex-wrap:wrap}
nav{display:flex;gap:6px 20px;flex-wrap:wrap}header,nav,.time{font-size:.92rem}header b{letter-spacing:.02em;color:#506572}
h1,h2,h3,p,figure{margin:0}h1{font-size:clamp(1.55rem,2.35vw,2.35rem);line-height:1.3;margin:20px 0 8px}h2{font-size:1.4rem;margin:28px 0 6px}h3{font-size:1.16rem;line-height:1.42}h3 span{font-variant-numeric:tabular-nums;margin-left:.25em}
.lead{color:#344f60;margin-bottom:15px}figure{--tone:#006e60;background:white;min-width:0;border-top:4px solid var(--tone);display:flex;flex-direction:column;box-shadow:0 1px 4px #16334212}figure.old{--tone:#a63821}
.pair{display:grid;gap:20px;grid-template-columns:repeat(2,minmax(0,1fr));margin-top:12px}
figcaption{padding:12px 16px 11px;flex:1}figcaption p{font-size:.96rem;margin-top:3px}h3{color:var(--tone)}
img{display:block;width:100%;height:auto}.photo{display:block;cursor:zoom-in}.time{display:flex;justify-content:space-between;align-items:center;gap:8px;padding:9px 15px;color:#415967;flex-wrap:wrap;font-variant-numeric:tabular-nums}
.time a{white-space:nowrap}.note{margin-top:14px;color:#395366;font-size:.94rem}
details{margin-top:16px;border-top:1px solid #cad7de;padding:15px 0 0}summary{cursor:pointer}.solo{max-width:920px;margin:16px auto}
.links{margin-top:18px;display:flex;gap:10px 14px;flex-wrap:wrap}.links a{background:#e1eeeb;border-radius:5px;line-height:1.5;padding:9px 14px;text-decoration:none}.links a:first-child{background:#00685e;color:white}.links a:hover{text-decoration:underline}
footer{border-top:1px solid #cad7de;margin-top:25px;padding:16px 0;color:#415967;font-size:.94rem}footer a{display:inline-block;margin-right:20px}
@media(max-width:820px){main{padding:16px 14px 28px}.pair{grid-template-columns:minmax(0,1fr);gap:16px}.time{padding:8px 11px;font-size:.84rem}.time span{word-spacing:-.05rem}figcaption{padding:10px 12px}header,nav{font-size:.88rem}h1{margin-top:15px}h2{font-size:1.25rem}h3{font-size:1.08rem}.links a{padding:8px 10px}.lead{font-size:.96rem}}
</style></head><body><main id="top">
<header><b>Indoor　 /　闭环仿真　 /　RViz 原始截图</b><nav><a href="../index.html#return">返回演示首页</a><a href="#end">查看末态</a><a href="#more">更多原图</a></nav></header>
<h1>同一转角，v380 首次发出不同指令</h1>
<p class="lead">两轮都在探索 30 秒后返航。v380 的实姿、HT 与扫描摘要仍一致。面板的“上步实测前进 2.94 cm”来自 v379，下面列出的是 v380 的指令和下一拍回读。</p>'''
    out+=pair(380,380)
    out+='''<p class="note">点击图片可看原分辨率。橙红箭头表示车头，青箭头表示上一步位移。粉红撤销边不可循迹。两张原图仅勾选 HT 正东 s0，未开启“已扫未驶”图层。</p>
<div class="links"><a href="detour.png">实走轨迹与原始地图</a><a href="detour_detail.png">读格与整路接通时序</a><a href="detour_maps.png">两次选站的原始栅格</a><a href="stop_v380.png">原版停车位置</a></div>
<section id="end"><h2>两轮各自的最后一张截图</h2>
<p>分叉后的两轮各看自己的后续。以下分别是原版末次拒发和绕行版停稳确认，采集时刻不同。</p>'''
    out+=pair(440,746)
    out+='''<p class="note">两轮末次回读 v441、v747 均无新规划和截图。v747 另有已观测与未驶栅格。绕行版 v407、410、445、454、471、482 也没有截屏。上方数据图用相应原始消息和离线核验解释这些时刻。</p></section>
<section id="more"><h2>其余七张原始截图</h2><details><summary>绕行版 v702　接近初姿</summary><div class="solo">'''
    out+=card('new',data['new']['captures'][702])+'</div></details>'
    for v in (301,103,2):
        out+=f'<details><summary>两轮 v{v}　{LABEL[v]}</summary>'+pair(v,v)+'</details>'
    return out+'''</section><footer><p>左上角任务时间从首张同步图算起，观测戳从 0.1 s 开始。两轮 v301 的返航触发戳均为 30.1 s，对应任务经过 30.0 s。右下角曲线末端为观测戳，底栏 ROS 时钟独立推进。截图触发与面板版号相同，各图层可能异步刷新。</p>
<p class="note">离线核验中，v454 允许先验时全图首通，v455 独立重问原稀疏求解器才首次通过，v471 全图首次有全直测路线。v455–481 实际未重问，27 条离线替代均涉及先验且从未执行。首条的首控就与实发不同。成功查询墙钟 192–653 ms，均超过仿真一拍的 100 ms。v482 才实际重查并签发。</p>
<p class="note">原版 5 张，绕行版 6 张，均为归档 PNG 原件。只反映这两次定高仿真。</p>
<nav><a href="rviz_sources.json">原图与回读核验记录</a><a href="#top">回到 v380</a><a href="../index.html#return">返回演示首页</a></nav></footer></main></body></html>'''
def main():
    DEST.mkdir(parents=True,exist_ok=True)
    data={k:collect(k) for k in RUNS}
    a,b=[data[k]['captures'][380] for k in RUNS]
    require(a['pose']==b['pose'] and a['source_cdr']['ht']==b['source_cdr']['ht'] and
        a['source_cdr']['odom']==b['source_cdr']['odom'] and
        a['source_cdr']['path']!=b['source_cdr']['path'] and a['readback_pose']!=b['readback_pose'],'v380 pair')
    html=render(data)
    require(html.count('<img ')==11 and all(html.count('src="'+z['copy']+'"')==1
            for r in data.values() for z in r['captures'].values()),'eleven distinct images')
    page=DEST/'detour_rviz.html'
    page.write_text(html,encoding='utf-8')
    proof=dict(scope='Two signed Indoor30 runs. Unmodified PNG copies. CDR indices checked in full, source and next-receipt packets decoded at the image events.',
               clocks='Read from the actual signed PNGs by visual inspection. Panel left is mission elapsed. ROS Time and ROS Elapsed are separately transcribed. Layers may refresh asynchronously.',
               tick_ns=TICK,return_trigger_ns=301*TICK,html_sha256=digest(page),runs=data)
    (DEST/'rviz_sources.json').write_text(json.dumps(proof,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(page,digest(page),len(html.encode()),'bytes')
if __name__=='__main__':main()
