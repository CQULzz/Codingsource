"""Build the file:// comparison from existing unmodified screenshots. No network or JS."""
from pathlib import Path
import json,hashlib
from plot_common import E,digest
OUT=E/'visual/pivot391_prep'; OLD=E/'visual/return380_prep'
assert digest(OUT/'pivot_three.json')=='4ad9e645737b3bb906e8433881c3c17d3819d42afa8c14cee2e3aa113d99bb33'
data=json.loads((OUT/'pivot_three.json').read_bytes());src=json.loads((OLD/'rviz_sources.json').read_bytes())
def panel(k,v,title,desc):
    if k=='pivot':
        rec=next(w for w in data['pivot']['photos'] if w['trigger']==v)
        path=rec['local']
    else:
        rec=src['runs'][k]['captures'][str(v)]
        path='../return380_prep/'+rec['copy']
    assert digest(OUT/path)==rec['sha256'] and rec['trigger']==rec['last_panel']==v
    ros=rec['visible_ros_time_s']
    return f'<figure id="{k}-{v}"><h3>{title}　v{v}</h3><a href="{path}"><img width="1310" height="860" src="{path}" alt="{title}第{v}版原始 RViz 截图"></a><figcaption>{desc}</figcaption><small>任务 {(v-1)/10:.1f} s　观测 {v/10:.1f} s　底栏 {ros:.2f} s</small></figure>'
page='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src 'self' file:; style-src 'unsafe-inline'; base-uri 'none'"><title>从同一个转角出发 · 三轮返航原图</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f5f8f7;color:#102f42;font:16px/1.66 "Noto Sans CJK SC","Microsoft YaHei",sans-serif}main{width:min(94%,1650px);margin:auto;padding:0 0 50px}header,nav{display:flex;align-items:center;gap:15px;flex-wrap:wrap}header{justify-content:space-between;border-bottom:1px solid #c5d6d5;padding:16px 0}a{color:#006859;text-underline-offset:4px}a:hover{color:#ae480f}h1{font-size:clamp(28px,2.7vw,41px);margin:22px 0 8px;line-height:1.3}p{margin:9px 0;color:#436176}h2{font-size:24px;margin:29px 0 13px}h3{font-size:20px;margin:0 0 9px}section{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:18px}figure{margin:0;padding:16px;background:white;border:1px solid #d2dfdf;border-radius:8px}img{display:block;width:100%;height:auto}figcaption{margin:10px 0 5px}small{display:block;color:#516b7a;font-size:14px}aside{margin:21px 0 18px;padding:14px 20px;border-left:4px solid #067769;background:#e1f1eb}aside a{font-weight:650}footer{margin-top:30px;border-top:1px solid #c5d6d5;padding-top:18px;color:#466175}@media(max-width:960px){section{grid-template-columns:1fr}figure{padding:12px}main{width:92%}header{gap:6px}nav{gap:13px;font-size:14px}body{font-size:15px}h2{font-size:21px}}
</style>
<main><header><b>Indoor　/　闭环仿真　/　原生 RViz</b><nav><a href="../index.html#return">返回演示首页</a><a href="pivot_three.png">实走与原计划</a><a href="../return380_prep/detour_rviz.html">原版与绕行版详情</a></nav></header>
<h1>同一个转角，只有绕行版回到家</h1>
<p>三轮均在探索 30 秒后转入返航。v380 实姿与地图仍相同，下一帧才收到不同的位姿和观测。点击任意截图查看未经改动的原图。</p>
<h2>第一处分歧　·　v380 当帧决策</h2><section>'''
page+=panel('old',380,'原版','本帧拒发，下一拍原地静止。')+panel('pivot',380,'原地重观','只签发转向观察段，下一拍右转 0.12 rad。')+panel('new',380,'绕行','先去实测未驶的临时目标，下一拍前进 6 cm。')
page+='''</section><aside><a href="pivot_three.png">打开等比例轨迹和逐拍对照 ↗</a>　重观版实际右转了 11 拍。v391 新整路接管，先左转，v392 才开始平移。该时刻没有保存 RViz 截图，依据是原始 Path 和下一拍实体回读。</aside>
<h2>随后发生了什么　·　各组按自己的观测时间标注</h2><section>'''
page+=panel('old',440,'原版停滞','已连续拒发，v441 末回读距家 8.667 m。')+panel('pivot',455,'重观版再停','接管后实走 1.659 m。画面上的倒车 4 cm 是上一步，本帧开始拒发。')+panel('new',746,'绕行版到位确认','v744 回到初姿，v746 确认，v747 另有一拍静止回读。')
page+='''</section><h2>重观版的终点</h2><section>'''+panel('pivot',515,'第 61 拍拒发','原地停在 (8.36, 0) m，v516 末回读没有再签发计划。')+'''<div><h3>接上新路时，原来的缺口仍在</h3><p>v391 可用的是新路。同一时刻复核旧余路，34 个动作仍未通过。原两格到 v424 才恢复支撑，原方向读格依旧缺分。</p><p>v455 首次触及 Hybrid 连接限额，接下来 60 拍触及接边限额。预算用尽不能证明地形无路。</p></div><div><h3>截图时间怎么读</h3><p>任务从第 1 帧算起。v301 对应任务 30.0 秒，消息头为 30.1 秒。截图下方另列原画面底栏 ROS 时钟，图层异步刷新。</p><p>实走、转角和到站均按控制与下一帧回读核对。截图上的路网、路径及箭头不能单独证明执行。</p></div></section>
<footer>每种方式各一次。同场景仿真没有实车安全或跨场景结论。<a href="../index.html#return">返回自动返航专题</a></footer></main></html>'''
(OUT/'pivot_rviz.html').write_text(page,encoding='utf-8')
