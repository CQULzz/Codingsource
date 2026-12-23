"""Build the small file:// Tunnel193 guide from the independently checked summaries."""
from pathlib import Path
import json
from plot_common import E, digest

out = E / 'visual' / 'tunnel193_six'
assert __debug__
assert digest(out / 'six.json') == '613c6974f308f337d0932d40663a769671fba0f10c581b934232faeb9246b979'
data = json.loads((out / 'six.json').read_bytes())
for name, layout in json.loads((out / 'six_layout.json').read_bytes()).items():
    assert digest(out / (name + '.png')) == layout['sha256']
names = [('baseline', '稀疏路网'), ('repair', '稀疏路网修补'), ('full_grid', '完整格 A*'),
         ('direct_hybrid', '直接 Hybrid A*'), ('planar_mean', '二维均值'), ('planar_mean_ps16', '二维均值＋16 向简化')]
summaries = [data['arms'][k]['summary'] for k, _ in names]
a, b = summaries[-2:]
assert sum(q['ticks'] for q in summaries) == 1644
assert a['spin'] - b['spin'] == a['ticks'] - b['ticks'] == 190
assert a['reverse'] == b['reverse'] == 195 and a['forward'] == b['forward'] == 0
assert [q['planar_counts']['post_grid_reads'] for q in (a,b)] == [528,75540]
assert b['planar_counts']['post_pairs'] == 5934
assert all(q['stationary'] == 2 for q in summaries)
rows = []
for (_, name), q in zip(names, summaries):
    rows.append(f"""<tr><th scope="row">{name}</th><td>{q['ticks']}</td><td>{q['ticks']/10:.1f}</td><td>{q['wall_launch_s']:.3f}</td><td>{q['travel_m']:.4f}</td><td>{q['spin']}</td></tr>""")
page = '''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; base-uri 'none'; form-action 'none'">
<title>如何复算六轮实走与用时 · Scout</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f7f9f8;color:#102e40;font:16px/1.74 "Noto Sans CJK SC","PingFang SC","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{margin:auto;padding:0 0 42px;width:min(92%,1070px)}a{color:#006554;text-underline-offset:4px;text-decoration-thickness:1px}a:hover{color:#9f4107}a:focus-visible{outline:3px solid #c07b18;outline-offset:3px}
header,nav,footer{display:flex;align-items:center;flex-wrap:wrap;gap:12px 22px}
header,footer{justify-content:space-between;border-bottom:1px solid #bfcfd0;padding:18px 0;font-size:15px}
footer{border:0;border-top:1px solid #bfcfd0;margin-top:28px;color:#4a6070}
h1,h2,p{margin:0}h1{font-size:clamp(28px,3.35vw,43px);line-height:1.28;margin:27px 0 13px;letter-spacing:-.025em}
h2{font-size:clamp(20px,2vw,25px);margin:28px 0 10px;line-height:1.44}
p{margin:8px 0;color:#365468}strong{color:#102e40}p.lead{font-size:17px}aside{padding:12px 18px;margin:18px 0 13px;border-left:4px solid #006956;background:#e3f1eb}aside p{margin:3px 0;color:#164a44}
table{width:100%;text-align:right;border-collapse:collapse;font-size:16px;background:#fff}
th,td{padding:9px 15px;border-bottom:1px solid #cfdddd}thead{color:white;background:#15384c;font-size:14px}th{font-weight:600}th:first-child{text-align:left}
tbody tr:nth-last-child(-n+2){background:#eaf4f0}tbody tr:last-child td:nth-child(3),tbody tr:last-child td:last-child{font-weight:700;color:#006354}
small{display:block;color:#486473;font-size:14px;line-height:1.65;margin-top:9px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:28px}.grid article{min-width:0}.grid h2 a{display:inline-block}
code,pre{overflow-wrap:anywhere;font-size:14px}pre{padding:16px;background:#e9eff1;white-space:pre-wrap;line-height:1.7}
@media(max-width:740px){main{width:92%}header,footer,nav{font-size:14px;gap:8px 13px}body,p.lead{font-size:15px}h1{margin-top:20px}
.grid{display:block}aside{padding:9px 13px}thead{font-size:13px}th,td{padding:7px 5px}table{font-size:14px}
tbody th{max-width:9em}th:nth-child(5),td:nth-child(5),th:nth-child(6),td:nth-child(6){display:none}}
@media(max-width:410px){th,td{padding:7px 4px}tbody th{width:31%}table,thead{font-size:13px}nav{font-size:13px}}
</style></head><body><main>
<header><b>SCOUT　/　Tunnel193　/　闭环仿真</b><nav><a href="../index.html#paths">回到隧道专题</a><a href="six.png">六法总图 ↗</a><a href="six_detail.png">转向近景 ↗</a></nav></header>
<h1>少转 190 拍，用时差多少？</h1>
<p class="lead">六轮均从 (0, 0, 0°) 到达 (−7.68, 2.88, −45°)，到姿后静止两拍。每种方法各运行一次，与首页 237 帧演示分档记录。</p>
<aside><p><strong>仿真用时</strong>按实控拍数乘 0.1 秒，包含两拍静止确认。首张图的头戳是 0.1 秒，任务从 0 秒计。</p>
<p><strong>宿主墙钟</strong>从本轮启动到结束，包含启动、计算和等待。两种时间都覆盖整轮，不能用来推算某段的计算耗时。</p></aside>
<table aria-label="六次任务的仿真用时与宿主墙钟"><thead><tr><th scope="col">方法</th><th scope="col">总拍</th><th scope="col">仿真秒</th><th scope="col">墙钟秒</th><th scope="col">实走 m</th><th scope="col">转动拍</th></tr></thead><tbody>''' + ''.join(rows) + '''</tbody></table>
<small>后两行是在相同二维均值规则下加入路径简化前后的实绩。路程从 8.9432 m 缩短至 8.7580 m，转动从 231 拍降至 41 拍。两轮倒行均为 195 拍，无前进。</small>
<div class="grid"><article><h2><a href="six.png">图一　实走与整轮开销 ↗</a></h2>
<p>按当拍实控与下一帧实体回读累计里程。两种稀疏方法同轨，合用一个坐标窗。绿色圆圈是固定 3 m 先验，离圈按整车矩形完全离开判定。</p>
<p>图中“总拍 / 秒”对应上表的总拍和仿真秒，“启动至结束 / s”对应墙钟秒。简化版路程最短，仍比稀疏路网和完整格各多 3 拍。</p></article>
<article><h2><a href="six_detail.png">图二　计划和实走何时分开 ↗</a></h2>
<p>上排是 v28 发出的路径。v53 原版倒行 5.66 cm，简化版原地右转 0.12 rad，v54 实姿才不同。该段 52 对 44 拍，合 5.2 对 4.4 仿真秒。</p>
<p>下排是实际回读局部。末段分别从 v142、v134 起，含确认共 287 对 105 拍，合 28.7 对 10.5 仿真秒。两轮的观测历史已经不同。原档没有分段墙钟。</p></article></div>
<h2>简化额外做了哪些计算？</h2>
<p>两轮共同使用八邻域 A*。简化版还检查了 5,934 对点，后处理格子读取从 528 次增至 75,540 次。之后仍逐动作核对方向、支撑与挡位。动作层总请求由 46,746 次降至 30,720 次，其总数包含维护、缓存命中与强制重验。每图同限 16,384 次，二维建图、视线检查和动态规划另计，不能推出等算力。</p>
<h2>怎样复核？</h2>
<p>按 <a href="six.json">逐拍数据</a>中的 <code>arms</code> 读取各轮 <code>frames</code>、<code>dispatches</code> 和 <code>summary</code>。对相邻实姿、实控和每次签发的 Path 分别计数。平移累计绝对距离，转动累计绝对转角。上表的墙钟读取 <code>wall_launch_s</code>。</p>
<p>共核 1,644 拍。HT 与里程核两端索引及签收记录，点云仅有摘要。六轮末次回读只有实体和里程，缺少独立控制器终锁和六话题终签。此处只报告原规则下的到达。六种方法分属两个冻结安装，单场结果不能推及实车安全或一般性能。</p>
<p>完整复算需要本机原始档与工具目录。以下命令从 <code>scout_ws</code> 执行。只查看两张图不需要运行命令。</p>
<pre>export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/closed_runs/six_read.py
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/closed_runs/six_plot.py
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/closed_runs/six_page.py
(cd evidence/visual/tunnel193_six &amp;&amp; sha256sum -c SHA256SUMS)</pre>
<footer><a href="../index.html#paths">← 回到隧道专题</a><nav><a href="README.md">完整复算说明（Markdown）</a><a href="SHA256SUMS">文件散列</a></nav></footer>
</main></body></html>'''
(out / 'guide.html').write_text(page+'\n', encoding='utf-8')
