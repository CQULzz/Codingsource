"""Verify closed RViz 02/03 and goal 07/08 records. Build an offline gallery.
No display, middleware, execution, browser or network. Images are byte copies.
"""
import hashlib
import json
import math
import struct
from html.parser import HTMLParser
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
REPLAY = ROOT / 'evidence/replay'
OUTPUT = ROOT / 'evidence/visual/rviz_03'
BASE = Path('/mnt/data/scout_research_20261219')
PINS = {
    'private_overview_release_02/diagnosis_01/findings_02.json': 'd5956f3e271b4cc95bddfb86e5b76bb6eaac3f996330d48be2d2ddbca868f4de',
    'private_overview_release_03/audit_01.json': 'f64b68d22dad11abebb2de08b2921785d02e4e84a70d3d7a2a03ef2dc7a5ce8c',
    'private_overview_release_03/overview03_release_01.json': '214c4dbe9fd8e75aa5bd2947f94cc73771d5bbf25affded0f2f7952619d41291',
    'private_overview_release_03/review_01/summary_01.json': '6c0beca25c2c6134f9fdf16a5f6868df7b98ca7cdc6b4dbbdd49b1ea167c0a63',
    'private_release_07/timeout_01/exit_01.json': 'be114424b5d58e3a8990a06b1e2d8bdec9a9b7153d18cd56c6516fd8dd7848a6',
    'private_release_08/goal08_release_01.json': '4d19efd3c3b9e8fb351a11a63e765fe0dde0bc1250b91fbc411a178cfcc27c1b',
    'private_release_08/review_01/summary_01.json': '564908ecc82ec8c840bfad68c4dd00a7493eab144f9982287df5c41903baf255',
}
SCENES = [
    ('indoor_v301', '室内 · 返航开始', '距家 10.38 m，计划长 11.00 m，首动作倒车。上一拍实走向前 4 cm。', 264),
    ('indoor_v380', '室内 · 新路径为空', '本帧撤销两条边，距家 8.67 m。跟踪回执对应上一拍，粉红撤销边不能循迹。', 0),
    ('tunnel_v301', '隧道 · 返航开始', '距家 7.61 m，计划长 8.16 m，首动作前进。上一拍实走倒车 4 cm。', 193),
    ('tunnel_v515', '隧道 · 初姿已确认', '距家 0 m，最后一拍静止。此处仅余一个姿态，没有待行长路线。', 1),
]
def sha(b):
    return hashlib.sha256(b).hexdigest()
def read(p, expected):
    b=p.read_bytes()
    assert sha(b)==expected, p
    return json.loads(b)
def verify():
    old,audit,release,review,timeout,takeover,goal=[read(REPLAY/k,h) for k,h in PINS.items()]
    a,b,c,d=[BASE/('review02_private_'+n) for n in ('overview_02','overview_03','goal_07','goal_08')]
    images={}; sources={}
    def image(name,src,expected):
        raw=src.read_bytes()
        assert name not in images and sha(raw)==expected and raw[:8]==b'\x89PNG\r\n\x1a\n'
        assert struct.unpack_from('>II',raw,16)==(1310,860)
        images[name]=raw;sources[name]={'source':str(src),'sha256':expected}
    assert not old['passed'] and len(old['verified_exited'])==10 and old['attempts']==65
    assert old['not_run']==['full_'+s[0] for s in SCENES[1:]]
    failed=old['pages']['full_indoor_v301']
    assert not failed['passed_individually'] and failed['final_png'] is None and failed['attempts']==45
    assert len(failed['path_equals_track'])==38 and failed['last_projection']['trajectory']['measured']==0
    image('failed02.png',a/'attempts/full_indoor_v301/045.png',failed['last_attempt_png'])
    config='full/scout_bringup/rviz/scout.rviz'
    left=(a/config).read_bytes();right=(b/config).read_bytes()
    assert left!=right and left.replace(b'Line Width: 0.04\n    Color: 193; 138; 255',
                                        b'Line Width: 0.13\n    Color: 193; 138; 255')==right
    rel,=release['releases']
    assert rel['verified_free'] and len(set(rel['pids']))==9 and len(audit)==4
    assert review['raw_pairs']==48 and review['display_and_tf_pairs_except_panel']==52
    for name,_,_,poses in SCENES:
        k='full_'+name;ck='compact_'+name
        r=read(b/(k+'.json'),review['manifest'][k+'.json'])
        s=read(a/(ck+'.json'),old['manifest'][ck+'.json'])
        assert r['original']==s['original']==review['pages'][k]['raw'] and len(r['original'])==12
        assert r['v']==s['v']==int(name.split('_v')[1]) and r['scene']==s['scene']==name.split('_')[0]
        assert r['stamp_ns']==s['stamp_ns']==r['v']*100000000 and r['path_poses']==s['path_poses']==poses
        assert r['trajectory_poses']==s['trajectory_poses']==r['v']
        assert [q for q,h in r['wires'].items() if s['wires'][q]!=h]==['coverage_display']
        assert r['png']==audit[k]['png']==rel['details']['captures'][k]
        assert audit[k]['metrics']['ok'] and all(audit[k]['metrics']['gates'].values())
        assert r['accepted']==[r['attempts']-1,r['attempts']] and old['pages'][ck]['passed_individually']
        pair=[]
        for j in r['accepted']:
            file=f'attempts/{k}/{j:03}.json'
            v=read(b/file,review['manifest'][file])
            assert v['metrics']['ok'] and v['metrics']['screen']==r['viewport']
            assert v['png']==sha((b/file).with_suffix('.png').read_bytes())
            pair.append(v)
        assert pair[1]['monotonic_ns']-pair[0]['monotonic_ns']>=700000000
        assert pair[1]['png']==r['png'] and s['png']==old['pages'][ck]['png']
        image(k+'.png',b/(k+'.png'),r['png'])
        image(ck+'.png',a/(ck+'.png'),s['png'])
    assert audit['full_indoor_v301']['metrics']['projections']['trajectory']==dict(measured=38,samples=38,fraction=1.)
    assert timeout['timed_out'] and not timeout['input_sent'] and not timeout['recomputed'] and timeout['verified_free']
    image('timeout07.png',c/'before.png',timeout['initial_png'])
    rel,=takeover['releases'];r=rel['details']['result']
    assert rel['verified_free'] and len(set(rel['pids']))==8 and r['same_trajectory'] and r['publisher']=='scout_goal_rviz'
    assert r['revision']==1 and not r['route_ok'] and r['poses']==0 and r['status']=='unsafe_egress'
    msg=(d/'goal.cdr').read_bytes()
    assert sha(msg)==r['source_sha']==goal['manifest']['goal.cdr'] and msg[:4]==b'\x00\x01\x00\x00'
    sec,ns,n=struct.unpack_from('<iII',msg,4)
    assert n==4 and msg[16:20]==b'map\x00' and sec*10**9+ns==r['request_ns']!=r['map_ns']
    x,y,z,rx,ry,rz,rw=struct.unpack_from('<7d',msg,20)
    assert z==rx==ry==0 and math.dist([x,y,2*math.atan2(rz,rw)],r['goal'])<1e-12
    statuses=[]
    for side,h in zip(('before','after'),rel['details']['images'],strict=True):
        q=read(d/(side+'.json'),goal['manifest'][side+'.json'])
        assert q['image']==h and q['status']['version']==r['version']==41
        assert q['status']['map_ns']==r['map_ns']==timeout['original_ns']
        image('goal08_'+side+'.png',d/(side+'.png'),h)
        statuses.append(q['status'])
    before,after=statuses
    assert before['measured_pose']==after['measured_pose'] and before['ok'] and before['path_poses']==19
    assert before['target']==r['prior'] and after['target']==r['goal'] and after['status']==r['status'] and not after['path_poses']
    return images,dict(sources=sources,inputs=PINS,raw_pairs=48,old_follow_passed=False,follow03_passed=4,
                       review_only=True,goal08=dict(version=41,map_ns=r['map_ns'],request_ns=r['request_ns'],
                       before=r['prior'],after=r['goal'],poses=[19,0],status=r['status'],motion_issued=False))
STYLES="""
*{box-sizing:border-box}body{margin:0;background:#f7faf9;color:#15344a;font:16px/1.7 "Noto Sans CJK SC","Microsoft YaHei",sans-serif}
main{width:min(94%,1480px);margin:auto}header,nav,footer{display:flex;gap:10px 22px;align-items:center;flex-wrap:wrap}
header,footer{justify-content:space-between;padding:19px 0;border-bottom:1px solid #c0d3d2}
h1,h2,p,figure{margin:0}h1{font-size:clamp(26px,3vw,39px);line-height:1.35;margin:24px 0 10px}
h2{font-size:clamp(21px,2vw,27px);line-height:1.5}section{padding:25px 0;border-top:1px solid #bed1d2}
p{max-width:85ch;margin:5px 0;color:#3e596b}a{color:#04695e;text-decoration-thickness:1px;text-underline-offset:4px}
a:focus-visible{outline:3px solid #b75414;outline-offset:3px}a:hover{color:#a53e0a}
nav{margin:20px 0;gap:9px}nav a{background:#e4f1ec;text-decoration:none;padding:7px 15px;border-radius:6px}
nav a:first-child{background:#095e55;color:white}b{color:#04695e}small{color:#4b6371}
.pair{display:grid;grid-template-columns:1fr 1fr;gap:20px;margin-top:15px}figure{min-width:0}
img{width:100%;height:auto;display:block;border:1px solid #b9cccb}figcaption{font-size:15px;margin-bottom:7px}
aside a{display:inline-block;white-space:nowrap}aside{border-left:4px solid #bd603b;padding:12px 16px;background:#f9efe8;margin-top:17px;color:#663722}
footer{border-top:1px solid #bed1d2;border-bottom:0;margin-bottom:24px}
@media(max-width:780px){.pair{grid-template-columns:1fr;gap:14px}main{width:92%}header,footer,body{font-size:15px}header{gap:4px}
section{padding:18px 0}nav a{padding:6px 10px;font-size:14px}}
"""
def screen(src,caption,first=False):
    load='eager' if first else 'lazy'
    return f'<figure><figcaption><a href="{src}">{caption} ↗</a></figcaption><a href="{src}"><img width="1310" height="860" loading="{load}" src="{src}" alt="{caption}"></a></figure>'
def page():
    parts=['''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src 'self' file:; style-src 'unsafe-inline'; base-uri 'none'">
<title>返航原图与十月换点 · Scout</title><style>'''+STYLES+'''</style></head><body><main>
<header id="top"><strong>SCOUT　/　RViz 原始画面</strong><small>离线查看　·　点击画面打开 1310 × 860 原图</small></header>
<h1>同一帧，怎么看出走过的路和返航计划？</h1>
<p><b>紫线</b>是截至当帧的真实轨迹，白线是当帧核准的计划。每组先看 03 跟车，再看 02 总览。两批显示使用同一批仿真消息，没有重新行车。</p>
<nav><a href="#indoor_v301">室内开始</a><a href="#indoor_v380">室内撤边</a><a href="#tunnel_v301">隧道开始</a><a href="#tunnel_v515">隧道回家</a><a href="#goal08">十月实录换点</a></nav>''']
    for i,(name,title,desc,poses) in enumerate(SCENES):
        v=int(name.split('_v')[1])
        parts.append(f'<section id="{name}"><h2>{title}　v{v}</h2><p>{desc}</p><small>任务 {(v-1)/10:.1f} s　·　观测头戳 {v/10:.1f} s　·　路径姿态 {poses} 个　·　历史轨迹 {v} 个姿态</small>')
        parts.append('<div class="pair">'+screen('full_'+name+'.png','03 跟车 · '+title,i==0)+screen('compact_'+name+'.png','02 总览 · '+title,i==0)+'</div>')
        if i==0:
            parts.append('<aside>02 跟车首张的 38 个轨迹采样位置都与路线重合，紫色命中 0 处。<a href="failed02.png">查看 02 失败尝试</a>。另三张跟车页当时未运行。03 单独将归档轨迹线宽从 0.04 m 调至 0.13 m，紫色命中 38 处。线宽只影响显示。</aside>')
        parts.append('</section>')
    parts.append('''<section id="goal08"><h2>十月实录 · v41 换点已接收，重算未核准路线</h2>
<p>08 在同一实录位姿和地图上用 RViz 点拖一次。自动目标 (−0.96, −5.76) m 的原计划含 19 姿。人工目标约 (−0.64, −5.60) m，终姿接入检查返回 unsafe_egress，路径为空。两条记录均没有车辆控制。</p>
<div class="pair">'''+screen('goal08_before.png','08 自动选点 · 原计划 1.10 m')+screen('goal08_after.png','08 人工接管 · 重算 1 次，0 姿')+'''</div>
<aside>此前 07 等待输入 240 秒后超时。没有换点、重算或终屏。<a href="timeout07.png">查看 07 初始画面 ↗</a>。07 与 08 各自保留。</aside></section>
<footer><a href="#top">回到顶部 ↑</a><a href="sources.json">原件与散列</a><a href="README.md">复核说明</a></footer>
</main></body></html>''')
    return '\n'.join(parts)+'\n'
class Check(HTMLParser):
    def __init__(self):
        super().__init__();self.links=[];self.ids=set();self.images=[]
    def handle_starttag(self,tag,attrs):
        a=dict(attrs)
        if 'id' in a:
            assert a['id'] not in self.ids
            self.ids.add(a['id'])
        if tag=='img':self.images.append(a['src'])
        if 'href' in a:self.links.append(a['href'])
        assert tag not in ('script','iframe','form')
def main():
    assert __debug__
    images,summary=verify()
    doc=page();parser=Check();parser.feed(doc);parser.close()
    assert len(images)==12 and len(parser.images)==10 and set(parser.images)<=images.keys()
    assert all(u in images or u in ('sources.json','README.md') or u.startswith('#') and u[1:] in parser.ids for u in parser.links)
    assert images.keys()<=set(parser.links)
    files={**images,'sources.json':(json.dumps(summary,ensure_ascii=False,indent=2)+'\n').encode(),
           'index.html':doc.encode(),'README.md':Path(__file__).with_name('RVIZ_03.md').read_bytes()}
    files['SHA256SUMS']=''.join(f'{sha(b)}  {k}\n' for k,b in sorted(files.items())).encode()
    OUTPUT.mkdir(exist_ok=True)
    for k,b in files.items():
        path=OUTPUT/k
        if path.is_file() and path.read_bytes()==b:continue
        assert not path.is_symlink()
        path.write_bytes(b)
    print(f'{len(images)} unmodified PNGs, {len(parser.links)} local links, {len(parser.ids)} anchors, {sha(files["SHA256SUMS"])}')
if __name__=='__main__':main()
