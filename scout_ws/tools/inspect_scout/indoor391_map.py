#!/usr/bin/env python3
"""Offline read-only audit of the two distinct Indoor 39 s archives, no ROS or planning.

Run from scout_ws with OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/indoor391_map.py. audit() returns a report without writing.
An absent GridMap permanently interrupts the auditable union, even when nav has a count.
"""
from collections import Counter, defaultdict
from hashlib import sha256
from math import cos, dist, fsum, hypot, remainder, sin, tau
from pathlib import Path
from zipfile import ZipFile
import json

import numpy as np

from garage_hits import CDR, check, digest
from ingress_wire import CDR as TextCDR, decode

WS = Path(__file__).resolve().parents[2]
ROOT = Path('/mnt/data/scout_research_20261219/sim77')
OUT = WS/'evidence/visual/indoor391_map.json'
N, TICK, S = 391, 100_000_000, .04
CAPTURE_SHA = {
    'tare39_01': '42b351757639e931add4a0b27d569c615acae7d10e98cce1df3b216d9caf99de',
    'scout39_01': 'ab2fd6f4dfa963a9c77ffbd67e705bd93a3558f8aab9bc746ec97544861dea81',
}
KEYS = ['h','ph','me','v','ob','hard','fresh','expired'] + [f's{i}' for i in range(8)]
TOPICS = ['odom','ht','navigation_status','path','actions','execution_status']


def read(p): return json.loads(p.read_bytes())
def rows(p): return list(map(json.loads, p.read_bytes().splitlines()))
def area(n): return n*16/10000
def sha(b): return sha256(b).hexdigest()
def near(p, q):
    return dist(p[:2],q[:2]) < 1e-9 and abs(remainder(p[2]-q[2],tau)) < 1e-9


def grid(raw, ns, summary, seen, pose):
    """Decode all local layers and accumulate only background-independent measured cells."""
    c = CDR(raw, ns)
    res, lx, ly, cx, cy, cz, qx, qy, qz, qw = [c.number('d') for _ in range(10)]
    check((res,lx,ly,cz,qx,qy,qz,qw)==(S,S*241,S*241,0.,0.,0.,0.,1.)
          and [cx,cy,cz]==summary['center'] and summary['resolution']==S
          and all(abs(x-round(x/S)*S)<1e-9 and abs(x-u)<S/2+1e-9
                  for x,u in zip((cx,cy),pose)), f'grid geometry {ns}')
    keys = [c.string() for _ in range(c.number('I'))]
    basic = [c.string() for _ in range(c.number('I'))]
    check(keys==KEYS==summary['layers'] and basic==['h'] and c.number('I')==len(keys), 'grid layout')
    layers = {}
    for key in keys:
        dims = [(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
        check(dims==[('column_index',241,241**2),('row_index',241,241)]
              and c.number('I')==0 and c.number('I')==241**2, f'grid extent {ns}')
        layers[key] = np.frombuffer(c.take(241**2*4),dtype='<f4').reshape(241,241).T
    check(c.number('H')==c.number('H')==0 and c.at==len(c.data), 'grid buffer')
    masks = KEYS[1:8]
    check(all(np.all((layers[k]==0)|(layers[k]==1)) for k in masks), 'mask domain')
    counts = {k:int(layers[k].sum()) for k in masks}
    scores = np.stack([layers[k] for k in KEYS[8:]])
    scored = (layers['me']==1)&(layers['ph']==1)&(layers['v']==1)&(layers['ob']==0)
    check(np.array_equal(np.isfinite(scores).all(axis=0), scored)
          and np.all(np.isnan(scores[:,~scored])) and np.all((scores[:,scored]>=0)&(scores[:,scored]<=1)),
          f'eight-score domain {ns}')
    counts['all_eight_valid'] = int(scored.sum())
    counts['direction_varies'] = int((np.ptp(scores[:,scored],axis=0)>0).sum())
    check(all(summary[k]==n for k,n in counts.items() if k in summary), f'grid summary {ns}')
    if seen is not None:
        i,j = np.nonzero(layers['me'])
        x,y = round(cx/S)+120-i, round(cy/S)+120-j
        # Disjoint 32-bit low/high halves, including negative world-cell indices.
        seen.update(((x.astype(np.int64)<<32)+(y.astype(np.int64)&0xffffffff)).tolist())
    return dict(center_m=[cx,cy],sha256=sha(raw),**counts)


def read_wire(raw, topic, ns):
    if topic in ('navigation_status','execution_status','actions'):
        r = TextCDR(raw)
        text = r.string()
        r.finish()
        obj = json.loads(text)
        check(obj['stamp_ns']==ns,'status stamp')
        return obj, text
    if topic=='path' and len(raw)==24:
        r = TextCDR(raw)
        r.header(ns)
        check(r.unpack('I')==(0,), 'empty path')
        r.finish()
        return [], None
    return decode(raw,topic,ns), None


def source_files(p, sealed):
    names = ['capture.json','result.json','released.json','sweep.json','audit.jsonl','cmd.json','build.json',
             'feedback/trajectory.jsonl','feedback/published_feedback.jsonl','feedback/terminal.json',
             'feedback/gazebo_mesh.f64','wire.json','wire.zip','rejection_cdr.json','rejection_cdr.zip']
    if sealed:
        names += ['feedback/seal.json','feedback/closed.json','bridge/evidence/tare/tare39_01/receipts.jsonl']
    return {name:digest(p/name) for name in names}


def inventory(p, cap, hashes):
    records = defaultdict(lambda:defaultdict(list))
    order, sizes, by_topic = [], [], Counter()
    for base in ('rejection_cdr','wire'):
        key = base+'.zip'
        index = read(p/(base+'.json'))
        check(hashes[key]==index['sha256']==cap['files'][key] and
              hashes[base+'.json']==cap['files'][base+'.json'] and
              index['compressed_bytes']==(p/key).stat().st_size and
              all(index[k]==cap[k] for k in ('complete','ready','counts','continuous_pairs','paired_frames',
                                               'written','received','missing_ns','expected_count','tick_ns')), key)
        if base=='wire':
            packets=index['messages']
        else:
            packets=[]
            for ns, pair in index['frames'].items():
                for topic, obj in pair.items():
                    check(str(obj['stamp_ns'])==ns and obj['topic']==topic, 'HT/odom index')
                    packets.append(obj)
        with ZipFile(p/key) as z:
            check(len(z.namelist())==len(packets)==len({a['name'] for a in packets})
                  and set(z.namelist())=={a['name'] for a in packets}, 'packet inventory')
        for a in packets:
            v,r = divmod(a['stamp_ns'], TICK)
            topic = a['topic'].removeprefix('/scout/')
            check(not r and 1<=v<=N and topic in TOPICS and (base=='wire')==(topic not in ('ht','odom')),
                  'packet source')
            records[v][topic].append((key,a))
            order.append(a['seq'])
            sizes.append(a['bytes'])
            by_topic[a['topic']] += 1
    check(cap['expected_count']==N and cap['tick_ns']==TICK and by_topic==cap['counts'] and
          cap['received']==cap['written']==len(order) and sorted(order)==list(range(1,len(order)+1))
          and sum(sizes)==cap['raw_bytes'], 'packet ledger')
    missing = {t:[v for v in range(1,N+1) if not records[v][t]] for t in TOPICS}
    check(cap['missing_ns']=={'/scout/'+k:[v*TICK for v in vals] for k,vals in missing.items()}, 'gaps')
    return records, missing


def audit_run(name):
    p = ROOT/name
    sealed = name=='tare39_01'
    hashes = source_files(p,sealed)
    check(hashes['capture.json']==CAPTURE_SHA[name], 'unexpected capture')
    cap, result, release, sweep = [read(p/k) for k in ('capture.json','result.json','released.json','sweep.json')]
    check(release['domain']==77 and release['GPU_use_released'] and release['owned_simulations_running']==0,
          'process release')
    records, missing = inventory(p,cap,hashes)
    check(missing['ht']==([] if sealed else [77]) and not any(missing[t] for t in TOPICS if t!='ht') and
          cap['continuous_pairs']==(N if sealed else 76) and cap['paired_frames']==N-len(missing['ht'])
          and cap['complete']==cap['ready']==result['terminal_verified']==sealed and
          result['entity_frames_at_stop']==N and result['safety_ok'] is (True if sealed else None)
          and result['reason']==('terminal_receipt_sealed' if sealed else 'incomplete'), 'frozen result')
    tr = rows(p/'feedback/trajectory.jsonl')
    fb = rows(p/'feedback/published_feedback.jsonl')
    terminal = read(p/'feedback/terminal.json')
    check(len(tr)==N and len(fb)==785 and tr[0]['source_status'] is None and
          tr[0]['source_version'] is None and tr[0]['odom_xyyaw']==[0,0,0] and
          not tr[0]['signed_m'] and not tr[0]['turn_rad'], 'trajectory extent')
    primary = defaultdict(list)
    for line in rows(p/'audit.jsonl'):
        topic = line['topic']
        if topic in ('odom','points','ht','path','navigation_status','execution_status'):
            primary[topic].append(line.get('result',line))
    check(primary['execution_status']==fb and all([r['stamp_ns'] for r in primary[k]]==
          [v*TICK for v in range(1,N+1)] for k in primary if k!='execution_status'), 'primary records')
    seen, frames, published = set(), [], []
    max_xy = max_yaw = 0.
    with ZipFile(p/'rejection_cdr.zip') as z1, ZipFile(p/'wire.zip') as z2:
        archives = {'rejection_cdr.zip':z1,'wire.zip':z2}
        for v, t in enumerate(tr,1):
            ns, pose = v*TICK, t['odom_xyyaw']
            check(t['stamp_ns']==ns and near(pose,[t['x'],t['y'],t['yaw']]) and
                  t['points']==primary['points'][v-1]['points']>0, f'entity {v}')
            grid_data, wire = None, {}
            if v in missing['ht']:
                seen=None  # Never resume an interrupted cumulative proof.
            for topic in TOPICS:
                packets=sorted(records[v][topic],key=lambda pair:pair[1]['seq'])
                if topic!='execution_status':
                    check(len(packets)==int(v not in missing[topic]), 'packet multiplicity')
                for key,a in packets:
                    raw=archives[key].read(a['name'])
                    check(len(raw)==a['bytes'] and sha(raw)==a['sha256'], 'packet hash')
                    if topic=='ht':
                        grid_data=grid(raw,ns,primary['ht'][v-1],seen,pose)
                    else:
                        obj, text=read_wire(raw,topic,ns)
                        if topic=='execution_status':
                            published.append(obj)
                            wire.setdefault(topic,[]).append(obj)
                        else:
                            wire[topic]=obj
                            if topic=='navigation_status': nav_text=text
            od, nav, path, actions, ex = [wire[k] for k in ('odom','navigation_status','path','actions','execution_status')]
            check(od['xyz']==primary['odom'][v-1]['xyz']==[t['x'],t['y'],t['z']] and
                  near(od['xyz'][:2]+[od['yaw']],pose) and near(pose,nav['measured_pose']) and
                  nav==primary['navigation_status'][v-1] and nav['map_ns']==nav['plan_ns']==ns and
                  nav['version']==v and nav['prior_cells']==17393, f'odom/nav {v}')
            check(actions=={k:nav[k] for k in ('stamp_ns','plan_ns','version','ok','word')} and
                  len(path)==nav['path_poses']==primary['path'][v-1]['poses']==len(nav['word'])+int(nav['ok']),
                  f'actions/path {v}')
            if path:
                q=primary['path'][v-1]
                length=fsum(dist(x[:2],y[:2]) for x,y in zip(path,path[1:]))
                check(near(path[0][:2]+[path[0][3]],pose) and path[0][:3]==q['start'] and path[-1][:3]==q['end']
                      and abs(remainder(path[-1][3]-q['end_yaw'],tau))<1e-9 and
                      abs(length-q['length_xy_m'])<1e-9 and abs(length-nav['path_m'])<=.0000051, f'path {v}')
            check(all(near(f['entity_xyyaw'],pose) and f['sync_nav'] and f['scene']=='indoor' for f in ex)
                  and ex[0]['state']==t['state'] and ex[0]['reason']==t['reason']
                  and ex[0]['nav_ack_ns']==t['nav_ack_ns'] and ex[0]['path_stamp_ns']==t['source_plan_ns']
                  and ex[0].get('source_version')==t['source_version'], f'feedback {v}')
            ack=tr[v] if v<N else terminal
            check(ack['source_status']==nav and ack['source_version']==v and
                  ack['nav_ack_ns']==ack['source_plan_ns']==ns, f'source receipt {v}')
            if v<N:
                check(len(ex)>=2 and ex[1]['path_stamp_ns']==ns and
                      (nav['ok'] or not (ack['signed_m'] or ack['turn_rad'])), f'control receipt {v}')
            else:
                check(len(ex)==1 and terminal['source_status_raw']==nav_text and
                      terminal['source_status_sha256']==sha(nav_text.encode()), 'terminal CDR')
            d, w = t['signed_m'], t['turn_rad']
            if v>1:
                x,y,yaw = tr[v-2]['odom_xyyaw']
                max_xy=max(max_xy,dist(pose[:2],[x+d*cos(yaw),y+d*sin(yaw)]))
                max_yaw=max(max_yaw,abs(remainder(pose[2]-yaw-w,tau)))
                check(abs(d)<=.06+1e-9 and abs(w)<=.12+1e-9 and not(d and w) and
                      max_xy<1e-9 and max_yaw<1e-9, f'motion {v}')
            nc=nav['measured_cells']
            check(area(nc)==nav['measured_m2'] and (not frames or nc>=frames[-1]['nav_measured_cells'])
                  and (seen is None or len(seen)==nc), f'world union {v}')
            for prefix in ('executed','swept'):
                check(nav[prefix+'_support_cells']==nav[prefix+'_prior_cells']+nav[prefix+'_measured_cells']
                      and not any(nav[prefix+'_'+k+'_cells'] for k in ('hard','unsupported','expired_prior')),
                      f'support receipt {v}')
            frames.append(dict(v=v,t_s=(v-1)/10,stamp_ns=ns,pose=pose,signed_m=d,turn_rad=w,
                               state=t['state'],source_version=t['source_version'],nav_status=nav['status'],
                               nav_ok=nav['ok'],path_poses=len(path),execution_reports=len(ex),
                               executed_prior_cells=nav['executed_prior_cells'],
                               executed_measured_cells=nav['executed_measured_cells'],
                               nav_measured_cells=nc,nav_measured_m2=nav['measured_m2'],
                               local_measured_m2=area(grid_data['me']) if grid_data else None,
                               union_cells=len(seen) if seen is not None else None,
                               union_m2=area(len(seen)) if seen is not None else None,ht=grid_data))
    check(published==fb, 'published vs raw feedback')
    length=fsum(dist(a['pose'][:2],b['pose'][:2]) for a,b in zip(frames,frames[1:]))
    absolute_turn=fsum(abs(f['turn_rad']) for f in frames)
    check(sweep['trajectory_sha256']==terminal['trajectory_sha256']==hashes['feedback/trajectory.jsonl']
          and sweep['mesh_sha256']==hashes['feedback/gazebo_mesh.f64'] and sweep['poses']==N
          and sweep['checked_stamp_range_ns']==[TICK,N*TICK] and sweep['ok']
          and abs(length-sweep['distance_m'])<1e-9 and abs(absolute_turn-sweep['absolute_turn_rad'])<1e-9
          and abs(length-fsum(abs(f['signed_m']) for f in frames))<1e-9, 'archived sweep')
    check(terminal['locked'] and not terminal['motion_issued'] and terminal['stamp_ns']==N*TICK and
          terminal['frames']==terminal['published_steps']==N and terminal['intervals']==N-1 and
          terminal['path_poses']==len(path) and near(terminal['entity_xyyaw'],pose) and
          near(terminal['odom_xyyaw'],pose) and
          terminal['published_feedback_sha256']==hashes['feedback/published_feedback.jsonl'], 'terminal record')
    motion = dict(observations=N,intervals=N-1,elapsed_s=(tr[-1]['stamp_ns']-tr[0]['stamp_ns'])/1e9,
                  path_m=length,reverse_m=fsum(-f['signed_m'] for f in frames if f['signed_m']<0),
                  rotation_rad=absolute_turn,translations=sum(bool(f['signed_m']) for f in frames),
                  pivots=sum(bool(f['turn_rad']) for f in frames),
                  stationary=sum(not (f['signed_m'] or f['turn_rad']) for f in frames[1:]),
                  last_translation_readback_v=max(f['v'] for f in frames if f['signed_m']),
                  max_xy_error_m=max_xy,max_yaw_error_rad=max_yaw)
    if sealed:
        seal, closed = read(p/'feedback/seal.json'), read(p/'feedback/closed.json')
        check(closed['locked'] and closed['seal_sha256']==hashes['feedback/seal.json'] and
              closed['stamp_ns']==N*TICK and closed['published_steps']==N and seal['complete'] and
              closed['session']==seal['session']==terminal['session'] and
              seal['files']==cap['files']==seal['archive']['files'] and
              seal['archive']['counts']==cap['counts'] and seal['archive']['complete'] and
              seal['trajectory_sha256']==hashes['feedback/trajectory.jsonl'] and
              seal['feedback_sha256']==hashes['feedback/published_feedback.jsonl'] and
              seal['terminal_sha256']==hashes['feedback/terminal.json'] and
              seal['journal_sha256']==hashes['bridge/evidence/tare/tare39_01/receipts.jsonl'] and
              all(seal['controller'][k]==motion[k] for k in ('intervals','translations','pivots','stationary')),
              'seal closure')
    else:
        check(not any((p/'feedback'/k).exists() for k in ('closed.json','seal.json')), 'unexpected closure')
    check(source_files(p,sealed)==hashes,'archive changed during audit')
    last_new=max(b['v'] for a,b in zip(frames,frames[1:]) if b['union_cells'] is not None
                 and b['union_cells']>a['union_cells']) if sealed else None
    return dict(source=str(p),sources=hashes,motion=motion,frames=frames,
                archive=dict(sealed=sealed,result=result,counts=cap['counts'],cdr_checked=cap['received'],
                             primary_ht_summaries=len(primary['ht']),missing_ht_v=missing['ht'],
                             continuous_ht=cap['continuous_pairs'],paired_frames=cap['paired_frames'],
                             union_proved_through_v=cap['continuous_pairs'],last_union_growth_v=last_new,
                             release=release,archived_sweep_ok=sweep['ok']),
                terminal=dict(v=N,locked=terminal['locked'],stamp_ns=terminal['stamp_ns'],
                              source_version=terminal['source_version'],path_poses=len(path),
                              motion_issued=terminal['motion_issued'],pose=pose,verified=result['terminal_verified']))


def audit():
    return dict(scope=['Indoor 闭环仿真的两份独立过程诊断。Scout 原始 HT 不完整且未封存，正式配对失败。',
                       't_s 从首个实体回读起算。signed_m 与 turn_rad 是上一帧到本帧的实际动作，v1 为初始化。',
                       'local_measured_m2 只计当帧 241 × 241 窗口内 me=1。union_m2 按世界坐标去重，每格 0.0016 m²，不加先验。',
                       'nav_measured_m2 来自同戳导航 CDR 的原始累计读数。Scout 缺 v77 原始 HT，摘要无法恢复格位，v77 起不再给出独立并集。',
                       '末帧仅签收，未据末帧再执行。扫体仅核对归档结果、轨迹和网格摘要，未重跑几何仿真。'],
                runs={name:audit_run(name) for name in CAPTURE_SHA})


if __name__=='__main__':
    report=audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(OUT,digest(OUT))
    for arm,r in report['runs'].items():
        print(arm,r['motion'],r['archive']['union_proved_through_v'],r['archive']['last_union_growth_v'])
