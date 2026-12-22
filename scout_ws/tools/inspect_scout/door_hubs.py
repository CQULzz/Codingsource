"""Audit published door-navigation endpoints. No planner, ROS, GPU or geometry input.

From scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/door_hubs.py
audit() returns a JSON-compatible dict without writing. Only __main__ exports it.
"""
from collections import Counter
from hashlib import sha256
from math import dist, hypot, pi, remainder
from pathlib import Path
import json
import tarfile
from zipfile import ZipFile

import numpy as np
from garage_hits import CDR, check, digest

WS = Path(__file__).resolve().parents[2]
SIM = WS / 'evidence/sim'
OUT = WS / 'evidence/visual/door_hubs.json'
S = .04
TICK = 100_000_000
CLEARANCE = hypot(.485, .370) + S / 2**.5 + .100001


def same_pose(x, y):
    return dist(x[:2], y[:2]) < 1e-6 and abs(remainder(x[2]-y[2], 2*pi)) < 1e-6


def pose(q):
    return [q[k] for k in ('x', 'y', 'yaw')]


def grid(archive, meta, ht):
    """Decode a single audited CDR grid without copying its numeric buffers."""
    ns = ht['stamp_ns']
    record = meta['frames'][str(ns)]['/scout/ht']
    data = archive.read(record['name'])
    check(len(data)==record['bytes'] and sha256(data).hexdigest()==record['sha256'], 'bad HT SHA')
    c = CDR(data, ns)
    res, lx, ly, x, y, z, qx, qy, qz, qw = [c.number('d') for _ in range(10)]
    check((res,lx,ly,qx,qy,qz,qw)==(S,S*241,S*241,0.,0.,0.,1.) and
          [x,y,z]==ht['center'], 'CDR map geometry')
    keys = [c.string() for _ in range(c.number('I'))]
    basic = [c.string() for _ in range(c.number('I'))]
    check(keys==ht['layers'] and basic==['h'] and c.number('I')==len(keys), 'layer metadata')
    a = {}
    for key in keys:
        dims = [(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
        check(dims==[('column_index',241,241**2),('row_index',241,241)] and
              c.number('I')==0 and c.number('I')==241**2, 'CDR layer layout')
        a[key] = np.frombuffer(c.take(241**2*4),dtype='<f4').reshape(241,241).T
    check(c.number('H')==c.number('H')==0 and c.at==len(c.data), 'circular buffer/bad trailer')
    flags = ('me','v','ph','ob','hard','fresh','expired')
    for key in flags:
        check(np.all((a[key]==0)|(a[key]==1)), 'nonbinary flag')
        if key in ht:
            check(int(a[key].sum())==ht[key], 'CDR flag count')
    valid = (a['me']==1)&(a['v']==1)&(a['ph']==1)&(a['ob']==0)
    check(int(valid.sum())==ht['all_eight_valid'], 'HT summary')
    return a,valid,flags,record


def endpoint_cell(archive, meta, ht, xy):
    """Read a published point from its own map only, preserving unknown class."""
    a,valid,flags,record = grid(archive,meta,ht)
    i,j = [120+round(t/S)-k for t,k in zip(ht['center'][:2],xy)]
    check(0<=i<=240 and 0<=j<=240, 'published endpoint outside current HT window')
    scores = [float(a['s'+str(k)][i,j]) for k in range(8)] if valid[i,j] else None
    check(scores is None or all(0<=v<=1 for v in scores), 'score outside range')
    return dict(ht_sha256=record['sha256'], native_ij=[i,j], valid_s0_s7=scores,
                **{k:bool(a[k][i,j]) for k in flags})


def frozen_sources(folder):
    manifest = json.loads((folder/'sources.json').read_text())
    with tarfile.open(folder/'navigation_src.tar.gz','r:gz') as src:
        names = ('engine','roadmap','lattice','detour','storage','messages','terrain','node')
        roots = {k:f'src/scout_navigation/scout_navigation/{k}.py' for k in names}
        payload = {k:src.extractfile(v).read() for k,v in roots.items()}
    for k,v in roots.items():
        check(sha256(payload[k]).hexdigest()==manifest[v], 'source hash '+k)
    # Do not run archived source. Verify the site provenance and historical distance rule.
    expected = {
        'lattice':['S=.04; A=.485; B=.37'],
        'engine':['sites = g.sites if source == "measured_hub" else g.bootstrap_sites()',
                  'world(leg["end"]), "observation_detour"', 'address = (*quantize(measured), int(gear))'],
        'roadmap':['hypot(T.A, T.B)+T.S/2**.5+.100001', 'for x, y in self.m.visited'],
        'terrain':['self.visited.update(q[:2] for q in visits + [root])'],
        'messages':['unseen if xy in g.unvisited else hubs'],
        'detour':['in graph.sites.values()', '["undriven"]', 'untouched_centre=True'],
        'storage':['tile["direct"] & ~visited[address]']}
    for k,features in expected.items():
        check(all(s in payload[k].decode() for s in features),'review changed rule '+k)
    return {k:manifest[v] for k,v in roots.items()}


def run(label):
    folder = SIM/f'indoor_door_{label}01'
    def read(name):
        return json.loads((folder/name).read_text())
    history = read('history.json')
    for key,h in history['sha256'].items():
        check(digest(folder/key)==h, f'{label}: source integrity {key}')
    meta = read('rejection_cdr.json')
    check(history['sha256']['rejection_cdr.zip']==meta['sha256'],'archive binding')
    traj = list(map(json.loads,(folder/'trajectory.jsonl').open()))
    check(all(t['stamp_ns']==(ix+1)*TICK for ix,t in enumerate(traj)),'entity timeline')
    streams = {key:{} for key in ('navigation_status','global_path','path','ht','odom')}
    for event in map(json.loads,(folder/'audit.jsonl').open()):
        if event['topic']=='roadmap':
            check(all(set(m)<= {'ns','type','points'} and type(m['points']) is int
                      for m in event['markers']), 'marker coordinates now available, review')
        if event['topic'] not in streams:
            continue
        s = streams[event['topic']]
        row = event.get('result',event)
        check(row['stamp_ns'] not in s,'duplicate topic timestamp')
        s[row['stamp_ns']] = row
    nav = streams['navigation_status']
    check(list(nav)==sorted(nav) and len(nav)==history['reports'],'nav order')
    new = [q for q in nav.values() if q['ok'] and not q['revalidated']]
    rejected = [q for q in nav.values() if not q['ok']]
    check(all(q['status']=='verified_prefix' and q['intermediate'] for q in new),'prefix semantics')
    check(all(r['path_poses']==0 and not r['word'] for r in rejected),'stale path')
    check(all(n['stamp_ns']==n['map_ns']==n['plan_ns'] and
              same_pose(n['measured_pose'],pose(traj[n['stamp_ns']//TICK-1]))
              for n in nav.values()),'position or timestamp mismatch')
    check(all(n['prior_cells']==17393 for n in nav.values()),'prior size changed')
    check(all(n['swept_prior_cells']+n['swept_measured_cells']==n['swept_support_cells']
              for n in nav.values()), 'planned support accounting')
    # Bind motion to the preceding issued word, never a later plan.
    missing=[]
    for a,b in zip(traj,traj[1:]):
        check(abs(abs(b['signed_m'])-dist(pose(a)[:2],pose(b)[:2]))<1e-6 and
              abs(remainder(a['yaw']+b['turn_rad']-b['yaw'],2*pi))<1e-6,'step geometry')
        if not (b['turn_rad'] or b['signed_m']):
            continue
        n=nav.get(a['stamp_ns'])
        if not n:
            missing.append(b['stamp_ns'])
            continue
        cmd = ('F' if b['signed_m']>0 else 'R' if b['signed_m']<0 else
               '+' if b['turn_rad']>0 else '-')
        check(n['ok'] and n['word'].startswith(cmd) and n['version']==b['source_version']
              and b['nav_ack_ns']==b['source_plan_ns']==n['stamp_ns'], 'step/plan mismatch')
    check(missing==history['motion_without_matching_approval_ns'],'approval gap mismatch')
    legs=[]
    with ZipFile(folder/'rejection_cdr.zip') as archive:
        for j,n in enumerate(new):
            ns=n['stamp_ns']
            end=n['planned_end']
            check(end==n['intermediate_target'] and n['version']==ns//TICK, 'prefix timestamp')
            for topic in ('path','global_path'):
                wire=streams[topic][ns]
                check(same_pose(end,[*wire['end'][:2],wire['end_yaw']]), 'published endpoint mismatch')
            check(streams['global_path'][ns]['poses']==2, 'unrecorded interior waypoints')
            xy=[round(v/S) for v in end[:2]]
            check(dist(end[:2],[v*S for v in xy])<1e-8,'not cell center')
            cell=endpoint_cell(archive,meta,streams['ht'][ns],xy)
            preceding=[r['measured_pose'] for t,r in nav.items() if t<=ns]
            check(len(preceding)==ns//TICK,'missing prior poses')
            near=min(dist(xy,[round(v/S) for v in q[:2]])*S for q in preceding)
            hub=n['prefix_source'] in ('measured_hub','observation_detour')
            if hub:
                check(cell['me'] and not cell['ob'] and n['sites']>0,'no measured endpoint')
                if near>CLEARANCE:
                    check(n['unvisited_sites']>0,'unvisited summary')
            proof=n.get('detour_proof')
            if proof:
                check(proof['version']==n['version'] and proof['end'][:2]==xy and
                      proof['untouched_centre'],'detour witness')
            until=new[j+1]['stamp_ns'] if j+1<len(new) else traj[-1]['stamp_ns']
            steps=[q for q in traj if ns<q['stamp_ns']<=until]
            matched=next((q['stamp_ns'] for q in steps if same_pose(pose(q),end)),None)
            row={k:n[k] for k in ('stamp_ns','prefix_source','planned_end','measured_pose','sites',
                 'unvisited_sites','passage_sites','word','path_m','prior_checks','prior_gates',
                 'scored_gates','swept_prior_cells','swept_measured_cells','swept_prior_only_m2')}
            row.update(frame=n['version'],grid_xy=xy,is_roadmap_hub=hub,min_history_m=near,
                       roadmap_unvisited=near>CLEARANCE if hub else None,
                       detour_proof=proof,entity_match_ns=matched,executed_until_ns=until,
                       executed_reverse_m=sum(max(0.,-v['signed_m']) for v in steps),
                       executed_forward_m=sum(max(0.,v['signed_m']) for v in steps),
                       motion_missing_approval_ns=[t for t in missing if ns<t<=until],**cell)
            legs.append(row)
    return dict(run=folder.name,inputs=history['sha256'],legs=legs,
                status_counts=dict(Counter(q['status'] for q in nav.values())),
                navigation_reports=len(nav),entity_samples=len(traj),
                entity_reached_ns=[q['stamp_ns'] for q in traj if q['state']=='reached'],
                last_entity=pose(traj[-1]),last_entity_ns=traj[-1]['stamp_ns'],
                missing_navigation_ns=history['unacknowledged_entity_ns'],
                motion_missing_approval_ns=missing,missing_cdr_for_nav_ns=history['missing_observation_for_report_ns'],
                rejected_frames=[n['version'] for n in rejected],
                last_prior_execution_ns=max((t for t,n in nav.items() if n['executed_prior_cells']),default=None),
                observed_execution_prior_samples=sum(n['executed_prior_cells']>0 for n in nav.values()),
                max_passage_sites=max(n['passage_sites'] for n in nav.values()),
                final_goal=read('result.json')['goal_xyyaw'],termination=read('result.json')['reason'],
                any_final_goal_confirmation=any(n['at_final_goal'] for n in nav.values()))


def audit():
    return dict(detour_sources=frozen_sources(SIM/'indoor_door_detour01'),
                resolution_m=S, roadmap_unvisited_distance_m=CLEARANCE,
                scope='Only published prefix endpoints, checked against two Path topics and same-stamp HT. '
                'No full Marker coordinates or nearest-roadmap-site claim. Unvisited uses the frozen '
                'roadmap distance rule on the quantized navigation pose prefix. A pose match is not a '
                'reached status. Detour extensions and returns are planning witnesses only.',
                baseline=run('baseline'),detour=run('detour'))


if __name__=='__main__':
    result=audit()
    OUT.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(OUT)
