"""Check archived native exchanges, historical scan geometry, and grouped plan provenance."""
from collections import Counter
from importlib.util import module_from_spec, spec_from_file_location
import json
from math import dist
from pathlib import Path

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sim_native import DATA, ROOT, BINARIES, CONFIGS, TERRAIN
from sim_stream import DT, SimStream, goal_for, optical, digest
from waypoint_adapter import require, GROUP_TOPICS

SIM = ROOT/'evidence/sim'
CASES = ['sim_cpu02','sim_cpu82_01','sim_turn64_01','sim_reset10_01']


def legacy():
    path = SIM/'tare_wire/verify.py'
    spec = spec_from_file_location('wire_reader',path)
    wire = module_from_spec(spec)
    spec.loader.exec_module(wire)
    runs = []
    for name,scene,count in wire.RUNS:
        if not name.startswith('scout_tare_'):
            continue
        details = {}
        stream = SimStream(scene,legacy=True)
        for cb,ob,parts,ref in wire.history(wire.OLD/name/'data',count,details):
            od,points,row = stream.convert(deserialize_message(cb,PointCloud2),deserialize_message(ob,Odometry))
            require(all(row[k]==ref[k] for k in ('wire','F')) and row['cloud_sha256']==ref['sha']
                    and row['registered_sha256']==digest(points.data) and row['stamp_ns']==ref['time'],
                    'legacy conversion mismatch')
        require(stream.index==count,'incomplete legacy scan sequence')
        runs.append(dict(scene=scene,archive=name,matches=count,**details))
    return dict(reader_sha256=digest(path.read_bytes()),runs=runs)


def lines(path):
    return list(map(json.loads,path.read_text().splitlines()))


def audit(folder):
    base = DATA/folder
    keys = ['inputs.json','native.jsonl','decisions.jsonl','summary.json','exit.json','parameters.json']
    proof = {k:digest((base/k).read_bytes()) for k in keys}
    summary = json.loads((base/'summary.json').read_text())
    config = json.loads((base/'inputs.json').read_text())
    logs = lines(base/'native.jsonl')
    rows = lines(base/'decisions.jsonl')
    n = len(rows)
    require(summary['count']==n and summary['exit']['all_reaped'] and summary['exit']['codes']['native']==0,
            'incomplete CPU run')
    require(config['binaries']==BINARIES and config['config_sha256']==CONFIGS[config['scene']]
            and config['variant']=='upstream' and config['domain']==81,'wrong implementation')
    hashes, = [p['sha256_by_frame'] for p in json.loads((SIM/'tare_wire/triples.json').read_text())['records']
               if p['summary']['run']==summary['archive']]
    trajectory = lines(SIM/summary['archive']/'trajectory.jsonl')
    require(sum(e['event']=='startup_excluded' and e['index']==0 for e in logs)==1,'startup')
    require(all(a['elapsed_s']<=b['elapsed_s'] for a,b in zip(logs,logs[1:])),'out-of-order receipt')
    require([e['index'] for e in logs if e['event']=='input']==list(range(1,n+1)),'scan index')
    last = None
    scene = SimStream(config['scene'])
    start = scene.pose
    group_ms = []
    probe = summary.get('manual_reset_after_five',False)
    for i,row in enumerate(rows,1):
        events = [e for e in logs if e['index']==i]
        received = {e['event']:e for e in events}
        expected = {'input',*TERRAIN}
        if i%5==0:
            expected.update(GROUP_TOPICS)
        if probe and i==5:
            expected.update(('reset_requested','reset_excluded'))
        require(expected==received.keys() and len(events)==len(expected) and events[0]['event']=='input','wrong group')
        src = events[0]
        require(row['index']==i and row['stamp_ns']==src['stamp_ns']==i*DT and src['source_ns']==(i-1)*DT,
                'scan boundary')
        require(row['cdr_sha256']==hashes[str(i)] and row['ht_sha256']==hashes[str(i)]['/scout/ht'] and
                row['cloud_sha256']==src['cloud_sha256']==trajectory[i-1]['cloud_sha256'],'input source')
        require(dist(start,src['start_xyzyaw'])<1.e-9 and dist(optical(start),src['axis_xyz'])<1.e-9,'axis pose')
        start = src['end_xyzyaw']
        require(all(abs(received[k]['stamp_ns']-src['source_ns'])<=1 for k in TERRAIN),'terrain timing')
        p,nav = row['tare'],row['navigation']
        require(p==nav['tare'] and nav['version']==i and row['stamp_ns']==nav['stamp_ns']==nav['plan_ns']
                and not row['executed'] and nav['path_poses']==len(row['path']) and nav['ok']==bool(row['path']),
                'stale or fictional motion')
        if i%5==0:
            wp = received['way_point']['xyz']
            last = (i,wp,list(goal_for(wp,src['axis_xyz'])))
            require(p['state']=='new','unexpected held goal')
            group_ms.append(round(1000*(max(received[k]['elapsed_s'] for k in GROUP_TOPICS)-src['elapsed_s']),3))
        if last is None:
            require(not p['goal'] and not nav['ok'] and not row['path'],'unearned motion')
        else:
            require((p['source_frame'],p['sensor_xyz'],p['goal'])==last and nav['requested_goal']==p['goal']
                    and last[0]<=i<=p['valid_through']==last[0]+4,'goal lineage')
        if probe and i==5:
            require(events[-2]['event']=='reset_requested' and events[-1]['event']=='reset_excluded'
                    and dist(events[-1]['xyz'],src['axis_xyz'])<1.e-5,'unbound reset acknowledgment')
            last = None
    return dict(label=folder,inputs=n,groups=n//5,no_new_group_tail=n%5,reset_probe=probe,
                statuses=dict(Counter(r['navigation']['status'] for r in rows)),
                proposals=dict(Counter(r['tare']['state'] for r in rows)),
                last_measured_cells=rows[-1]['navigation']['measured_cells'],
                first_authorized=next((r['index'] for r in rows if r['navigation']['ok']),None),
                final_goal_confirmed=sum(r['navigation'].get('at_final_goal',False) for r in rows),
                input_to_six_receipts_ms=group_ms,exit=summary['exit'],sha256=proof)


if __name__=='__main__':
    print(json.dumps(dict(legacy=legacy(),cpu=[audit(s) for s in CASES],
                          scope='fixed archived inputs; no execution or coverage attribution'),indent=2))
