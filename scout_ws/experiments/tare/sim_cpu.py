"""Read matched immutable AEDE inputs in order. Never actuate or infer that new plans ran."""
from argparse import ArgumentParser
from collections import Counter
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import os

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from scout_navigation.messages import stamp_ns

from sim_native import DATA, ROOT, Native, log, write
from sim_stream import SimStream, DT, digest
from sim_bridge import SimBridge, TareEngine, offline_step
from waypoint_adapter import require

SIM = ROOT/'evidence/sim'
TYPES = {'/scout/points':PointCloud2,'/scout/odom':Odometry,'/scout/ht':GridMap}
LEGACY = {'indoor':'scout_tare_in_r24_a03','tunnel':'scout_tare_tu_r28_a01'}


def legacy_run(out,scene,count):
    """Stream old CDR in original order. No matched Scout HT exists for these runs."""
    require(out.parent==DATA and os.getenv('ROS_DOMAIN_ID')=='81' and 0<count<=41,'invalid legacy prefix')
    folder = Path('/mnt/data/lzz/Orin/workspace/results/sim')/LEGACY[scene]
    stream = SimStream(scene,legacy=True)
    write(out/'request.json',dict(archive=str(folder),frames=count,scene=scene))
    with (folder/'data/cdr.bin').open('rb') as data, (folder/'data/writes.jsonl').open() as index, (
            folder/'host/callback.jsonl').open() as cb, Native(out,scene,stream.pose) as native, (
            out/'proposals.jsonl').open('x') as results:
        bridge = SimBridge(stream,native)
        pairs = {}
        callbacks = (v for v in map(json.loads,cb) if v['kind']=='frame')
        for entry in map(json.loads,index):
            if entry['kind']!='write':
                continue
            require(entry['chunk']==0 and data.tell()==entry['offset'],'CDR offset')
            buf = data.read(entry['length'])
            require(digest(buf)==entry['sha256'],'CDR digest')
            key = entry['name']
            if key not in ('state_estimation','registered_scan'):
                continue
            require(key not in pairs,'duplicate scan or odometry')
            pairs[key] = deserialize_message(buf,Odometry if key=='state_estimation' else PointCloud2)
            if len(pairs)!=2:
                continue
            p = bridge.submit(pairs['registered_scan'],pairs['state_estimation'])
            ref = next(callbacks)
            require(ref['i']==p['index']-1 and ref['ns']==p['stamp_ns'] and ref['F']==native.last_input['F']
                    and ref['wire']==native.last_input['wire'],'legacy scan or pose differs')
            log(results,dict(tare=p,matched_F_wire=True,executed=False,navigation=None))
            pairs.clear()
            if p['index']==count:
                break
        require(stream.index==count,'short legacy prefix')
    result = dict(scope='legacy CDR, original native TARE only, no Scout HT, feedback or actuation',
                  archive=LEGACY[scene],count=count,native_groups=count//5,tail=count%5,
                  exit=json.loads((out/'exit.json').read_text()))
    write(out/'summary.json',result)
    require(result['exit']['codes']['native']==0 and result['exit']['all_reaped'],'native exit')
    print(json.dumps(result))


def triples(name, count):
    proof, = [e for e in json.loads((SIM/'tare_wire/triples.json').read_text())['records']
              if e['summary']['run']==name]
    require(0<count<=proof['summary']['complete_triples_from_start'],'requested incomplete prefix')
    path = SIM/name/'observations/observations_0.db3'
    sql = """SELECT topics.name,messages.data FROM messages JOIN topics ON topics.id=messages.topic_id
             WHERE topics.name IN ('/scout/points','/scout/odom','/scout/ht') ORDER BY messages.id"""
    with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
        cache = {}
        next_index = 1
        for key, raw in db.execute(sql):
            msg = deserialize_message(raw,TYPES[key])
            n,rem = divmod(stamp_ns(msg.header),DT)
            require(rem==0 and next_index<=n<=next_index+3 and key not in cache.setdefault(n,{}),
                    'out-of-window or repeated CDR')
            hashes = proof['sha256_by_frame'][str(n)]
            require(digest(raw)==hashes[key],'different CDR input')
            cache[n][key] = msg
            while set(cache.get(next_index,{}))==TYPES.keys():
                parts = cache.pop(next_index)
                yield (*(parts[k] for k in TYPES),proof['sha256_by_frame'][str(next_index)])
                if next_index==count:
                    return
                next_index += 1
    raise ValueError('incomplete requested prefix')


def run(out, archive, count, reset_probe=False):
    require(out.parent==DATA and os.getenv('ROS_DOMAIN_ID')=='81','use sim_cpu.bash')
    stream = SimStream('indoor')
    require(not reset_probe or count==10,'the separate reset probe uses exactly two groups')
    write(out/'request.json',dict(archive=archive,frames=count,manual_reset_after_five=reset_probe))
    counts,states = Counter(),Counter()
    with closing(triples(archive,count)) as feed, Native(out,'indoor',stream.pose) as native, (
            out/'decisions.jsonl').open('x') as dest:
        engine = TareEngine(SimBridge(stream,native))
        for cloud,odom,grid,hashes in feed:
            row = offline_step(engine,cloud,odom,grid)
            p = row['tare']
            counts[row['status']] += 1
            states[p['state']] += 1
            log(dest,dict(index=p['index'],stamp_ns=p['stamp_ns'],cloud_sha256=p['cloud_sha256'],
                          ht_sha256=hashes['/scout/ht'],cdr_sha256=hashes,tare=p,navigation=row,
                          path=engine.path,executed=False))
            if p['index']%5==0:
                print(p['index'],p['state'],p['goal'],row['status'],row['word'][:12],flush=True)
            if reset_probe and p['index']==5:
                engine.tare_bridge.request_reselection(dict(source_frame=5,reason='manual_protocol_probe'))
    result = dict(scope='frozen AEDE observations; no execution feedback or actuation',archive=archive,
                  count=stream.index,native_groups=stream.index//5,tail=stream.index%5,
                  manual_reset_after_five=reset_probe,status=counts,proposals=states,
                  exit=json.loads((out/'exit.json').read_text()))
    write(out/'summary.json',result)
    require(result['exit']['codes']['native']==0 and result['exit']['all_reaped'],'native exit')
    print(json.dumps(result))


if __name__=='__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    parser.add_argument('--archive',default='indoor_farwirecmu01',
                        choices=['indoor_farwirecmu01','indoor_farwire01','indoor_raw01'])
    parser.add_argument('--frames',type=int,default=10)
    parser.add_argument('--reset-probe',action='store_true',help='independent protocol test, not navigation feedback')
    parser.add_argument('--legacy',choices=list(LEGACY),help='native scan and odometry only, without HT')
    args = parser.parse_args()
    if args.legacy:
        require(not args.reset_probe,'do not mix protocol tests with legacy archives')
        legacy_run(args.out,args.legacy,args.frames)
    else:
        run(args.out,args.archive,args.frames,args.reset_probe)
