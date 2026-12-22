"""Verify actual archived raw messages, including the expected missing-channel boundary.

This test never calls ROS initialization or creates a message, publisher or node.
Temporary raw bytes from independent historical studies are kept strictly separate.
"""
import gzip
import json
from collections import Counter
from contextlib import closing
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import time

from capture import (CMD, EXEC, NAV, STEP, audited_reference, check_path,
                     check_authorization, check_payload, coverage, digest, pose_values, read_row, require,
                     store, summarize, types)

HERE=Path(__file__).resolve().parent
E=HERE.parents[2]/'evidence/garage'
ROOT=E/'grade_transition_protocol_01/cdr'
TURN=Path('/mnt/data/scout_research_20261219/garage/turn32x24_01')
TIME='a29cad95ea667c134fd0262075f71f40ec11fa3dd7406458990090fe1aa883d9'
BAGS={'flat':'04ea1e22b611d47aade97bdc1df5d51e97759210d08c50d3350a538bde29277c',
      'slope':'fd069bf445760fac8c2a6c988ff2f3adb4441c948b6e51b875bb6c36d6c3d2bb',
      'nav36_02':'d0642c149ab74c7472d1a7399a44938055fc5db3082a5bb40bdfa2bba15ecc29'}


def handle(data,topic,stamp,schema,folder,ledger,touch,idx):
    msg=check_payload(topic,data,stamp,schema)
    if topic not in touch:
        row=store(folder,ledger,idx,topic,data,time.time_ns(),time.monotonic_ns())
        require(row['stamp_ns']==stamp and not row['error']
                and read_row(folder,row)==data, 'raw archive round trip')
        try:
            read_row(folder,dict(row,cdr_sha256=''))
        except ValueError:
            pass
        else:
            raise AssertionError('wrong raw hash passed')
        touch[topic]=dict(cdr_sha256=digest(data),bytes=len(data),bad_hash_refused=True)
    return msg


def old_turn(schema):
    from rclpy.serialization import serialize_message
    raw=(TURN/'records.jsonl').read_bytes()
    require(digest(raw)==TIME, 'old turn source changed')
    expected,files=audited_reference(E/'turn32x24_01')
    amounts=Counter()
    archived=[json.loads(s) for s in raw.splitlines()]
    touch={}
    padding=[]
    missing=[]
    with TemporaryDirectory(dir=ROOT) as tmp:
        folder=Path(tmp)
        with (folder/'records.jsonl').open('x') as ledger:
            for row in archived:
                blob=(TURN/row['file']).read_bytes()
                cdr=gzip.decompress(blob)
                require(digest(blob)==row['gzip_sha256'] and digest(cdr)==row['cdr_sha256'],'turn archive changed')
                t,stamp=row['topic'],row['stamp_ns']
                m=handle(cdr,t,stamp,schema,folder,ledger,touch,len(touch)+1)
                amounts[t]+=1
                if row['index']>len(expected[stamp,t]):
                    missing.append([row['version'],t])
                    continue
                orig=expected[stamp,t][row['index']-1]
                if t in (NAV,EXEC):
                    require(json.loads(m.data)==orig,'observer status mismatch')
                if t=='odom':
                    xyz,q,yaw=pose_values(m.pose.pose)
                    require(xyz==orig['xyz'] and q==orig['xyzw'] and yaw==orig['yaw'],'observer odom mismatch')
                if t=='ht':
                    canonical=digest(serialize_message(m))
                    require(canonical==orig['ht_sha256'],'canonical HT transport mismatch')
                    if digest(cdr)!=canonical:
                        padding.append(row['version'])
                if t=='path':
                    check_path(m,orig,expected[stamp,NAV][0],expected[stamp,'trajectory'][0]['odom_xyz'])
        closed=summarize(E/'turn32x24_01',folder,'offline_partial_archive',None)
        require(not closed['ok'] and closed['last_complete']==0 and not closed['command_versions'],
                'partial test accepted')
    require(missing==[[37,'ht']], 'unexpected independent subscriber extent')
    for v in range(1,96):
        prior=expected[(v-1)*STEP,NAV][0] if v>1 else None
        check_authorization(v,expected[v*STEP,'trajectory'][0],prior,expected[v*STEP,EXEC])
    old_rows=[dict(r,seq=i,error=None) for i,r in enumerate(archived,1)]
    audit=coverage(old_rows,95,{})
    gaps=Counter(t for v,t in audit['gaps'])
    require(gaps=={'points':95,CMD:95} and not audit['duplicates'] and audit['last_complete']==0
            and not audit['per_topic_reversals'],'old capture missing channel evidence')
    # In-memory mutation of the journal only, never editing a CDR file.
    repeated=coverage([old_rows[0]]+old_rows,95,{})
    require(repeated['duplicates']==[[1,'odom',2]],'duplicate not caught')
    absent=coverage(old_rows[1:],95,{})
    require([1,'odom'] in absent['gaps'],'gap not caught')
    reversed_order=coverage(list(reversed(old_rows)),95,{})
    require(reversed_order['per_topic_reversals'],'reverse not caught')
    return dict(source=TIME,receipt_sha256=files,typed_checked=amounts,raw_roundtrip=touch,receipt_authorizations=95,
                independent_subscriber_missing=missing,canonical_raw_padding_frames=padding,missing_channels=gaps,positive_complete_frames=0,
                negative_tests=['duplicate retained','missing retained','per-topic reversal retained',
                                'incomplete archive does not pass'])


def old_bag(tag,schema):
    path=E/tag/'sample/sample_0.db3'
    require(digest(path.read_bytes())==BAGS[tag], 'old sample source changed')
    ref=[json.loads(line) for line in (E/tag/'trajectory.jsonl').read_bytes().splitlines()]
    counts=Counter()
    touch={}
    total=0
    with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db, TemporaryDirectory(dir=ROOT) as tmp:
        folder=Path(tmp)
        with (folder/'records.jsonl').open('x') as ledger:
            for ts,topic,cdr in db.execute('SELECT m.timestamp,t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id ORDER BY m.id'):
                t=topic.removeprefix('/scout/')
                require(t in ('points','odom') and ts==(counts[t]+1)*STEP,'unexpected archive clock')
                tr=ref[ts//STEP-1]
                msg=handle(cdr,t,ts,schema,folder,ledger,touch,len(touch)+1)
                if t=='points':
                    require(digest(msg.data)==tr['cloud_sha256'] and msg.width==tr['points'],'cloud data mismatch')
                    total+=msg.width
                else:
                    xyz,q,_=pose_values(msg.pose.pose)
                    require(xyz==tr['odom_xyz'] and q==tr['odom_xyzw'],'snapshot odometry mismatch')
                counts[t]+=1
    require(counts['points']==counts['odom']==(20 if tag=='nav36_02' else 3),'incomplete archive')
    return dict(sha256=BAGS[tag],typed_checked=counts,total_returns=total,raw_roundtrip=touch)


def main():
    import rclpy
    require(not rclpy.ok(),'ROS graph forbidden for this test')
    schema=types()
    t=time.process_time()
    turn=old_turn(schema)
    samples={tag:old_bag(tag,schema) for tag in BAGS}
    require(not rclpy.ok(),'ROS context unexpectedly initialized')
    return dict(ok=True,source_sha256={str(p.name):digest(p.read_bytes()) for p in
                (HERE/'capture.py',Path(__file__),HERE.parent/'capture_ingress.py')},
                ros_context=False,archived_turn=turn,bags=samples,cpu_seconds=time.process_time()-t,
                historical_published_command_cdr_available=False,verified_live_transport=False,
                note='Independent historical captures only. No old files merged or missing commands synthesized.')

if __name__=='__main__':
    print(json.dumps(main(),indent=2,allow_nan=False))
