"""Lossless, stamp-keyed pairs. Read and write the original serialized DDS data, not re-encoded floats."""
import argparse
from contextlib import closing
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sqlite3
import struct
import zipfile

TICK = 100_000_000
TOPICS = ('/scout/odom','/scout/ht')


def digest(path):
    h=sha256()
    with path.open("rb") as fh:
        for block in iter(lambda:fh.read(1024**2),b""):
            h.update(block)
    return h.hexdigest()


def stamp(payload):
    if payload[:4]!=b'\0\1\0\0' or payload[12:20]!=b'\4\0\0\0map\0':
        raise ValueError('Expected a little-endian CDR map header')
    sec,nsec=struct.unpack_from('<iI',payload,4)
    return sec*10**9+nsec


class Pairs:
    def __init__(self, path, count, *, stamp_names=False):
        self.stamp_names=stamp_names
        self.path,self.count=path,count
        self.rows={}
        self.db=zipfile.ZipFile(path,'x',zipfile.ZIP_DEFLATED,compresslevel=2)

    def receive(self,topic,data):
        if topic not in TOPICS:
            raise KeyError(topic)
        t=stamp(data)
        if t>self.count*TICK:
            return
        if t<=0 or t%TICK:
            raise ValueError('Unexpected timestamp')
        row=self.rows.setdefault(t,{})
        if topic in row:
            raise ValueError('Duplicate '+topic+' at '+str(t))
        name=(str(t) if self.stamp_names else f'{t//TICK:03d}')+'/'+topic.split('/')[-1]+'.cdr'
        self.db.writestr(name,data)
        row[topic]=dict(name=name,sha256=sha256(data).hexdigest(),bytes=len(data))

    def close(self):
        self.db.close()
        if set(self.rows)!=set(range(TICK,(self.count+1)*TICK,TICK)) or any(
                set(r)!=set(TOPICS) for r in self.rows.values()):
            raise RuntimeError('Incomplete time-matched observation sequence')
        data=dict(count=self.count,tick_ns=TICK,sha256=digest(self.path),
                  compressed_bytes=self.path.stat().st_size,frames=self.rows)
        self.path.with_suffix('.json').write_text(json.dumps(data,sort_keys=True,indent=2)+'\n')


def raw_pairs(path):
    path=Path(path)
    info=json.loads(path.with_suffix('.json').read_text())
    if digest(path)!=info['sha256']:
        raise ValueError('Archive digest mismatch')
    with zipfile.ZipFile(path) as db:
        for i in range(1,info['count']+1):
            pair={}
            for topic in TOPICS:
                row=info['frames'][str(i*TICK)][topic]
                raw=db.read(row['name'])
                if sha256(raw).hexdigest()!=row['sha256'] or stamp(raw)!=i*TICK:
                    raise ValueError('Packet content or stamp mismatch')
                pair[topic]=raw
            yield pair


def observations(path):
    """Drop-in generator for scout_exploration/test/sim_snapshots.py."""
    from rclpy.serialization import deserialize_message
    from grid_map_msgs.msg import GridMap
    from nav_msgs.msg import Odometry
    from scout_navigation.messages import decode_grid,xytheta
    for pair in raw_pairs(path):
        od=deserialize_message(pair['/scout/odom'],Odometry)
        ht=deserialize_message(pair['/scout/ht'],GridMap)
        if od.child_frame_id!='base_footprint':
            raise ValueError('Unexpected body frame')
        v=od.twist.twist.linear.x
        yield decode_grid(ht),xytheta(od.pose.pose),((1 if v>0 else -1) if abs(v)>.025 else None)


def offline(db3,archive,count):
    dest=Pairs(archive,count)
    with closing(sqlite3.connect(db3.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
        sql="""SELECT t.name,m.data FROM messages m JOIN topics t ON m.topic_id=t.id
               WHERE t.name IN ('/scout/odom','/scout/ht') ORDER BY m.id"""
        for name,raw in db.execute(sql):
            dest.receive(name,raw)
            if len(dest.rows)==count and all(len(v)==2 for v in dest.rows.values()):
                break
    dest.close()
    seen=list(observations(archive))
    assert len(seen)==count
    print(json.dumps(dict(scope='Offline archive integrity test on a previous trial. Not a new run.',
                          input=str(db3),count=count,first_ns=seen[0][0]['ns'],last_ns=seen[-1][0]['ns'],
                          original_bytes=sum(x['bytes'] for r in dest.rows.values() for x in r.values()),
                          compressed_bytes=archive.stat().st_size,
                          scores=str(seen[-1][0]['s'].dtype),shape=seen[-1][0]['s'].shape),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('db3',type=Path)
    parser.add_argument('archive',type=Path)
    parser.add_argument('--frames',default=13,type=int)
    args=parser.parse_args()
    offline(args.db3,args.archive,args.frames)
