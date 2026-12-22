"""Bounded passive CDR journal prototype. No launch, ROS context, or hardware I/O."""
from contextlib import closing
from hashlib import sha256
from pathlib import Path
from queue import Full,Queue
import sqlite3
import struct
from threading import Thread
import time
import zlib

TICK=100000000
TYPES={'/scout/ht':'grid_map_msgs/msg/GridMap','/scout/odom':'nav_msgs/msg/Odometry',
       '/scout/navigation_status':'std_msgs/msg/String','/scout/execution_status':'std_msgs/msg/String',
       '/scout/path':'nav_msgs/msg/Path','/scout/points':'sensor_msgs/msg/PointCloud2'}
# Data are stored by receive sequence, not (topic,stamp). Repeated terminal feedback is expected.
DDL='''CREATE TABLE packet(seq INTEGER PRIMARY KEY,topic TEXT NOT NULL,recv_ns INTEGER NOT NULL,
 raw_bytes INTEGER NOT NULL, digest BLOB NOT NULL, codec INTEGER NOT NULL, payload BLOB NOT NULL)'''


def unmodified(path):
    return closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True))


def from_bag(path):
    with unmodified(path) as con:
        for i,topic,typ,recv,data in con.execute('SELECT m.id,t.name,t.type,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id ORDER BY m.id'):
            if topic in TYPES:
                assert TYPES[topic]==typ
                yield i,topic,recv,data


def read(path):
    with unmodified(path) as con:
        assert con.execute('PRAGMA quick_check').fetchone()==('ok',)
        for i,topic,recv,n,dig,codec,b in con.execute('SELECT * FROM packet ORDER BY seq'):
            assert codec in (0,1) and topic in TYPES
            data=zlib.decompress(b) if codec==1 else b
            assert n==len(data) and sha256(data).digest()==dig
            yield i,topic,recv,data


class Recorder:
    def __init__(self,path,limit=8*2**30):
        self.path=Path(path)
        self.path.touch(exist_ok=False)
        self.limit=limit
        self.seq=self.written=self.raw=self.stored=0
        self.gaps=[]
        self.error=None
        self.buffer=Queue(maxsize=24)
        self.worker=Thread(target=self.write,daemon=True)
        self.worker.start()

    def push(self,topic,data,recv=None,*,offline=False):
        self.seq+=1
        if self.error or topic not in TYPES or len(data)>6*2**20:
            self.gaps.append(self.seq)
            return
        try:
            self.buffer.put((self.seq,topic,time.time_ns() if recv is None else recv,data),block=offline)
        except Full:
            self.gaps.append(self.seq)

    def write(self):
        con=None
        try:
            con=sqlite3.connect(self.path)
            con.execute('PRAGMA journal_mode=DELETE')
            con.execute('PRAGMA synchronous=FULL')
            con.execute(DDL)
            con.commit()
        except Exception as exc:
            self.error=str(exc)
        while True:
            item=self.buffer.get()
            try:
                if item is None:
                    break
                seq,topic,recv,data=item
                if self.error:
                    self.gaps.append(seq)
                    continue
                codec=int(topic=='/scout/ht' or len(data)<500000)
                b=zlib.compress(data,1) if codec else data
                if self.stored+len(b)>self.limit:
                    self.error='archive payload budget'
                    self.gaps.append(seq)
                    continue
                con.execute('INSERT INTO packet VALUES(?,?,?,?,?,?,?)',(seq,topic,recv,len(data),sha256(data).digest(),codec,b))
                self.written+=1
                self.raw+=len(data)
                self.stored+=len(b)
                if topic=='/scout/navigation_status' or self.written%32==0:
                    con.commit()
            except Exception as exc:
                self.gaps.append(item[0])
                self.error=str(exc)
            finally:
                self.buffer.task_done()
        if con is not None:
            try:
                con.commit()
                con.close()
            except Exception as exc:
                self.error=str(exc)

    def close(self):
        self.buffer.put(None)
        self.worker.join()
        return dict(received=self.seq,written=self.written,loss=sorted(self.gaps),error=self.error,
            raw_bytes=self.raw,stored_payload=self.stored,db_bytes=self.path.stat().st_size)
