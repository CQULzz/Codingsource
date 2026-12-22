"""A passive, bounded copy of raw status/path CDR and the latest complete HT/odom pair."""
import json
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'pair87_capture'))
from packets import TOPICS,TICK,digest,stamp

STATUS='/scout/navigation_status'
PATH='/scout/path'


class Wire:
    def __init__(self):
        self.pending={}
        self.last=None
        self.payloads=[]
        self.used=0
        self.dropped=0
        self.errors=[]

    def pair(self,topic,raw):
        try:
            t=stamp(raw)
            if topic not in TOPICS or t<=0 or t%TICK or len(raw)>10*2**20:
                raise ValueError('unexpected observation')
            if self.last and t<=self.last[0]:
                return
            slot=self.pending.setdefault(t,{})
            slot[topic]=raw
            if len(slot)==2:
                self.last=(t,self.pending.pop(t))
            while len(self.pending)>3:
                self.pending.pop(min(self.pending))
        except Exception as e:
            if len(self.errors)<10:
                self.errors.append(str(e))

    def receive(self,topic,raw):
        if self.used+len(raw)>32*2**20 or len(self.payloads)>=16000:
            self.dropped+=1
            return
        self.payloads.append((topic,raw))
        self.used+=len(raw)

    def save(self,dst):
        name=dst/'wire.zip'
        with ZipFile(name,'x',ZIP_DEFLATED,compresslevel=1) as archive:
            for i,(topic,raw) in enumerate(self.payloads):
                archive.writestr(f'{i:06d}/'+topic.rsplit('/',1)[-1]+'.cdr',raw)
            if self.last:
                t,values=self.last
                for topic,raw in values.items():
                    archive.writestr(f'last/{t}/'+topic.rsplit('/',1)[-1]+'.cdr',raw)
        info=dict(last_pair_ns=self.last[0] if self.last else None,incomplete=sorted(self.pending),
            archived_messages=len(self.payloads),bytes_uncompressed_commands=self.used,
            dropped=self.dropped,pair_errors=self.errors,sha256=digest(name))
        with (dst/'wire.json').open('x') as f:
            json.dump(info,f,indent=2)
        return info


def check(folder,expected,main=None):
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from nav_msgs.msg import Path as RosPath
    meta=json.loads((folder/'wire.json').read_text())
    archive=folder/'wire.zip'
    assert digest(archive)==meta['sha256']
    seen={}
    duplicates=[]
    pair={}
    with ZipFile(archive) as db:
        for name in db.namelist():
            data=db.read(name)
            h=sha256(data).hexdigest()
            if name.startswith('last/'):
                t=stamp(data)
                assert t==meta['last_pair_ns']==int(name.split('/')[1])
                key='/scout/'+Path(name).stem
                pair[key]=dict(sha256=h,bytes=len(data),name=name)
                continue
            if name.endswith('/navigation_status.cdr'):
                txt=deserialize_message(data,String).data
                entry=json.loads(txt)
                t=entry['stamp_ns']
                key='navigation_status'
                row=dict(name=name,sha256=h,utf8_sha256=sha256(txt.encode()).hexdigest(),matches_executor=(entry==expected.get(t) if t in expected else None))
            else:
                path=deserialize_message(data,RosPath)
                t=path.header.stamp.sec*10**9+path.header.stamp.nanosec
                key='path'
                row=dict(name=name,sha256=h,poses=len(path.poses),map_frame=path.header.frame_id=='map')
            if key in seen.setdefault(t,{}):
                duplicates.append([t,key])
            seen[t][key]=row
    missing={k:[t//TICK for t in expected if k not in seen.get(t,{})] for k in ('navigation_status','path')}
    conflicts=[t//TICK for t,row in seen.items() if row.get('navigation_status',{}).get('matches_executor') is False]
    paired=[t for t,v in seen.items() if set(v)=={'path','navigation_status'} and t in expected]
    complete=bool(meta['last_pair_ns'] and set(pair)==set(TOPICS))
    same=None
    if main and complete:
        k=str(meta['last_pair_ns'])
        archived=main['frames'].get(k)
        if archived:
            same=all(pair[t]['sha256']==archived[t]['sha256'] for t in TOPICS)
    summary=dict(expected_per_topic=len(expected),any_status=sum('navigation_status' in v for v in seen.values()),
        any_path=sum('path' in v for v in seen.values()),matched_both=len(paired),missing=missing,duplicates=duplicates,
        extra_ns=sorted(set(seen)-set(expected)),conflicts=conflicts,complete_tail=complete,
        tail_same_as_full_archive=same,last_pair_ns=meta['last_pair_ns'],last_pair=pair,
        payload_cap_drops=meta['dropped'],pair_errors=meta['pair_errors'],wire_zip_sha256=meta['sha256'],
        all_executor_receipts_matched=(not missing['navigation_status'] and not conflicts and not duplicates and not meta['dropped']))
    return summary,seen


if __name__=='__main__':
    folder=Path(sys.argv[1])
    expected={q['source_status']['stamp_ns']:q['source_status'] for q in map(json.loads,(folder/'trajectory.jsonl').open()) if q.get('source_status')}
    summary,times=check(folder,expected,json.loads((folder/'rejection_cdr.json').read_text()))
    index=folder/'wire_index.json'
    raw=json.dumps(times,indent=2,sort_keys=True,allow_nan=False).encode()
    if index.exists():
        assert index.read_bytes()==raw
    else:
        with index.open('xb') as f:f.write(raw)
    print(json.dumps(dict(summary,index_sha256=sha256(raw).hexdigest()),indent=2,allow_nan=False))
