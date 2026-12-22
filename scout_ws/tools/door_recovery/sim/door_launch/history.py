"""Bounded continuous original CDR archive and auditable execution ledger. No ROS nodes."""
from hashlib import sha256
from pathlib import Path
import json
import shutil
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pair87_capture'))
from packets import Pairs, TICK, TOPICS, digest, stamp

MIB=2**20
MAX_FRAMES=2000
MAX_ARCHIVE=384*MIB
MAX_RUN=448*MIB
MIN_FREE=1*2**30


class History:
    def __init__(self,dst):
        self.dst=dst
        self.writer=Pairs(dst/'rejection_cdr.zip',MAX_FRAMES,stamp_names=True)
        self.pending={}
        self.stop=None

    def receive(self,topic,data):
        t=stamp(data)
        if t<=0 or t%TICK or topic not in TOPICS:
            raise ValueError('unexpected raw observation')
        if t in self.writer.rows or topic in self.pending.get(t,{}):
            raise ValueError('duplicate observation')
        if t>MAX_FRAMES*TICK or len(data)>10*MIB or t>(len(self.writer.rows)+8)*TICK:
            self.stop='observation frame, size or lag limit'
            return
        self.pending.setdefault(t,{})[topic]=data
        t=(len(self.writer.rows)+1)*TICK
        while len(self.pending.get(t,{}))==2:
            pair=self.pending.pop(t)
            for k in TOPICS:
                self.writer.receive(k,pair[k])
            t+=TICK
        if len(self.writer.rows)>=MAX_FRAMES or self.writer.db.fp.tell()>=MAX_ARCHIVE:
            self.stop='paired archive budget'

    def limit(self,work):
        # Includes audit, duplicated launch output, ROS logs and the temporary mesh.
        size=sum(p.stat().st_size for d in [self.dst,work] for p in d.rglob('*') if p.is_file())
        if size>=MAX_RUN or min(shutil.disk_usage(d).free for d in (self.dst,work))<MIN_FREE:
            self.stop='run disk budget'
        return self.stop

    def close(self):
        self.writer.count=len(self.writer.rows)
        self.writer.close()
        return dict(paired_frames=self.writer.count,unpaired={str(t):sorted(v) for t,v in self.pending.items()},
                    archive_bytes=self.writer.path.stat().st_size,archive_budget_bytes=MAX_ARCHIVE,
                    run_budget_bytes=MAX_RUN,frame_limit=MAX_FRAMES,minimum_free=MIN_FREE)


def canonical(data):
    return json.dumps(data,sort_keys=True,separators=(',',':'),allow_nan=False).encode()


def ledger(folder):
    """Bind each action at t to its measured result at t + 100 ms, including stops."""
    trace=folder/'trajectory.jsonl'
    audit=folder/'audit.jsonl'
    archive=folder/'rejection_cdr.zip'
    meta=json.loads(archive.with_suffix('.json').read_text())
    if digest(archive)!=meta['sha256']:
        raise ValueError('archive hash mismatch')
    raw={}
    for x in map(json.loads,audit.open()):
        if x.get('topic')=='navigation_status':
            r=x['result']
            if r['stamp_ns'] in raw:
                raise ValueError('repeated navigation time')
            raw[r['stamp_ns']]=r
    receipts=folder/'receipts.jsonl'
    audit_missing=[]
    different=[]
    if receipts.exists():
        for event in map(json.loads,receipts.open()):
            r=event['result']
            t=r['stamp_ns']
            if t not in raw:
                audit_missing.append(t)
            elif raw[t]!=r:
                different.append(t)
            raw[t]=r
    unresolved=[]
    unmatched=[]
    entities=set()
    n=0
    with (folder/'step_sha.jsonl').open('wb') as out:
        for q in map(json.loads,trace.open()):
            t=q['stamp_ns']
            if t!=(n+1)*TICK:
                raise ValueError('missing readback')
            n+=1
            entities.add(t)
            pose={k:q[k] for k in ('stamp_ns','x','y','z','yaw')}
            action={k:q[k] for k in ('signed_m','turn_rad','source_plan_ns','nav_ack_ns','source_version')}
            plan=raw.get(t-TICK)
            if plan:
                action.update({k:plan.get(k) for k in ('stamp_ns','version','ok','word','ingress','terminal_word')})
            if q['signed_m'] or q['turn_rad']:
                if not (plan and plan['ok'] and plan['version']==q['source_version'] and
                        t-TICK==q['nav_ack_ns']==q['source_plan_ns']==plan['map_ns']==plan['plan_ns']):
                    unresolved.append(t)
            if t not in raw:
                unmatched.append(t)
            out.write(canonical(dict(stamp_ns=t,pose_sha256=sha256(canonical(pose)).hexdigest(),
                action_sha256=sha256(canonical(action)).hexdigest(),cloud_sha256=q['cloud_sha256'],
                action=action,has_raw_pair=str(t) in meta['frames']))+b'\n')
    missing=sorted(t for t in raw if str(t) not in meta['frames'])
    return dict(entities=n,reports=len(raw),unacknowledged_entity_ns=unmatched,
        audit_missing_but_received_ns=audit_missing,conflicting_receipt_ns=different,
        missing_observation_for_report_ns=missing,missing_entity_for_report_ns=sorted(set(raw)-entities),
        motion_without_matching_approval_ns=unresolved,all_reports_replayable=not missing,
        sha256={p.name:digest(p) for p in (trace,audit,folder/'step_sha.jsonl',archive,archive.with_suffix('.json'),receipts) if p.exists()})
