"""Append-only order of inputs consumed by one study planner. No control or planning."""
from hashlib import sha256
import json
import os
from pathlib import Path
import time


def canonical(value):
    return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()


def digest(value):
    return sha256(canonical(value)).hexdigest()


def state(e):
    m=e.mission
    d=e.decision or {}
    h=getattr(m,'_scout_exploration',None)
    return dict(issued_ns=e.issued_ns,issued_version=e.issued_version,mission_version=getattr(m,'version',None),
        decision_id=d.get('decision_id'),decision_version=d.get('version'),last_exec=e.last_exec,
        reported=getattr(h,'reported',None),last_feedback=dict(getattr(h,'last_feedback',{})),
        retry=sorted([list(key),value] for key,value in getattr(h,'retry',{}).items()),
        cooldown=sorted([list(key),value] for key,value in getattr(h,'cooldown',{}).items()))


class Journal:
    def __init__(self,path):
        self.f=Path(path).open('xb')
        self.n=0
        self.prev='0'*64
        self.previous=None

    def append(self,kind,**data):
        self.n+=1
        row=dict(seq=self.n,kind=kind,wall_ns=time.time_ns(),prev=self.prev,**data)
        self.prev=digest(row)
        self.f.write(canonical(dict(row,sha256=self.prev))+b'\n')
        self.f.flush()

    def execution(self,e,raw,before,accepted,exception=None):
        self.append('execution',raw=raw,before=before,after=state(e),accepted=accepted,exception=exception)

    def join(self,e,ns,grid,odom):
        from rclpy.serialization import serialize_message
        from scout_exploration.study_record import snapshot
        hashes={k:sha256(serialize_message(msg)).hexdigest() for k,msg in [('ht',grid),('odom',odom)]}
        self.append('join',ns=ns,hashes=hashes,before=state(e))
        self.previous=snapshot(e)

    def issued(self,e,report):
        from scout_exploration.study_record import record
        if e.issued_ns!=report['plan_ns'] or e.issued_version!=report['version'] or self.previous is None:
            raise RuntimeError('incorrect mission binding')
        study=record(e,report,self.previous)
        d=e.decision or {}
        summary={k:d.get(k) for k in ('status','causes','failures','ports','cooling_sites') if k in d}
        stable={k:v for k,v in report.items() if k not in ('planner_ms','map_ms')}
        self.append('issued',version=report['version'],ns=report['plan_ns'],after=state(e),stable_sha256=digest(stable),
            choice_sha256=digest(report.get('exploration_choice')),failure_and_ports=summary,
            fresh=bool(report.get('decision_version')==report['version']),study=study)
        self.previous=None

    def close(self):
        self.f.flush()
        os.fsync(self.f.fileno())
        self.f.close()
        return dict(events=self.n,final_chain_sha256=self.prev)


def verify_chain(path, count, policy, frames, statuses, outgoing):
    def check(ok,reason):
        if not ok:
            raise ValueError(reason)
    prev='0'*64
    opened=None
    n=version=feedback=0
    for n,b in enumerate(Path(path).read_bytes().splitlines(),1):
        row=json.loads(b)
        sig=row.pop('sha256')
        check(row['seq']==n and row['prev']==prev and digest(row)==sig,'invalid consumption chain')
        prev=sig
        kind=row['kind']
        if kind=='join':
            check(opened is None and row['ns']==(version+1)*100000000,'invalid join order')
            opened=row['ns']
            check(row['hashes']=={k:frames[str(opened)]['/scout/'+k]['sha256'] for k in ('ht','odom')},
                  'planner and archive consumed different observations')
        elif kind=='issued':
            version+=1
            check(opened==row['ns'] and row['version']==version,'wrong issue order')
            check(row['after']['issued_ns']==row['after']['mission_version']*100000000==opened
                  and row['after']['issued_version']==version,'incorrect consumed version')
            study=row['study']
            report=statuses[version-1]
            check(study['policy']==policy and study['stamp_ns']==opened and study['version']==version
                  and study['status']==report['status'] and study['ok']==report['ok']
                  and study['fresh']==row['fresh']==(report.get('decision_version')==version),
                  'study mismatch')
            stable={k:v for k,v in report.items() if k not in ('planner_ms','map_ms')}
            check(row['stable_sha256']==digest(stable) and row['choice_sha256']==digest(report.get('exploration_choice')),
                  'wire and planner choice or status mismatch')
            opened=None
        else:
            check(kind=='execution' and opened is None and row['exception'] is None
                  and type(row['accepted']) is bool,'unexpected input or planner error')
            check(feedback < len(outgoing) and json.loads(row['raw'])==outgoing[feedback],
                  'planner and executor feedback streams differ')
            feedback+=1
    check(opened is None and version==count and feedback==len(outgoing),'incomplete decision or execution history')
    return dict(events=n,final_chain_sha256=prev,versions=version,feedback=feedback)
