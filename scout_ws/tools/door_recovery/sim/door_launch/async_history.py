"""Nonblocking audit sidecar. Gaps are retained, never substituted or used to stop the robot."""
import json
from queue import Full, Queue
import shutil
from threading import Thread
import time
from history import MAX_ARCHIVE, MAX_RUN, MIN_FREE, MIB, Pairs, TOPICS, TICK, stamp, digest


class AsyncHistory:
    def __init__(self,dst):
        self.dst=dst
        self.writer=Pairs(dst/'rejection_cdr.zip',2**31,stamp_names=True)
        self.pending={}
        self.loss=[]
        self.stop=None
        self.archive_paused=None
        self.last_check=0.
        self.queue=Queue(maxsize=40)
        self.worker=Thread(target=self.compress,daemon=True)
        self.worker.start()

    def receive(self,topic,data):
        if self.archive_paused:
            return
        try:
            self.queue.put_nowait((topic,data))
        except Full:
            self.loss.append([topic,stamp(data),'compression queue full'])

    def compress(self):
        while True:
            item=self.queue.get()
            try:
                if item is None:
                    return
                if self.archive_paused:
                    continue
                topic,data=item
                t=stamp(data)
                if t<=0 or t%TICK or topic not in TOPICS or len(data)>10*MIB:
                    self.loss.append([topic,t,'unexpected observation'])
                    continue
                if t in self.writer.rows or topic in self.pending.get(t,{}):
                    self.loss.append([topic,t,'duplicate'])
                    continue
                row=self.pending.setdefault(t,{})
                row[topic]=data
                if len(row)==2:
                    for k in TOPICS:
                        self.writer.receive(k,row[k])
                    self.pending.pop(t)
                for u in sorted(self.pending):
                    if u<t-16*TICK:
                        self.loss.append([sorted(self.pending.pop(u)),u,'unmatched'])
                if self.writer.db.fp.tell()>=MAX_ARCHIVE:
                    self.archive_paused='384 MiB sidecar budget'
            except Exception as error:
                self.archive_paused=str(error)
            finally:
                self.queue.task_done()

    def limit(self,work):
        now=time.monotonic()
        if now-self.last_check<1.:
            return self.stop
        self.last_check=now
        size=sum(p.stat().st_size for d in (self.dst,work) for p in d.rglob('*') if p.is_file())
        if size>=MAX_RUN or min(shutil.disk_usage(d).free for d in (self.dst,work))<MIN_FREE:
            self.stop='run disk budget'
        return self.stop

    def close(self):
        self.queue.put(None)
        self.worker.join()
        writer=self.writer
        writer.db.close()
        rows=writer.rows
        prefix=0
        while set(rows.get((prefix+1)*TICK,{}))==set(TOPICS):
            prefix+=1
        data=dict(count=prefix,total_pairs=sum(len(r)==2 for r in rows.values()),tick_ns=TICK,
                  sha256=digest(writer.path),compressed_bytes=writer.path.stat().st_size,frames=rows)
        writer.path.with_suffix('.json').write_text(json.dumps(data,sort_keys=True,indent=2)+'\n')
        return dict(continuous_pairs=prefix,paired_frames=data['total_pairs'],
                    unpaired={str(t):sorted(v) for t,v in self.pending.items()},archive_loss=self.loss,
                    archive_paused=self.archive_paused,archive_bytes=data['compressed_bytes'],
                    archive_budget_bytes=MAX_ARCHIVE,run_budget_bytes=MAX_RUN,minimum_free=MIN_FREE)


class TraceTail:
    def __init__(self,trace):
        self.trace=trace
        self.offset=0
        self.rows=[]
        self.reports=[]

    def poll(self):
        if not self.trace.exists():
            return
        with self.trace.open('rb') as handle:
            handle.seek(self.offset)
            for line in handle:
                if not line.endswith(b'\n'):
                    break
                self.offset+=len(line)
                q=json.loads(line)
                self.rows.append(q)
                report=q.get('source_status')
                if report and report['stamp_ns']+TICK==q['stamp_ns']:
                    self.reports.append(report)
