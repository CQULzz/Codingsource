"""One-shot trusted bridge. No strategy or map code on import."""
from research.sim.s02.p56.port56 import need,digest,wire_parts,T,REST,receive
from research.sim.s02.p57.geometry57 import sha,canonical
import time
from collections.abc import Mapping
from research.sim.s02.p57.remote57 import Remote57
now=time.monotonic_ns

def proposal(answer,i,prior):
    common={'page_sha256','parent_page_sha256','record_sha256','mode'}
    need(type(answer) is dict and common<=answer.keys() and type(i) is int and 0<=i<=2,'page form')
    v=answer['page_sha256']
    need(sha(v) and v!=prior and sha(answer['record_sha256']) and
         answer['parent_page_sha256']==prior and (i==0)==(prior is None),'page lineage')
    if i==2:
        need(set(answer)==common and answer['mode']=='settled','last page')
        return None
    if answer['mode']=='stop':
        need(set(answer)==common|{'reason'} and type(answer['reason']) is str and
             answer['reason'].strip(),'refusal')
        return None
    need(set(answer)==common|{'parts','permit_sha256','before_mono_ns'} and
         type(answer.get('before_mono_ns')) is int and answer['mode']=='move' and
         sha(answer['permit_sha256']),'unbound command')
    p=canonical(answer['parts'])
    need(any(a or d for _,d,a in p),'unpaid idle substitution')
    return p

class Current:
    def __init__(self,guard,profile):
        self.profile=profile
        self.guard=guard;self.active=None
    def available(self,end_ns):
        self.guard()
        return self.active is not None and type(end_ns) is int and self.active[0].end_ns==end_ns
    def verify_prefix(self,frame,binding):
        need(self.available(frame.end_ns) and self.active[0] is frame,'not current')
        expected=dict(run_id=frame.run_id,mode='G3',i=frame.i,source_kind='native_live',
            prior_stream=frame.parent_sha256 if frame.i else None,stream=frame.stream_sha256,
            command_sha256=frame.command_sha256,startup_sha256=self.profile,
            source_digest=frame.cloud_sha256,root=(*frame.end_pose,frame.gear),start_ns=frame.start_ns,
            end_ns=frame.end_ns,source_pose=frame.start_pose,start_gear=frame.start_gear,
            actual_parts=frame.parts,effective=frame.effective,center=(0.,0.),
            source_record=frame.stream_sha256,received_mono_ns=frame.received_mono_ns)
        need(isinstance(binding,Mapping) and expected.keys()<=binding.keys() and
             all(binding[k]==v for k,v in expected.items()),'source binding fields')
        # I89 must also bind the map parent, version, runtime, and prefix root independently.
        return self.active[1]['source_receipt_sha256']

def run(link,make,startup_sha256,guard,save,out,*,ground_z_m):
    need(sha(startup_sha256) and link.i==0 and link.gear==0,'startup')
    current=Current(guard,startup_sha256)
    remote=link.native.remote=Remote57(link)
    app=make(run_id=link.run_id,source_kind='native_live',center=(0.,0.),
             startup_sha256=startup_sha256,verify_prefix=current.verify_prefix,
             available=current.available,guard=guard,out=out,geometry=remote,
             initial_parent_sha256=link.parent,deadline_ns=link.native.limit,ground_z_m=ground_z_m)
    bound=app.start()
    parent=None;parts=REST;permit=None;pages=[];issued=set();seen=set()
    native=link.native
    for i in range(3):
        guard()
        need(type(bound) is int and now()<bound<=native.limit and remote.state=='reserved','reservation deadline')
        native.parent=link.parent;native.permit=permit;native.deadline=bound
        save('before%d.json'%i,dict(slot=i,parts=parts,parent=link.parent,permit=permit,mono=now()))
        f=receive(link,i,parts)
        need(native.note['stream']==f.stream_sha256,'sim/host payment mismatch')
        r={k:getattr(f,k) for k in ('i','run_id','start_ns','end_ns','parent_sha256',
                'stream_sha256','command_sha256','cloud_sha256','start_gear','gear')}
        r.update(source_kind='native_live',callback_ns=native.note['callback_ns'],
                 published_ns=native.note['published_ns'],rx_ns=native.rx)
        r['source_receipt_sha256']=digest(['G3-receipt',startup_sha256,native.mac,r])
        paid=dict(frame=f.metadata(),n=len(f.points),receipt=r,mac=native.mac,dispatch=native.mark)
        save('paid%d.json'%i,paid)
        current.active=(f,dict(r))
        try:
            ans=app.page(f,receipt=dict(r),final=(i==2))
            guard()
            parts=proposal(ans,i,parent)
            path=out/('record%d.json'%i)
            from hashlib import sha256
            need(path.is_file() and path.resolve()==path and path.stat().st_nlink==1 and
                 sha256(path.read_bytes()).hexdigest()==ans['record_sha256'],'missing I89 record')
            need(remote.n==i+1 and remote.state==('reserved' if parts else 'horizon' if i==2 else 'ready'),
                 'session did not confirm unique payment')
            need(ans['page_sha256'] not in seen and ans['record_sha256'] not in seen,'stale evidence')
            parent=ans['page_sha256'];seen.update([parent,ans['record_sha256']])
            if parts:
                bound=ans['before_mono_ns']
                permit=ans['permit_sha256']
                need(permit not in issued,'permit replay')
                issued.add(permit)
            pages.append(dict(**paid,answer=ans,integrated_ns=now()))
            save('page%d.json'%i,pages[-1])
        finally:current.active=None
        if parts is None:break
    stop=native.finish()
    guard()
    return dict(pages=pages,stop=stop,initial=native.initial,frames=link.i,ns=link.i*T,
                outcome=pages[-1]['answer']['mode'],return_status='not_defined')
