"""T119/1. One trusted native arm. No main, no local grant, no fallback.
The future supervisor owns verify/guard/payment and the independent device trace.
No module imports a device library before the signed begin callback.
"""
from time import monotonic_ns as clock
from hashlib import sha256
from types import MappingProxyType as Proxy
from . import contract119 as C
from . import cuda119 as G
need=C.need

def open119(*,kind,device,run_id,grant_sha,allocation,horizon,source_root,profile,custody):
    """Call once in an externally isolated, newly granted process. No default approval."""
    C.mode119(kind,device)
    C.pin(grant_sha)
    need(type(run_id) is str and run_id and type(allocation) is int and 0<allocation<=58081
         and type(horizon) is int and horizon>0,'run, total windows and packet horizon')
    G.exact(profile,C.PROFILE)
    src=G.sources119(source_root)
    for name in ('begin','guard','append','sensor','request','debit','asset','commit','current'):
        need(callable(getattr(custody,name,None)),'required external '+name)
    session=C.pin(custody.begin(kind,device,run_id,grant_sha,allocation,horizon,
                                tuple(G.PINS.items()),C.PROFILE,C.AUX,C.MODEL,C.WEIGHT,
                                ('indoor','map',(0.,0.),0.)))
    need(session!=grant_sha,'session distinct from grant')
    return _Arm(src,profile,custody,(kind,device,run_id,grant_sha,session,allocation,horizon))

class _Arm:
    def __init__(self,src,profile,owner,scope):
        self.owner,self.scope,self.src=owner,scope,src
        self.remaining,self.horizon=scope[-2:]
        self.i=self.seq=0
        self._exact={}
        self.phase='fault'
        self.previous=self.last=self.stream=self.net=self.material=None
        self.pose=(0.,0.,0.);self.gear=0
        self._guard('before_cuda')
        begin=clock()
        import cupy as cp
        import numpy as np
        import torch
        from research.terrain.s02.t70 import binding70
        self.cp,self.np,self.torch,self.binding=cp,np,torch,binding70
        need(torch.version.cuda and torch.cuda.is_available() and not getattr(torch.version,'hip',None)
             and cp.cuda.runtime.getDeviceCount()==torch.cuda.device_count()==1
             and not getattr(cp.cuda.runtime,'is_hip',False),'isolated CUDA device required')
        self.device=torch.device('cuda',0)
        self._device()
        # One approved stream. Leave global process precision settings to its signed launcher.
        need(not torch.backends.cudnn.allow_tf32 and not torch.backends.cuda.matmul.allow_tf32
             and not torch.backends.cudnn.benchmark and torch.backends.cudnn.deterministic
             and torch.get_default_dtype()==torch.float32,'FP32 runtime')
        self._event('runtime',(begin,clock(),str(cp.__version__),str(torch.__version__),
            str(torch.version.cuda),int(cp.cuda.runtime.runtimeGetVersion()),
            int(cp.cuda.runtime.driverGetVersion()),torch.cuda.get_device_name(0),
            tuple(torch.cuda.get_device_capability(0)),tuple(G.PINS.items())))
        self._guard('mapper_init')
        aux=self.owner.asset(scope,'map_filter',C.AUX)
        self.mapper=G.make_mapper(src,profile,aux,cp,np)
        self.kernels=G.context_module(cp,src)
        self._device()
        cp.cuda.runtime.deviceSynchronize()
        self._event('mapper_ready',(begin,clock(),G.KERNELS,G.CTX,C.AUX))
        self.phase='await_frame'

    def _device(self):
        t,cp=self.torch,self.cp
        need(t.cuda.current_device()==cp.cuda.runtime.getDevice()==0 and
             t.cuda.get_device_capability(0)==(8,7) and cp.cuda.Device(0).compute_capability=='87'
             and cp.cuda.get_current_stream().ptr==t.cuda.current_stream(0).cuda_stream
             and not t.backends.cudnn.allow_tf32 and not t.backends.cuda.matmul.allow_tf32
             and not t.backends.cudnn.benchmark and t.backends.cudnn.deterministic
             and not t.is_autocast_enabled(),'GPU0 sm87, common stream, FP32')
        if hasattr(self,'mapper'):
            need(tuple(self.mapper.deterministic_fusion.kernels)==G.KERNELS and
                 len(self.kernels)==len(G.CTX),'missing CUDA graph')
            for a in (self.mapper.elevation_map,self.mapper.normal_map,self.mapper.new_map,
                      self.mapper.observation_stamps):
                need(isinstance(a,cp.ndarray) and a.device.id==0,'mapper off device')

    def _guard(self,step):
        # External guard must independently enforce process identity, environment,
        # reservation, cooling, memory and actual paused simulator clock.
        need(self.owner.guard(self.scope,self.i,step,self.stream) is True,'supervisor stop')
        if hasattr(self,'timing'):C.time119(*self.timing[:4],clock(),self.timing[4])

    def _event(self,label,items,blob=b''):
        need(type(blob) is bytes,'private raw bytes')
        rec=self.owner.append(self.scope,self.i,self.seq,label,clock(),items,blob)
        self.seq+=1
        return C.pin(rec)

    def _timed(self,name,call):
        self._guard('before_'+name);self._device()
        t=self.torch
        t.cuda.synchronize(0)
        start=t.cuda.Event(enable_timing=True);end=t.cuda.Event(enable_timing=True)
        b=clock();start.record()
        out=call()
        end.record();submitted=clock()
        end.synchronize();t.cuda.synchronize(0)
        e=clock()
        self._device()
        self._event('timed',(name,b,submitted,e,float(start.elapsed_time(end))))
        self._guard('after_'+name)
        return out

    def ingest(self,f,*,parts,gear):
        """One paid Frame56, explicit expected command (including the initial REST)."""
        state,self.phase=self.phase,'fault'
        need(state=='await_frame' and self.i<self.horizon,'spent or no frame')
        self.previous,self.last=self.last,None
        if hasattr(self,'timing'):del self.timing
        self._guard('before_frame')
        b=self.binding
        stream,cmd=b.validate(f,kind='native_live',run_id=self.scope[2],i=self.i,
               last_pose=self.pose,last_gear=self.gear,prev_stream=self.stream,parts=parts,gear=gear)
        if not self.i:need(f.start_pose==(0.,0.,0.) and f.start_gear==0,'fixed Indoor root')
        need(f.received_mono_ns>getattr(self,'last_received',0),'out-of-order reception')
        parent=self.previous.token if self.previous is not None else None
        # The custodian verifies physical receipt and actually swept cells, not nominal poses.
        rec,deadline,paid=self.owner.sensor(self.scope,f,stream,cmd,parent)
        C.pin(rec)
        need(type(deadline) is int and type(paid) is frozenset
             and all(C.xy(q)==q for q in paid),'no authenticated visit set')
        self.stream=stream
        self.timing=(self.i,f.start_ns,f.end_ns,f.received_mono_ns,
                     min(deadline,f.received_mono_ns+C.AGE))
        self._guard('registered')
        self.last_received=f.received_mono_ns
        d,local,err=b.frames(f)
        result=self._timed('fusion_context',lambda:G.map119(self.cp,self.np,self.mapper,
                                                             self.kernels,f,d,local))
        low,raw,fresh,measured,stamps,hit_hard,map_hard,ctx,tensor,stats,renew,certain=result
        need(b.array_id(f.points)==f.cloud_sha256,'input changed')
        for q in renew:
            if q in certain:self._exact[q]=f.start_ns
            else:self._exact.pop(q,None)
        same=frozenset(q for q in measured if self._exact.get(q)==stamps[q])
        old=self.previous
        risk=old.risk if old else frozenset()
        visited=paid|(old.material.visited if old else frozenset())
        veto=map_hard|hit_hard|(old.material.veto if old else frozenset())
        direct=measured-veto
        scorable=direct&ctx
        zone=frozenset((x,y) for x in range(max(-74,low[0]),min(75,low[0]+241))
                       for y in range(max(-74,low[1]),min(75,low[1]+241)) if C.inside((x,y)))
        if tensor is None:
            need(not scorable,'support without tensor')
            self.tensor=None;payload=b'';tid=None
        else:
            t=self.torch
            need(isinstance(tensor,self.cp.ndarray) and tensor.device.id==0
                 and tensor.dtype==self.cp.float32 and tensor.shape==(291,291),'raw tensor')
            self.tensor=t.from_dlpack(tensor).contiguous()
            need(self.tensor.device==self.device and self.tensor.dtype==t.float32 and
                 bool(t.isfinite(self.tensor).all()),'DLPack source')
            payload=self.tensor.detach().cpu().numpy().tobytes()
            tid=sha256(payload).hexdigest()
        bind=(self.scope,self.i,stream,parent,cmd,rec,self.timing,f.cloud_sha256,
              f.start_pose,f.end_pose,gear,f.z)
        layers=tuple(tuple(sorted(s)) for s in (raw,fresh,measured,direct,visited,hit_hard,
                         map_hard,veto,zone,ctx,scorable,risk,renew,certain,same))
        src=tuple(sorted(stamps.items()))
        token=C.digest('material119',bind,low,layers,src,tid)
        self._event('freeze',(bind,token,low,err,stats,layers,src,tid,self.remaining),payload)
        self._guard('material')
        self.pose,self.gear=f.end_pose,gear
        self.material=C.Material(bind,token,low,(*self.pose,gear),raw,fresh,measured,
             Proxy(stamps),same,direct,visited,direct-visited,veto,hit_hard,map_hard,zone,ctx,
             scorable,risk,tid,clock())
        self.phase='material'
        return self.material

    def _load(self):
        self._guard('before_checkpoint')
        self._event('load.begin',(C.WEIGHT,C.MODEL))
        start=clock()
        blob=self.owner.asset(self.scope,'student',C.WEIGHT)
        read=clock()
        self.net=G.student119(self.torch,self.src,blob,self.device)
        self.torch.cuda.synchronize(0)
        self._event('loaded',(start,read,clock(),C.WEIGHT,C.MODEL,
                     tuple((k,str(a.dtype),tuple(a.shape)) for k,a in self.net.state_dict().items())))
        self._guard('after_checkpoint')

    def _forward(self,x,kind,pos):
        shape=tuple(x.shape)
        need(x.device==self.device and x.dtype==self.torch.float32 and x.is_contiguous(),
             'wrong operand')
        self._event('operand',(kind,pos,shape,'<f4'),x.detach().cpu().numpy().tobytes())
        result=self._timed(kind,lambda:G.predict119(self.torch,self.net,x,self.device))
        arr=result.detach().cpu().numpy()
        self._event('result',(kind,pos,tuple(arr.shape),'<f4'),arr.tobytes())
        rows=tuple(tuple(map(float,v)) for v in arr)
        for row in rows:C.channel119(row)
        return rows

    def _evaluate(self,windows,order_sha):
        if not windows:return {}
        need(self.tensor is not None and self.remaining>=len(windows),'no current full tensor or budget')
        before=self.remaining
        self.remaining-=len(windows)
        proof=C.pin(self.owner.debit(self.scope,self.i,order_sha,before,self.remaining))
        self._event('debit',(order_sha,before,self.remaining,proof))
        if self.net is None:self._load()
        out={}
        for pos in range(0,len(windows),8):
            batch=windows[pos:pos+8]
            x=self.torch.stack([self.tensor[C.crop(self.material.low,q)] for q in batch])[:,None].contiguous()
            values=self._forward(x,'ht',pos)
            for j,(q,v) in enumerate(zip(batch,values,strict=True)):
                if len(batch)>1 and min(abs(z-g) for z in v for g in (.5,.65))<=.0001:
                    single,=self._forward(x[j:j+1],'near',pos+j)
                    C.compare119(v,single)
                out[q]=v
        need(tuple(out)==windows,'incomplete book')
        return out

    def publish(self,m,*,mandatory,words,enumeration_sha):
        prior,self.phase=self.phase,'fault'
        need(prior=='material' and m is self.material,'not the current material')
        self._guard('before_order')
        terminal=self.i==self.horizon-1
        keys,windows=C.order(mandatory,words,m.scorable,self.remaining,terminal)
        # A hash supplied by a planner is insufficient. Match its literal, unfiltered
        # order and root to the custodian's independently sealed, same-version book.
        rid=C.digest('request119',m.token,C.pin(enumeration_sha),mandatory,words,keys,windows,terminal)
        req=C.pin(self.owner.request(self.scope,m,rid,enumeration_sha,mandatory,words,windows,terminal))
        self._event('order',(m.token,rid,req,enumeration_sha,mandatory,words,windows,self.remaining,terminal))
        self._guard('debit_allowed')
        start=clock()
        vv=self._evaluate(windows,rid)
        self.torch.cuda.synchronize(0)
        if self.tensor is not None:
            need(sha256(self.tensor.detach().cpu().numpy().tobytes()).hexdigest()==m.tensor_sha,
                 'crop parent changed')
        new=C.low_bits(vv)
        risk=m.history|new
        delta=C.change(self.previous,m,vv,keys)
        token=C.digest('published119',m.token,rid,tuple(vv.items()),tuple(sorted(risk)),self.remaining)
        end=clock()
        need(token!=m.token,'same publication')
        tail=self._event('export',(rid,start,end,token,tuple(vv.items()),tuple(sorted(risk)),
                                    self.remaining,delta[3:]))
        self._guard('pre_commit')
        receipt=C.pin(self.owner.commit(self.scope,self.i,m.token,rid,token,tail,self.remaining))
        self._guard('delivered')
        stamp=clock()
        C.time119(*self.timing[:4],stamp,self.timing[4])
        page=C.Page(m,token,rid,keys,windows,Proxy(vv),risk,new-m.history,*delta,receipt,stamp,terminal)
        self.tensor=None
        self.i+=1
        self.last=page
        self.phase='closed' if terminal else 'await_frame'
        return page

    def read(self,page,key,*,token,now_ns):
        self._current(page,token,now_ns)
        need(key in page.readers,'not a current reader')
        return C.status(page,key)

    def segment(self,page,body,keys,*,token,now_ns):
        self._current(page,token,now_ns)
        result=C.segment119(page,body,keys)
        self._current(page,token,now_ns)
        return result

    def _current(self,page,token,now_ns):
        need(self.phase=='await_frame' and self.last is page and not page.terminal
             and page.token==C.pin(token) and type(now_ns) is int
             and now_ns==self.timing[2],'retired, foreign, not a reader, or terminal')
        C.time119(*self.timing[:4],clock(),self.timing[4])
        need(self.owner.current(self.scope,page.material.binding,token,page.receipt,now_ns) is True,
             'not current')
        C.time119(*self.timing[:4],clock(),self.timing[4])
