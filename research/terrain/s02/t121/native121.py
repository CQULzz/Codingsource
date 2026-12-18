"""T121/1, for a separately authorized single Indoor P106 arm. No launcher or approvals."""
from types import MappingProxyType as Proxy
from time import monotonic_ns as clock
from hashlib import sha256
from ..t119 import gpu119, cuda119 as G, contract119 as C
from . import mapper121 as M
from ..t120 import rules120 as R
MODE='BV-native-world4cm-row-HT8/1'
P=R.P
need=C.need

def open121(*,scope106,grant_sha,allocation,source_root,profile,custody,device=0):
    s=scope106
    need(type(s) is P.Scope106 and type(device) is int and device==0 and
         type(allocation) is int and 0<allocation<=58081,'P106 Indoor GPU domain')
    P.name(s.run);P.name(s.arm)
    for h in s[2:-1]:C.pin(h)
    C.pin(grant_sha)
    need(s.startup!=P.OLD_PROFILE and s.run not in ('c73g3_a01','BS1_INDOOR_01')
         and type(s.wall_ns) is int and clock()<s.wall_ns,'retired or expired')
    G.exact(profile,C.PROFILE)
    M.verify_fusion()
    src=G.sources119(source_root)
    for name in ('begin121','guard','append','intake121','observe121','request','debit',
                 'asset','commit','current'):
        need(callable(getattr(custody,name,None)),'missing custody '+name)
    scope=(MODE,device,s.run,grant_sha,s.session,allocation,3)
    pins=tuple(G.PINS.items())+(('t121/fusion121.py',M.FUSION),)
    # External officer locks the whole new source closure, pristine GPU state, stream,
    # P106 setup and process before use. Session equality alone is never that proof.
    need(s.session!=grant_sha and C.pin(custody.begin121(scope,s,pins,C.PROFILE,C.AUX,
          C.MODEL,C.WEIGHT,('indoor','map',(0.,0.),0.)))==s.session,'unbound session')
    return _Arm121(src,profile,custody,scope,s)

class _Arm121(gpu119._Arm):
    def __init__(self,src,profile,owner,scope,s):
        self.native_scope=s
        self.feed=self.applied=None
        self.mixed=set()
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
        self.cp,self.np,self.torch=cp,np,torch
        R.release120(str(cp.__version__),str(torch.__version__))
        need(str(torch.version.cuda).startswith('12.') and
             12000<=int(cp.cuda.runtime.runtimeGetVersion())<13000,'CUDA 12.x builds')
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
        self.mapper=M.make_mapper(src,profile,aux,cp,np)
        self.kernels=G.context_module(cp,src)
        self._device()
        cp.cuda.runtime.deviceSynchronize()
        self._event('mapper_ready',(begin,clock(),G.KERNELS,G.CTX,C.AUX))
        self.phase='unbound'

    def bind(self,*,link,current,evidence):
        state,self.phase=self.phase,'fault'
        need(state=='unbound' and self.feed is None,'second feed')
        self.feed=P.Feed106(self.native_scope,link=link,current=current,
                             evidence=evidence,push_map=self.push_map)
        self.phase='await_frame'
        return self.feed

    def ingest(self,*a,**kw):
        raise ValueError('P106.append only, never use T119.ingest')

    def push_map(self,batch,*,deadline_ns):
        start=clock()
        state,self.phase=self.phase,'fault'
        f=self.feed
        need(state=='await_frame' and f is not None and f.phase=='busy' and f.index==self.i
             and f.old is self.applied and f.scope is self.native_scope
             and type(deadline_ns) is int and start<deadline_ns<=f.scope.wall_ns,'not P106 intake')
        R.check_batch(batch,f.scope,self.i,f.old)
        self.previous,self.last=self.last,None
        if hasattr(self,'timing'):del self.timing
        self._guard('before_frame')
        old=self.previous
        parent=old.token if old is not None else None
        # Same original active frame already checked at commit by Feed106. Never obtain
        # a second frame/table. Intake metadata and visits refer to this physical payment.
        stream,cmd,rec,received,paid,earlier=self.owner.intake121(self.scope,batch.source,
                                                 batch.cloud_sha,parent,deadline_ns)
        C.pin(stream);C.pin(cmd);C.pin(rec)
        need(type(received) is int and getattr(self,'last_received',0)<received<=start and
             type(earlier) is int and type(paid) is frozenset and all(C.xy(q)==q for q in paid)
             and (self.stream is None or stream!=self.stream),'source or visits')
        expected=P.W.digest([f.parent,f.scope.run,self.i,cmd,batch.cloud_sha,batch.start_pose,
                             batch.end_pose,batch.entity_pose,batch.start_gear,batch.gear])
        need(stream==expected and f.parent==(self.stream if self.i else P.initial(f.scope.run))
             and batch.start_pose==self.pose and batch.start_gear==self.gear,'source chain')
        self.stream=stream
        self.timing=(self.i,batch.begin_ns,batch.end_ns,received,
                     min(earlier,deadline_ns,received+C.AGE))
        self.last_received=received
        self._guard('registered')
        cols=P.gpu_columns106(batch,np=self.np,cp=self.cp)
        result=self._timed('fusion_context',lambda:M.map121(self.cp,self.np,self.mapper,
                                                             self.kernels,batch,cols))
        low,raw,fresh,measured,stamps,hit_hard,map_hard,ctx,tensor,stats,renew,certain,mixed=result
        for q in renew:
            if q in certain:self._exact[q]=batch.begin_ns
            else:self._exact.pop(q,None)
        self.mixed.update(mixed)
        same=frozenset(q for q in measured if self._exact.get(q)==stamps[q])
        risk=old.risk if old else frozenset()
        visited=paid|(old.material.visited if old else frozenset())
        veto=map_hard|hit_hard|(old.material.veto if old else frozenset())
        # Only current support and original quality/context determine payable windows.
        # Source attribution is not a second filter on the book.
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
        bind=(self.scope,self.i,stream,parent,cmd,rec,self.timing,batch.cloud_sha,
              batch.start_pose,batch.end_pose,batch.gear,batch.body_z,
              self.native_scope,batch.source,batch.previous_version,batch.previous_state)
        layers=tuple(tuple(sorted(s)) for s in (raw,fresh,measured,direct,visited,hit_hard,
                   map_hard,veto,zone,ctx,scorable,risk,renew,certain,same,mixed,self.mixed))
        src=tuple(sorted(stamps.items()))
        token=C.digest('material121',bind,low,layers,src,tid)
        freeze=self._event('freeze121',(bind,token,low,stats,layers,src,tid,self.remaining),payload)
        # Same row order as the retained source. Maps and diagnostics are available to
        # custody only. An in-process hash is not a kernel witness or a payment.
        traces=[]
        for name,block in zip(('xyz_local','noise','cell','flags'),
                              self.mapper.deterministic_fusion.audit120[:4],strict=True):
            host=block.get()
            traces.append(self._event('trace121',(batch.source,name,host.dtype.str,
                 tuple(host.shape)),host.tobytes(order='C')))
        for name,block in zip(('world_xy','ray_event','ray_bin','ray_upper','ray_decrement','ray_inflation'),
                              self.mapper.deterministic_fusion.audit121,strict=True):
            host=block.get()
            traces.append(self._event('trace121',(batch.source,name,host.dtype.str,
                 tuple(host.shape)),host.tobytes(order='C')))
        self._guard('material')
        self.cp.cuda.runtime.deviceSynchronize()
        sync=clock()
        state_sha,layers_sha,kernel_ref=self.owner.observe121(self.scope,batch.source,
            batch.previous_state,token,freeze,tuple(traces),stats,start,sync,self.mapper,cols)
        for h in (state_sha,layers_sha,kernel_ref):C.pin(h)
        self._guard('evidence')
        self.pose,self.gear=batch.entity_pose,batch.gear
        ready=clock()
        C.time119(*self.timing[:4],ready,self.timing[4])
        self.material=C.Material(bind,token,low,(*batch.end_pose,batch.gear),raw,fresh,measured,
             Proxy(stamps),same,direct,visited,direct-visited,veto,hit_hard,map_hard,zone,ctx,
             scorable,risk,tid,ready)
        out=P.Applied106(batch.source,batch.generation,self.i,batch.count,len(batch.rows),
              batch.cloud_sha,batch.previous_version,batch.previous_state,state_sha,
              token,layers_sha,kernel_ref,start,sync,ready)
        self.applied=out
        self.phase='await_feed_commit'
        return out

    def _active(self,i):
        f=self.feed
        need(f.old is self.applied and f.phase==('terminal' if i==2 else 'open')
             and f.index==i+1 and f.parent==self.stream and f.current.active is not None
             and f.current.active[0].stream_sha256==self.stream
             and f.current.available(self.timing[2]) is True,'P106 no longer current')
        C.time119(*self.timing[:4],clock(),self.timing[4])

    def material121(self,out,*,deadline_ns):
        state,self.phase=self.phase,'fault'
        need(state=='await_feed_commit' and out is self.applied and
             type(deadline_ns) is int and deadline_ns==self.feed.limit and
             self.feed.archive[-1][2] is out and out.version==self.material.token,'unconfirmed map')
        self._active(self.i)
        self._guard('map_confirmed')
        self.phase='material'
        return self.material

    def publish(self,m,*,mandatory,words,enumeration_sha):
        try:
            self._active(self.i)
            page=super().publish(m,mandatory=mandatory,words=words,enumeration_sha=enumeration_sha)
            self._active(self.i-1)
            return page
        except BaseException:
            self.phase='fault'
            raise

    def _current(self,page,token,now_ns):
        super()._current(page,token,now_ns)
        self._active(self.i-1)

    def fields125(self,page,*,token,now_ns):
        self._current(page,token,now_ns)
        fields=R.projection(page)
        self._current(page,token,now_ns)
        return fields
