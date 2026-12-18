"""One map-only consumer of the live P106 callback. No main, launcher or issuer."""
from hashlib import sha256
from math import isfinite
from pathlib import Path
from time import monotonic_ns as clock
import os
import sys

W = Path('/mnt/data/lzz/Orin/workspace')
ROOT = W / 'source/home/lzz'
B = W / 'build/leader/s02/bv-gpu'
SITE = B / 'env/lib/python3.10/site-packages'
ORIGINS = {
    'research.terrain.s02.t119.contract119': '9680d7a6397ecdaf178985573bd974e0e00dccebe034680a4fad4d9810a72017',
    'research.terrain.s02.t119.cuda119': 'e08aac555159ee1cacd0e7aaa2a33b77499779a07f48854f026d75440cf4418c',
    'research.terrain.s02.t120.rules120': '9518abeaca53fcf869511475bb8e921b3457e63a2eaca0383270351295a5ca8b',
    'research.terrain.s02.t121.mapper121': '7667e8b47089d4194447275a4b3fafb12781eae3fcf14a4f7959cb9df36aaa25',
    'research.sim.s02.p106.native106': '7ab4516c0447f46d8892c09a06c17f57ac567100099d869245ff84002c2b9c77',
}
TRACES = ('xyz_local','noise','cell','flags','world_xy','ray_event','ray_bin',
          'ray_upper','ray_decrement','ray_inflation')
LAYERS = ('elevation_map','normal_map','new_map','observation_stamps','last_bins')


def need(ok, why):
    if not ok:
        raise ValueError('first map: ' + why)


def digest(raw):
    return sha256(raw).hexdigest()


def fixed(path, pin):
    need(path.is_absolute() and path.resolve(strict=True) == path and path.is_file(), 'origin')
    raw = path.read_bytes()
    need(digest(raw) == pin, 'changed ' + str(path))
    return raw


class _NoTorch:
    @staticmethod
    def find_spec(fullname, path=None, target=None):
        if fullname.partition('.')[0] in ('torch','torchvision','torchaudio'):
            raise ModuleNotFoundError('map-only domain', name=fullname)
        return None


def candidate_site():
    """In the admitted cold worker only, before project imports. No CUDA call here."""
    import runpy
    need(not any(k.partition('.')[0] in ('cupy','torch','numpy','cupy_backends')
                 for k in sys.modules) and _NoTorch not in sys.meta_path, 'not cold')
    fixed(B/'CANDIDATE.sha256','913bab7a5e462d4853bd617743df2479a33745adc0712f7c4f5dfe1f3abe191b')
    fixed(B/'CANDIDATE.json','9d5f5cd7c6aede32134a89fe46adf46161870a4bf06b6f60063356e3ee8600fa')
    desc = B/'candidate_env.py'
    fixed(desc,'7e146db6978a3c5f942cebd4549ff6f95b919c0f475ee12d7639c39597ffe7bd')
    info = runpy.run_path(str(desc))
    need(os.environ.get('CUDA_VISIBLE_DEVICES') == '0', 'not masked')
    info['admit_site']()
    sys.meta_path.insert(0, _NoTorch)


def _module(name):
    # The outer locked importer owns dependencies. Never add a working tree to sys.path.
    mod = sys.modules[name]
    path = W / (name.replace('.','/') + '.py')
    need(mod.__name__ == name and mod.__file__ == str(path), 'project import')
    fixed(path, ORIGINS[name])
    return mod


def _sources(g):
    keys = (g.BASE+'elevation_mapping.py', g.BASE+'deterministic_fusion.py',
            g.BASE+'kernels/custom_kernels.py', g.BASE+'traversability_filter.py',
            g.BRIDGE+'cuda_ht_context.py')
    return {k: fixed(ROOT/k, g.PINS[k]) for k in keys}


def _address(cp, a):
    need(isinstance(a,cp.ndarray) and a.device.id == 0 and (not a.size or a.data.ptr > 0),
         'foreign allocation')
    return (int(a.data.ptr), a.dtype.str, tuple(a.shape), tuple(a.strides), int(a.device.id))


def bind(*, scope106, link, current, custody, profile):
    """Caller provides the independently admitted map-only custody, never Custody125.

    Bind exactly once before the first physical scan. The only public operation on
    the result is its call after physical commit. It cannot issue an action.
    """
    C,G,R,M,P = (_module(k) for k in ORIGINS)
    s = scope106
    need(R.P is P and R.C is C and M.KERNELS == G.KERNELS and M.PINS is G.PINS,
         'mixed source generations')
    need(type(s) is P.Scope106 and s.run not in ('c73g3_a01','BS1_INDOOR_01')
         and s.startup != P.OLD_PROFILE and current.active is None
         and s.startup == current.profile and s.wall_ns > clock(), 'not fresh Indoor')
    P.name(s.run); P.name(s.arm)
    for item in s[2:-1]:
        C.pin(item)
    for fn in ('guard','asset','append','bound','paid','applied','intake121','observe121'):
        need(callable(getattr(custody,fn,None)), 'missing external ' + fn)
    need(sys.byteorder == 'little' and _NoTorch in sys.meta_path and
         'cupy' not in sys.modules and 'torch' not in sys.modules, 'cold CuPy only')
    G.exact(profile,C.PROFILE)
    M.verify_fusion()
    obj = _First(C,G,R,M,P,s,custody,current)
    obj.initialize(_sources(G),profile)
    obj.feed = P.Feed106(s, link=link, current=current, evidence=custody, push_map=obj.push)
    obj.state = 'bound'
    return obj.once


class _First:
    def __init__(self,C,G,R,M,P,s,owner,current):
        self.C,self.G,self.R,self.M,self.P = C,G,R,M,P
        self.s,self.owner,self.current = s,owner,current
        self.seq,self.state,self.limit,self.stream = 0,'opening',s.wall_ns,None
        self.refs = set()

    def guard(self, stage):
        need(self.owner.guard(self.s,0,stage,self.stream) is True and clock() < self.limit,
             'external guard or deadline')
        need(_NoTorch in sys.meta_path and not any(k.partition('.')[0]=='torch' for k in sys.modules),
             'Torch imported in map-only component')

    def record(self, label, info, blob=b''):
        need(type(blob) is bytes and clock() < self.limit, 'late submission')
        ref = self.C.pin(self.owner.append(self.s,0,self.seq,label,clock(),info,blob))
        need(ref not in self.refs and clock() < self.limit, 'late or duplicate original')
        self.seq += 1
        self.refs.add(ref)
        return ref

    def device(self):
        cp = self.cp
        stream = cp.cuda.get_current_stream()
        need(cp.cuda.runtime.getDevice()==0 and cp.cuda.Device(0).compute_capability=='87'
             and int(stream.ptr)==self.ptr, 'device or stream changed')
        return stream

    def initialize(self,src,profile):
        self.guard('before_cuda')
        started = clock()
        import cupy as cp
        import numpy as np
        self.cp,self.np = cp,np
        need(cp.__version__=='12.3.0' and np.__version__=='1.26.4'
             and cp.__file__==str(SITE/'cupy/__init__.py')
             and np.__file__==str(SITE/'numpy/__init__.py')
             and not cp.cuda.runtime.is_hip and cp.cuda.runtime.getDeviceCount()==1,
             'candidate mismatch')
        api = cp.cuda.runtime
        runtime,driver = int(api.runtimeGetVersion()),int(api.driverGetVersion())
        need(12000<=runtime<13000 and driver>0, 'CUDA runtime')
        self.ptr = int(cp.cuda.get_current_stream().ptr)
        self.device()
        self.record('runtime.cupy',(started,clock(),cp.__version__,np.__version__,runtime,driver,
                   self.ptr,tuple((k,self.G.PINS[k]) for k in src),self.M.FUSION,self.C.PROFILE))
        self.guard('mapper_init')
        aux = self.owner.asset(self.s,'map_filter',self.C.AUX)
        self.mapper = self.M.make_mapper(src,profile,self.G.exact(aux,self.C.AUX),cp,np)
        self.kernels = self.G.context_module(cp,src)
        self.device()
        api.deviceSynchronize()
        need(tuple(self.mapper.deterministic_fusion.kernels)==self.G.KERNELS
             and len(self.kernels)==len(self.G.CTX), 'wrong map implementation')
        self.record('mapper_ready.cupy',(started,clock(),self.G.KERNELS,self.G.CTX,self.C.AUX))

    def timed(self, name, run):
        self.guard('before_'+name)
        cp = self.cp
        stream = self.device()
        a,b = cp.cuda.Event(),cp.cuda.Event()
        begin = clock()
        a.record(stream)
        answer = run()
        b.record(self.device())
        submitted = clock()
        b.synchronize()
        cp.cuda.runtime.deviceSynchronize()
        end = clock()
        self.device()
        ms = float(cp.cuda.get_elapsed_time(a,b))
        need(isfinite(ms) and ms>=0, 'invalid CUDA event interval')
        self.record('timed.cupy',(self.epoch,self.ptr,name,begin,submitted,end,ms))
        self.guard('after_'+name)
        return answer

    def once(self, frame, *, receipt, order):
        old,self.state = self.state,'spent'
        need(old=='bound' and self.feed.index==0 and self.feed.old is None
             and self.current.active is not None and self.current.active[0] is frame,
             'first active commit only')
        self.frame,self.receipt = frame,receipt
        self.state = 'intake'
        try:
            out,limit = self.feed.append(frame,receipt=receipt,order=order)
            need(self.state=='observed' and self.feed.archive[-1][2] is out
                 and self.feed.index==1 and self.feed.old is out and self.feed.parent==self.stream
                 and self.current.active[0] is frame and self.current.available(frame.end_ns) is True
                 and clock()<self.limit<=limit, 'wrong map publication')
            self.guard('map_confirmed')
            return out,limit
        finally:
            self.state = 'spent'

    def push(self,batch,*,deadline_ns):
        began = clock()
        prior,self.state = self.state,'spent'
        f = self.feed
        s = self.s
        C,P,cp,np = self.C,self.P,self.cp,self.np
        need(prior=='intake' and f.phase=='busy' and f.index==0 and f.old is None
             and f.scope is s and f.parent==P.initial(s.run) and type(deadline_ns) is int
             and began<deadline_ns<=s.wall_ns, 'outside first P106 callback')
        self.R.check_batch(batch,s,0,None)
        self.limit = deadline_ns
        self.guard('before_frame')
        stream,cmd,rec,received,paid,earlier = self.owner.intake121(
            s,batch.source,batch.cloud_sha,None,deadline_ns)
        need(C.pin(stream)==self.frame.stream_sha256 and C.pin(cmd)==self.frame.command_sha256
             and C.pin(rec)==self.receipt['source_receipt_sha256'] and
             type(received) is int and received==self.frame.received_mono_ns<=began and
             type(earlier) is int and type(paid) is frozenset and all(C.xy(q)==q for q in paid)
             and stream==P.W.digest([f.parent,s.run,0,cmd,batch.cloud_sha,batch.start_pose,
                  batch.end_pose,batch.entity_pose,batch.start_gear,batch.gear]), 'unlinked intake')
        self.stream = stream
        self.limit = min(earlier,deadline_ns,received+C.AGE)
        C.time119(0,batch.begin_ns,batch.end_ns,received,clock(),self.limit)
        self.epoch = (s.generation,0,batch.source,batch.cloud_sha,batch.previous_version)
        self.guard('registered')
        cols = self.timed('columns',lambda:P.gpu_columns106(batch,np=np,cp=cp))
        self.record('columns.cupy',(self.epoch,tuple((n,_address(cp,a)) for n,a in cols.items())))
        result = self.timed('fusion_context',lambda:self.M.map121(
            cp,np,self.mapper,self.kernels,batch,cols))
        return self.freeze(batch,cols,result,began,paid,received,cmd,rec)

    def freeze(self,batch,cols,result,began,paid,received,cmd,rec):
        cp,np,C,P,s,m = self.cp,self.np,self.C,self.P,self.s,self.mapper
        low,raw,fresh,measured,stamps,hit_hard,map_hard,ctx,tensor,stats,renew,certain,mixed = result
        need(len(stats)==9 and stats[8]==(0,0) and low==(-120,-120) and stats[5]==(0,0)
             and stats[6]==0 and not mixed and type(stats[7]) is int and 0<=stats[7]<=71*batch.count,
             'first chart or event count')
        need(fresh==raw==frozenset(stamps) and measured<=raw and certain<=renew
             and all(x==0 for x in stamps.values()), 'first source attribution')
        veto = map_hard|hit_hard
        direct = measured-veto
        scorable = direct&ctx
        need(not scorable or tensor is not None, 'missing context tensor')
        # Getter copies the current published field. No second update or reconstructed heights.
        height = m.get_elevation()
        var = m.get_variance()
        valid = m.elevation_map[2,1:-1,1:-1] > .5
        need(height.shape==var.shape==valid.shape==(291,291) and
             height.dtype==var.dtype==cp.float32 and bool(cp.array_equal(cp.isfinite(height),valid))
             and bool(cp.all(cp.isfinite(var)&(var>=0))), 'invalid published grid')
        if tensor is not None:
            need(tensor.shape==(291,291) and tensor.dtype==cp.float32 and
                 bool(cp.isfinite(tensor).all()), 'invalid CuPy context')
        self.device()
        need(cols['storage'].get().tobytes(order='C')==batch.rows, 'different GPU upload')
        arrays = [(k,getattr(m,k)) for k in LAYERS]
        arrays.extend((('height_xy',height),('variance_xy',var),('valid_xy',valid)))
        if tensor is not None:
            arrays.append(('context_negxy',tensor))
        snapshots = []
        for name,a in arrays:
            ainfo = _address(cp,a)
            start = clock()
            host = a.get()
            stop = clock()
            need(host.dtype.str==ainfo[1] and tuple(host.shape)==ainfo[2], 'layer readback')
            if name=='valid_xy':
                # Check only address correspondence of the retained mask, never recompute terrain.
                ids = np.argwhere(host[25:-25,25:-25])
                need(raw==frozenset((int(x)-120,int(y)-120) for x,y in ids), 'published axes')
            data = host.tobytes(order='C')
            event = (self.epoch,name,ainfo,start,stop,digest(data))
            snapshots.append((name,event[-1],self.record('layer.cupy',event,data)))
        # All these sets are for the observer only. There is no licence to plan.
        groups = tuple(tuple(sorted(z)) for z in
                       (raw,fresh,measured,hit_hard,map_hard,veto,direct,paid,direct-paid,
                        ctx,scorable,renew,certain,mixed))
        bind = (s,self.epoch,self.stream,cmd,rec,received,self.limit,batch.previous_state,
                batch.begin_ns,batch.end_ns,batch.start_pose,batch.end_pose,batch.entity_pose,
                batch.body_z,batch.start_gear,batch.gear,batch.effective,batch.count,len(batch.rows))
        fields = (bind,low,stats,groups,tuple(sorted(stamps.items())),tuple(snapshots))
        token = C.digest('cupy-map-only',*fields)
        freeze = self.record('freeze.cupy',(token,*fields))
        d = m.deterministic_fusion
        blocks = d.audit120[:4]+d.audit121
        n,r = batch.count,stats[7]
        abi = (('<f4',(n,3)),('<f4',(n,)),('<i4',(n,)),('<i4',(n,)),('<i4',(n,2)),
               ('<i8',(r,)),('<i4',(r,)),('<f4',(r,)),('<f4',(r,)),('<i4',(r,)))
        trace = []
        for name,a,spec in zip(TRACES,blocks,abi,strict=True):
            info = _address(cp,a)
            need(info[1:3]==spec, 'row or ray trace ABI')
            host = a.get()
            need((host.dtype.str,tuple(host.shape))==spec, 'trace readback')
            trace.append(self.record('trace.cupy',(self.epoch,token,name,info),host.tobytes(order='C')))
        self.guard('material')
        self.device()
        cp.cuda.runtime.deviceSynchronize()
        sync = clock()
        # Only an independently authenticated map observer can supply these originals.
        # Application-level events, expected names and a device id never issue a receipt.
        state,layers,kernel = self.owner.observe121(s,batch.source,batch.previous_state,token,
                                   freeze,tuple(trace),stats,began,sync,m,cols)
        for ref in (state,layers,kernel):
            C.pin(ref)
        need(kernel!=token and kernel not in self.refs, 'kernel evidence alias')
        self.device()
        self.guard('evidence')
        ready = clock()
        C.time119(0,batch.begin_ns,batch.end_ns,received,ready,self.limit)
        self.state = 'observed'
        return P.Applied106(batch.source,batch.generation,0,n,len(batch.rows),batch.cloud_sha,
                            None,batch.previous_state,state,token,layers,kernel,began,sync,ready)
