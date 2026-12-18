"""Application half of first-frame custody. No signer, launcher, model, or mock outside."""
from hashlib import sha256
from math import isfinite
from struct import calcsize
from time import monotonic_ns as clock
from typing import NamedTuple
import json,sys
from ..t119 import contract119 as C, cuda119 as G
from ..t120 import rules120 as R
from ..t121 import native121 as T
from .book122 import Batch122, manifest
P=T.P
need=C.need
INPUT='93c3806e5dda87699deeb1d6842e7967f10f1cad510a0d151f57f09c27698a09'
RELEASE='BV/T122/P106-first-map-HT8/1'
REGISTER=('indoor','map',(0.,0.),0.)
TRACES=('xyz_local','noise','cell','flags','world_xy','ray_event','ray_bin',
        'ray_upper','ray_decrement','ray_inflation')

class Reply122(NamedTuple):
    session:str
    ordinal:int
    previous:str
    kind:str
    request:str
    at_ns:int
    original:str              # immutable external record incl. value and independent evidence
    value:tuple

def digest(raw):return sha256(raw).hexdigest()

def literal(x):
    return json.dumps(x,allow_nan=False,sort_keys=True,separators=(',',':'),
                      ensure_ascii=True).encode('ascii')

def exact(a,b,msg):need(literal(a)==literal(b),msg)

def posint(t):return type(t) is int and t>0

def array_addr(a):
    return (int(a.data.ptr),a.dtype.str,tuple(a.shape),tuple(a.strides),int(a.device.id))

class Custody122:
    def __init__(self,s,grant,allocation,outside,link,current):
        need(type(s) is P.Scope106 and sys.byteorder=='little','P106 LE scope')
        need(type(allocation) is int and 0<allocation<=58081 and
             posint(s.wall_ns) and clock()<s.wall_ns,'horizon')
        need(callable(getattr(outside,'exchange',None)),'no independent receiver')
        self.s=s;self.cap=allocation;self.grant=C.pin(grant);self.ext=outside
        self.link=link;self.cur=current
        self.scope=(T.MODE,0,s.run,self.grant,s.session,allocation,3)
        self.limit=s.wall_ns
        self.previous=grant;self.ids={grant,s.session};self.n=self.last=self.seq=0
        self.state='new';self.book=None;self.journal=None
        self.traces=[];self.stream=None;self.filter_ref=None
        self.stage=None;self.events=[]
    def call(self,kind,info,blob=b''):
        # Only a live, separately approved, authenticated channel can implement exchange.
        # These are correlation checks, not authentication by a caller-provided digest.
        need(type(blob) is bytes and self.state!='failed','closed')
        packet=literal((RELEASE,self.s,self.n,self.previous,kind,info,len(blob),digest(blob)))
        start=clock()
        need(self.last<=start<self.limit,'expired request')
        r=self.ext.exchange(packet,blob)
        end=clock()
        need(type(r) is Reply122 and type(r.ordinal) is int and r.ordinal==self.n and
             r.session==self.s.session and r.previous==self.previous and r.kind==kind and
             r.request==digest(packet) and posint(r.at_ns) and start<=r.at_ns<=end<self.limit
             and C.pin(r.original) not in self.ids and type(r.value) is tuple,'foreign evidence')
        self.last=end;self.n+=1;self.previous=r.original;self.ids.add(r.original)
        return r
    def ack(self,kind,info,blob=b''):
        r=self.call(kind,info,blob)
        need(r.value==(),'unexpected evidence type')
        return r.original
    def begin121(self,scope,s,pins,profile,aux,model,weight,registration):
        need(self.state=='new' and s is self.s and scope==self.scope,'wrong opening')
        expected=tuple(G.PINS.items())+(('t121/fusion121.py',T.M.FUSION),)
        need(pins==expected and (profile,aux,model,weight)==(C.PROFILE,C.AUX,C.MODEL,C.WEIGHT)
             and registration==REGISTER,'asset or registration substitution')
        self.state='opening'
        h=self.call('admission',(scope,INPUT,pins,profile,aux,model,weight,registration))
        (session,installation,closure,self.uuid,self.cpver,self.tver,self.cuda_build,
         self.auth_clock,self.observer)=h.value
        for k in (installation,closure,self.auth_clock,self.observer):C.pin(k)
        need(session==s.session and type(self.uuid) is str and self.uuid.strip()
             and type(self.cuda_build) is str and self.cuda_build.startswith('12.'),
             'wrong launch or CUDA ABI')
        # Reject the alpha candidate BEFORE the T121 imports. T121 repeats on live modules.
        R.release120(self.cpver,self.tver)
        self.admission=h.original
        return session
    def guard(self,scope,i,stage,stream):
        need(scope==self.scope and type(i) is int and i==0 and stream==self.stream,'guard domain')
        self.stage=stage
        self.ack('guard',(scope,i,stage,stream,self.limit))
        if stage=='before_cuda':
            # Only in a separately sealed, dedicated process. T121 checks these on
            # its first _device(), before the runtime event. Account for cold import here.
            need(self.state=='opening' and 'torch' not in sys.modules and
                 'cupy' not in sys.modules,'not a cold worker')
            start=clock()
            import cupy as cp
            import torch
            loaded=clock()
            R.release120(str(cp.__version__),str(torch.__version__))
            need((str(cp.__version__),str(torch.__version__),str(torch.version.cuda))==
                 (self.cpver,self.tver,self.cuda_build),'different module build')
            torch.backends.cudnn.allow_tf32=False
            torch.backends.cuda.matmul.allow_tf32=False
            torch.backends.cudnn.benchmark=False
            torch.backends.cudnn.deterministic=True
            need(torch.get_default_dtype()==torch.float32 and not torch.is_autocast_enabled(),
                 'wrong precision')
            self.cold_ref=self.ack('cold',(self.admission,start,loaded,clock(),
                      str(cp.__file__),str(torch.__file__),self.cpver,self.tver,self.cuda_build))
        return True
    def asset(self,scope,label,sha):
        need(scope==self.scope,'wrong arm')
        if label=='map_filter':
            need(sha==C.AUX and self.state=='runtime' and self.stage=='mapper_init'
                 and self.filter_ref is None,'filter read')
        else:
            j=self.journal
            need(label=='student' and sha==C.WEIGHT and self.state=='rating'
                 and j is not None and j.next=='loaded' and j.debit_ref
                 and not j.asset and self.stage=='before_checkpoint','early or repeated checkpoint')
        r=self.call('asset',(label,sha,self.filter_ref if label=='map_filter' else j.debit_ref))
        original,=r.value
        G.exact(original,sha)
        if label=='map_filter':self.filter_ref=r.original
        else:j.asset=True;self.student_ref=r.original
        return original
    def bound(self,s,link,current,push_map,family,mapper):
        need(self.state=='mapper' and s is self.s and link is self.link and current is self.cur
             and push_map.__self__ is self.arm and push_map.__func__ is T._Arm121.push_map
             and (family,mapper)==(P.FAMILY,P.MAPPER),'unbound caller')
        self.arm._device()
        self.bound_ref=self.ack('bound',(family,mapper,self.admission,self.mapper_ref,
                     self.uuid,s.table,s.pristine,s.generation,link.parent,link.i))
        self.state='bound'
        return True
    def paid(self,s,source,prev,f,receipt,order):
        need(self.state=='receiving' and s is self.s and prev is None and f is self.frame
             and f.i==0 and f.end_ns==C.T and f.start_ns==0,'not initial physical receipt')
        need(self.originals==literal((f.metadata(),receipt,order)),'changed intake')
        C.pin(source)
        r=self.call('paid',(self.bound_ref,source,prev,f.metadata(),receipt,order))
        payment,visited,visit_ref=r.value
        need(type(payment) is P.Paid106 and payment.source==source and
             payment.previous_version is None and type(visited) is tuple and
             tuple(sorted(frozenset(C.xy(q) for q in visited)))==visited,'physical facts')
        C.pin(payment.payment_ref);C.pin(visit_ref)
        self.payment=payment;self.visit_ref=visit_ref;self.visited=frozenset(visited)
        self.paid_ref=r.original;self.receipt=C.pin(receipt['source_receipt_sha256'])
        self.deadline=min(s.wall_ns,payment.earlier_ns,payment.lower_ns+P.LIMIT,
                          receipt['published_ns']+P.LIMIT,receipt['callback_ns']+P.LIMIT)
        self.limit=min(self.deadline,f.received_mono_ns+C.AGE)
        need(clock()<self.limit,'late payment')
        self.state='paid'
        return payment
    def intake121(self,scope,source,cloud,parent,deadline):
        f=self.frame
        need(self.state=='paid' and scope==self.scope and source==self.payment.source
             and cloud==f.cloud_sha256 and parent is None and deadline==self.deadline and
             self.stage=='before_frame' and self.cur.active[0] is f,'intake mismatch')
        self.stream=f.stream_sha256
        self.scope_binding=(self.scope,0,self.stream,None,f.command_sha256,self.receipt,
                            (0,0,C.T,f.received_mono_ns,self.limit),cloud,f.start_pose,f.end_pose,
                            f.gear,f.z,self.s,source,None,self.s.pristine)
        self.intake_ref=self.ack('intake',(self.paid_ref,self.payment,self.scope_binding,
                                          self.visit_ref,tuple(sorted(self.visited))))
        self.state='integrating'
        return self.stream,f.command_sha256,self.receipt,f.received_mono_ns,self.visited,self.limit
    def append(self,scope,i,seq,label,t,items,data):
        need(scope==self.scope and type(i) is int and i==0 and type(seq) is int
             and seq==self.seq and posint(t) and t<=clock() and type(items) is tuple,
             'journal sequence')
        ref=self.ack('record',(scope,i,seq,label,t,items),data)
        self.seq+=1;self.events.append(ref)
        if self.state=='rating':
            self.journal.event(label,t,items,data,ref)
        elif label=='runtime':
            start,end,cpver,tver,build,runtime,driver,dev,cc,pins=items
            need(self.state=='opening' and not data and self.stage=='before_cuda' and
                 start<=end<=t and (cpver,tver,build)==(self.cpver,self.tver,self.cuda_build)
                 and 12000<=runtime<13000 and driver>0 and dev and cc==(8,7)
                 and pins==tuple(G.PINS.items()),'runtime provenance')
            self.runtime=ref;self.state='runtime'
        elif label=='mapper_ready':
            start,end,kernels,context,aux=items
            need(self.state=='runtime' and not data and self.filter_ref and start<=end<=t
                 and (kernels,context,aux)==(G.KERNELS,G.CTX,C.AUX),'mapper provenance')
            self.mapper_ref=ref;self.state='mapper'
        elif label=='timed':
            name,start,submitted,end,ms=items
            need(self.state=='integrating' and name=='fusion_context' and not data and
                 start<=submitted<=end<=t and isfinite(ms) and ms>=0,'fusion interval')
            self.fusion_ref=ref;self.state='fused'
        elif label=='freeze121':
            bind,token,low,stats,layers,src,tid,remaining=items
            need(self.state=='fused' and low==(-120,-120) and remaining==self.cap and
                 len(layers)==17 and len(stats)==9 and stats[-1]==(0,0) and
                 stats[5]==(0,0) and stats[6]==0,'not first absolute chart')
            exact(bind,self.scope_binding,'foreign material binding')
            need(token==C.digest('material121',bind,low,layers,src,tid),'changed material')
            need((tid is None and not data and not layers[10]) or
                 (tid==digest(data) and len(data)==291*291*4),'missing input tensor')
            self.frozen=(bind,token,low,stats,layers,src,tid)
            self.freeze_ref=ref;self.tensor=data;self.state='tracing'
        elif label=='trace121':
            source,name,dtype,shape=items
            q=len(self.traces)
            need(self.state=='tracing' and q<len(TRACES) and name==TRACES[q] and
                 source==self.payment.source,'trace order')
            n=len(self.frame.points);nr=self.frozen[3][7]
            need(type(nr) is int and 0<=nr<=71*n,'event capacity')
            wanted=(('<f4',(n,3)),('<f4',(n,)),('<i4',(n,)),('<i4',(n,)),('<i4',(n,2)),
                    ('<i8',(nr,)),('<i4',(nr,)),('<f4',(nr,)),('<f4',(nr,)),('<i4',(nr,)))
            need((dtype,shape)==wanted[q] and len(data)==calcsize('<'+
                 ('q' if dtype=='<i8' else 'i'))*shape[0]*(shape[1] if len(shape)==2 else 1),
                 'trace ABI')
            self.traces.append(ref)
        else:raise ValueError('unknown event')
        return ref
    def observe121(self,scope,source,previous_state,token,freeze,trace_refs,stats,
                   start,sync,mapper,cols):
        a=self.arm
        need(self.state=='tracing' and self.stage=='material' and scope==self.scope
             and source==self.payment.source and previous_state==self.s.pristine
             and token==self.frozen[1] and freeze==self.freeze_ref and stats==self.frozen[3]
             and len(trace_refs)==len(TRACES) and trace_refs==tuple(self.traces)
             and mapper is a.mapper and a.material is None and self.frame.received_mono_ns<=
             start<=sync<=clock()<self.limit,'wrong or partial map')
        a._device()
        names=('storage','xyz','origins','beam','offset_ns','firing_ns','distance')
        need(type(cols) is dict and tuple(cols)==names,'lost row provenance')
        raw=tuple((k,array_addr(cols[k])) for k in names)
        maps=tuple((k,array_addr(getattr(mapper,k))) for k in
                   ('elevation_map','normal_map','new_map','observation_stamps','last_bins'))
        tracks=tuple((name,array_addr(buf)) for name,buf in zip(TRACES,
                    mapper.deterministic_fusion.audit120[:4]+mapper.deterministic_fusion.audit121,
                    strict=True))
        need(all(addr[0]>0 and addr[4]==0 for _,addr in raw+maps) and
             all(addr[4]==0 and (addr[0]>0 or not addr[2][0]) for _,addr in tracks),
             'wrong column or map device')
        x=a.tensor
        if x is None:
            need(self.frozen[6] is None,'missing device tensor')
            parent=None
        else:
            need(x.device==a.device and tuple(x.shape)==(291,291) and
                 x.is_contiguous() and x.dtype==a.torch.float32 and x.data_ptr()>0
                 and self.frozen[6] is not None,'tensor device')
            parent=(int(x.data_ptr()),str(x.dtype),tuple(x.shape),tuple(x.stride()),
                    x.device.index,self.frozen[6])
        self.stream_ptr=int(a.cp.cuda.get_current_stream().ptr)
        snapshots=[]
        for name,addr in maps:
            # Post-sync readback, charged to the original horizon. Never re-enter
            # fusion or construct another height grid. External observation is separate.
            begin=clock()
            host=getattr(mapper,name).get()
            data=host.tobytes(order='C')
            need(host.dtype.str==addr[1] and tuple(host.shape)==addr[2],'map snapshot ABI')
            snapshots.append(self.ack('layer',(source,token,freeze,name,addr,begin,clock()),data))
        r=self.call('map',(self.admission,self.bound_ref,self.intake_ref,self.fusion_ref,
            source,previous_state,token,freeze,trace_refs,stats,start,sync,self.uuid,
            self.stream_ptr,raw,maps,tracks,parent,tuple(snapshots)))
        state,layers,kernel,uuid,context,allocation=r.value
        for k in (state,layers,kernel,context,allocation):C.pin(k)
        need(uuid==self.uuid and kernel!=token and kernel not in self.ids and
             kernel!=self.payment.payment_ref,'external GPU binding')
        self.context=context;self.allocation=allocation
        self.map_ref=r.original;self.map_out=(state,layers,kernel)
        self.map_times=(start,sync);self.state='observed'
        return self.map_out
    def applied(self,s,batch,paid,out):
        f=self.frame
        need(self.state=='observed' and self.stage=='evidence' and s is self.s
             and type(batch) is P.MapInput106 and paid is self.payment
             and type(out) is P.Applied106 and out is self.arm.applied and batch.index==0
             and batch.source==paid.source==out.source and batch.previous_state==s.pristine
             and (batch.cloud_sha,batch.count,batch.format)==(f.cloud_sha256,len(f.points),P.FORMAT)
             and (out.state,out.layers,out.kernel_ref)==self.map_out
             and out.version==self.frozen[1] and (out.begin_ns,out.sync_ns)==self.map_times
             and out.sync_ns<=out.available_ns<=clock()<self.limit,'unobserved publication')
        self.applied_ref=self.ack('applied',(self.map_ref,self.paid_ref,batch[:-1],paid,out))
        self.state='applied'
        return True
    def confirm(self,out,material):
        a=self.arm;m=material
        need(self.state=='applied' and self.stage=='map_confirmed' and
             a.feed.archive[-1]==(self.payment.source,self.payment,out,self.deadline)
             and type(m) is C.Material and m is a.material and out is a.applied
             and out.version==m.token and out.available_ns==m.material_ready_ns
             and m.root==(*P.ROOT,0) and m.visited==self.visited,'not the confirmed first map')
        bind,token,low,stats,layers,src,tid=self.frozen
        exact((m.binding,m.token,m.low,tuple(sorted(m.source_ns.items())),m.tensor_sha),
              (bind,token,low,src,tid),'substituted map')
        exposed=(m.raw,m.accepted,m.measured,m.direct,m.visited,m.raw_hard,m.map_hard,
                 m.veto,m.prior,m.context,m.scorable,m.history,m.same_xy_proven)
        expected=frozenset((x,y) for x in range(-74,75) for y in range(-74,75)
                           if C.inside((x,y)))
        renew,certain=map(frozenset,layers[12:14])
        need(tuple(tuple(sorted(b)) for b in exposed)==layers[:12]+(layers[14],)
             and not layers[15] and not layers[16] and not m.history and
             m.accepted==m.raw==frozenset(m.source_ns) and all(t==0 for t in m.source_ns.values())
             and m.measured<=m.raw and m.veto==m.raw_hard|m.map_hard and
             m.direct==m.measured-m.veto and m.unvisited==m.direct-m.visited
             and m.scorable==m.direct&m.context and certain<=renew and
             m.accepted==frozenset(q for q in renew if C.within(low,q))
             and m.same_xy_proven==m.measured&certain and m.prior==expected,
             'support, source or risk layers')
        self.material_ref=self.ack('confirmed',(self.applied_ref,self.map_ref,token,
                                      m.material_ready_ns,self.limit))
        self.m=m;self.state='material'
    def prepare(self,book):
        need(self.state=='material' and self.arm.material is self.m,'no first material')
        # Seal the entire unfiltered book outside, even if it exceeds the balance.
        full=manifest(book,self.m)
        self.plan_ref=self.ack('book',(self.material_ref,self.cap,full))
        self.journal=Batch122(self.m,book,self.cap,self.tensor)
        self.book=book;self.state='rating'
    def request(self,scope,m,rid,enumeration_sha,mandatory,words,windows,terminal):
        j=self.journal
        need(self.state=='rating' and self.stage=='before_order' and scope==self.scope
             and m is self.m and terminal is False and j.request_ref is None and
             j.next=='order' and rid==j.rid and enumeration_sha==self.book.enumeration_sha
             and mandatory==self.book.mandatory and words==j.words and windows==j.wins,
             'wrong book, generation or window permutation')
        j.request_ref=self.ack('request',(self.plan_ref,self.material_ref,rid,enumeration_sha,
                                   mandatory,words,j.keys,windows,j.before,j.after,terminal))
        return j.request_ref
    def debit(self,scope,i,rid,before,after):
        j=self.journal
        need(self.state=='rating' and self.stage=='debit_allowed' and scope==self.scope
             and i==0 and j.next=='debit' and j.debit_ref is None and j.wins
             and (rid,before,after)==(j.rid,j.before,j.after) and after==self.arm.remaining
             and 0<=after<before,'unauthorized, partial or duplicate charge')
        # The local counter was reduced by _evaluate. Only the observed external debit
        # may release the original student. Never manufacture or roll back that record.
        j.debit_ref=self.ack('debit',(self.payment.payment_ref,j.request_ref,rid,
                                      before,after,j.wins))
        return j.debit_ref
    def commit(self,scope,i,material_token,rid,token,tail,remaining):
        j=self.journal;a=self.arm
        need(self.state=='rating' and self.stage=='pre_commit' and scope==self.scope and i==0
             and j.next=='commit' and j.commit_ref is None and
             (material_token,rid,token,tail,remaining)==(self.m.token,j.rid,j.token,j.tail,j.after)
             and a.remaining==remaining and bool(j.wins)==(a.net is not None)==j.asset
             and not j.near and self.cur.active[0] is self.frame,'incomplete commit')
        a._device()
        need(int(a.cp.cuda.get_current_stream().ptr)==self.stream_ptr,'different CUDA stream')
        r=self.call('commit',(self.plan_ref,j.request_ref,self.map_ref,j.debit_ref,
                 getattr(self,'student_ref',None),j.load_ref,tuple(j.pairs),
                 material_token,rid,token,tail,remaining,self.uuid,self.context,self.allocation,
                 self.stream_ptr))
        uuid,context,load,ops=r.value
        need((uuid,context)==(self.uuid,self.context) and type(ops) is tuple and
             len(ops)==len(j.pairs),'wrong GPU context or missing batches')
        if j.wins:
            C.pin(load)
            # The independent loader and the observed map -> tensor -> HT device operations
            # have their own evidence. The worker's event refs are not accepted instead.
            seen=set(self.ids)|{r.original,self.map_out[2]}
            need(load not in seen,'load evidence reused')
            seen.add(load)
            for pair,op in zip(j.pairs,ops,strict=True):
                kind,pos,operand,timed,result,witness=op
                need((kind,pos,operand,timed,result)==pair[:2]+pair[3:]
                     and C.pin(witness) not in seen,'foreign or duplicated device execution')
                seen.add(witness)
        else:
            need(load is None and not ops and not j.pairs and j.debit_ref is None
                 and j.load_ref is None,'phantom computation')
        j.commit_ref=r.original;j.next='committed'
        self.state='committed'
        return r.original
    def current(self,scope,binding,token,receipt,now_ns):
        j=self.journal
        need(self.state in ('committed','qualified') and scope==self.scope
             and binding is self.m.binding and token==j.token and receipt==j.commit_ref
             and type(now_ns) is int and now_ns==self.frame.end_ns and
             self.cur.active is not None and self.cur.active[0] is self.frame and
             self.cur.available(now_ns) is True and self.link.parent==self.stream and
             self.arm.last.material is self.m and self.arm.last.receipt==receipt,
             'retired map or wrong reader clock')
        self.ack('current',(self.stream,self.m.token,token,receipt,
                             self.arm.last.published_ns,now_ns,self.limit))
        return True
