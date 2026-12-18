"""T125/1 application custody. All receipts originate outside this process."""
from math import isfinite
from time import monotonic_ns as clock
from ..t122.custody122 import (Custody122,Reply122,C,P,T,TRACES,INPUT as OLD,
                                digest,exact,literal,need,posint,array_addr)
from ..t122.book122 import Book122
from .ledger125 import join,Batch125
from .blind125 import ordered

RELEASE='BV/T125/P106-ordered-HT8/1'
INPUT='65ea0baaa3cae4a822310e28de176f8a0ba21540940e5e5d397c821a0739ee73'


class Custody125(Custody122):
    def __init__(self,*args):
        super().__init__(*args)
        self.index=0
        self.old=self.old_result=self.old_inventory=self.old_map=None
        self.math_parent=self.blind_parent=None
        self.exact_history={}
        self.resident=self.load_event=self.device_load=None
        self.refs=set()
        self.current_commit=None
        self.charges=0
        self.closure=None

    def unique(self,ref):
        need(C.pin(ref) not in self.ids and ref not in self.refs,'reused external identity')
        self.refs.add(ref)
        return ref

    def call(self,kind,info,blob=b''):
        need(type(blob) is bytes and self.state not in ('closed','failed'),'spent')
        if kind=='admission':
            need(info[1]==OLD,'foreign inherited schema')
            info=(info[0],INPUT,*info[2:])
        packet=literal((RELEASE,self.s,self.n,self.previous,kind,info,len(blob),digest(blob)))
        start=clock()
        need(self.last<=start<self.limit,'expired request')
        r=self.ext.exchange(packet,blob)
        end=clock()
        need(type(r) is Reply122 and type(r.ordinal) is int and r.ordinal==self.n and
             r.session==self.s.session and r.previous==self.previous and r.kind==kind and
             r.request==digest(packet) and posint(r.at_ns) and start<=r.at_ns<=end<self.limit
             and C.pin(r.original) not in self.ids and r.original not in self.refs
             and type(r.value) is tuple,'unlinked or late receiver')
        self.last=end;self.previous=r.original;self.ids.add(r.original);self.n+=1
        return r

    def guard(self,scope,i,stage,stream):
        need(type(i) is int and i==self.index and scope==self.scope and
             stream==self.stream,'guard version')
        if not i:
            return super().guard(scope,i,stage,stream)
        need(stage not in ('before_cuda','mapper_init'),'worker restart')
        self.stage=stage
        self.ack('guard',(scope,i,stage,stream,self.limit))
        return True

    def asset(self,scope,label,sha):
        if label!='map_filter':
            need(self.load_event is None and self.resident is None and
                 not hasattr(self,'student_ref'),'duplicate checkpoint')
        return super().asset(scope,label,sha)

    def begin_frame(self,f,receipt,order):
        i=self.index
        need(type(f) is P.W.Frame56 and type(f.i) is int and f.i==i<3 and
             self.arm.i==i==self.feed.index and self.feed.old is self.old_map and
             self.feed.phase=='open' and self.arm.phase=='await_frame' and
             self.arm.last is self.old and self.cur.active is not None and
             self.cur.active[0] is f and f.start_ns==i*C.T and f.end_ns==(i+1)*C.T
             and (self.old is None)==(i==0),'not next active frame')
        if i:
            # Prior rights are spent. Only the independently recorded U,V may
            # establish dispatch before the OLD expiry. Never issue here.
            P.chain(self.old.published_ns,self.old_result.qualified_ns,
                    order['checked_mono_ns'],order['before_mono_ns'],self.limit)
            need(receipt['published_ns']<order['before_mono_ns'] and
                 f.parent_sha256==self.stream and self.old_map.version==self.old.material.token
                 and self.arm.material is self.old.material and
                 self.old_result.page is self.old and self.old_result.stop[0]=='supported',
                 'expired dispatch or previous map mismatch')
        self.old_limit=self.limit
        self.limit=min(self.s.wall_ns,receipt['published_ns']+P.LIMIT,
                       receipt['callback_ns']+P.LIMIT,f.received_mono_ns+C.AGE)
        self.frame=f;self.originals=literal((f.metadata(),receipt,order))
        self.traces=[];self.journal=self.book=None
        self.state='receiving'

    def paid(self,s,source,prev,f,receipt,order):
        i=self.index
        need(self.state=='receiving' and s is self.s and f is self.frame and
             prev==(self.old_map.version if i else None) and
             self.originals==literal((f.metadata(),receipt,order)),'physical source')
        prior=None if not i else (self.old.token,self.old.receipt,self.old_result.evidence,
                                  self.old_result.qualified_ns,self.old_limit)
        ans=self.call('paid',(self.bound_ref,C.pin(source),prev,f.metadata(),receipt,order,prior))
        payment,visited,visit_ref,selection=ans.value
        need(type(payment) is P.Paid106 and payment.source==source and
             payment.previous_version==prev and type(visited) is tuple and
             ordered(frozenset(C.xy(q) for q in visited))==visited,'unanchored payment')
        self.unique(payment.payment_ref);self.unique(visit_ref)
        if i:
            # The observer must have seen the earlier selected occurrence, preflight
            # and navigation parent. Never derive them from equal first commands.
            (nav,token,approved,permit,occ,selected_ns,preflight_ref)=selection
            self.unique(preflight_ref)
            need(C.pin(nav)==order['parent'] and token==self.old.token and
                 approved==self.old_result.evidence and C.pin(permit)==order['permit_sha256']
                 and C.pin(occ) in self.old_result.eligible,'foreign preflight or occurrence')
            P.chain(self.old_result.qualified_ns,selected_ns,order['checked_mono_ns'])
            (j,)=(k for k,z in enumerate(self.old_result.words) if z[0]==occ)
            cut=self.old_inventory.paths[j]
            row=self.old_inventory.rows[cut.source_index]
            first=row.packets[0]
            exact((f.parts,f.effective),(first.parts,first.effective),'unpaid first packet')
            need(P.physical_delta((*f.end_pose,f.gear),first.cut)['physical'] and
                 P.physical_delta((*f.entity_pose,f.gear),first.cut)['physical'],
                 'wrong actual first cut')
        else:
            need(selection is None,'selection at startup')
        self.payment=payment;self.visited=frozenset(visited);self.visit_ref=visit_ref
        self.paid_ref=ans.original;self.receipt=C.pin(receipt['source_receipt_sha256'])
        self.deadline=min(s.wall_ns,payment.earlier_ns,payment.lower_ns+P.LIMIT,
                          receipt['published_ns']+P.LIMIT,receipt['callback_ns']+P.LIMIT)
        self.limit=min(self.deadline,f.received_mono_ns+C.AGE)
        need(clock()<self.limit,'late paid evidence')
        self.state='paid'
        return payment

    def intake121(self,scope,source,cloud,parent,deadline):
        i=self.index;f=self.frame
        need(self.state=='paid' and scope==self.scope and source==self.payment.source and
             cloud==f.cloud_sha256 and parent==(self.old.token if i else None)
             and self.arm.previous is self.old and self.arm.last is None
             and deadline==self.deadline and self.stage=='before_frame'
             and self.cur.active[0] is f,'intake')
        self.stream=f.stream_sha256
        before=self.old_map.state if i else self.s.pristine
        self.scope_binding=(scope,i,self.stream,parent,f.command_sha256,self.receipt,
             (i,f.start_ns,f.end_ns,f.received_mono_ns,self.limit),cloud,f.start_pose,f.end_pose,
             f.gear,f.z,self.s,source,self.payment.previous_version,before)
        self.intake_ref=self.ack('intake',(self.paid_ref,self.payment,self.scope_binding,
                                          self.visit_ref,ordered(self.visited)))
        self.state='integrating'
        return self.stream,f.command_sha256,self.receipt,f.received_mono_ns,self.visited,self.limit

    def append(self,scope,i,seq,label,t,items,data):
        if self.state in ('opening','runtime'):
            return super().append(scope,i,seq,label,t,items,data)
        need(scope==self.scope and type(i) is int and i==self.index and
             type(seq) is int and seq==self.seq and posint(t) and t<=clock()
             and type(items) is tuple,'event index')
        ref=self.ack('record',(scope,i,seq,label,t,items),data)
        self.seq+=1;self.events.append(ref)
        if self.state=='rating':
            self.journal.event(label,t,items,data,ref)
        elif label=='timed':
            name,start,submitted,end,ms=items
            need(self.state=='integrating' and name=='fusion_context' and not data and
                 self.frame.received_mono_ns<=start<=submitted<=end<=t and
                 isfinite(ms) and ms>=0,'fusion time')
            self.fusion_ref=ref;self.state='fused'
        elif label=='freeze121':
            bind,token,low,stats,layers,src,tid,remaining=items
            anchor=C.cell(*self.frame.start_pose[:2])
            prev=tuple(x+120 for x in self.old.material.low) if i else (0,0)
            delta=tuple(x-y for x,y in zip(anchor,prev,strict=True))
            need(self.state=='fused' and low==tuple(x-120 for x in anchor)
                 and remaining==self.cap-self.charges==self.arm.remaining
                 and len(layers)==17 and len(stats)==9 and stats[8]==anchor
                 and stats[5]==delta and stats[6]==0 and not layers[15] and not layers[16],
                 'wrong anchor, shift, remaining or addressing')
            exact(bind,self.scope_binding,'16-field intake')
            need(len(bind)==16 and token==C.digest('material121',bind,low,layers,src,tid),
                 'map identity')
            need((tid is None and not data and not layers[10]) or
                 (tid==digest(data) and len(data)==291*291*4),'tensor')
            self.frozen=(bind,token,low,stats,layers,src,tid)
            self.freeze_ref=ref;self.tensor=data;self.state='tracing'
        elif label=='trace121':
            source,name,dtype,shape=items
            k=len(self.traces)
            need(self.state=='tracing' and k<len(TRACES) and name==TRACES[k] and
                 source==self.payment.source,'trace order')
            count=len(self.frame.points);nr=self.frozen[3][7]
            need(type(nr) is int and 0<=nr<=71*count,'ray count')
            spec=(('<f4',(count,3)),('<f4',(count,)),('<i4',(count,)),('<i4',(count,)),
                  ('<i4',(count,2)),('<i8',(nr,)),('<i4',(nr,)),('<f4',(nr,)),
                  ('<f4',(nr,)),('<i4',(nr,)))
            need((dtype,shape)==spec[k] and len(data)==(8 if dtype=='<i8' else 4)
                 *shape[0]*(shape[1] if len(shape)==2 else 1),'trace ABI')
            self.traces.append(ref)
        else:raise ValueError('T125 unknown event')
        return ref

    def observe121(self,scope,source,previous_state,token,freeze,trace_refs,stats,
                   start,sync,mapper,cols):
        a=self.arm
        need(self.state=='tracing' and self.stage=='material' and scope==self.scope and
             source==self.payment.source and previous_state==self.scope_binding[15] and
             token==self.frozen[1] and freeze==self.freeze_ref and stats==self.frozen[3] and
             len(trace_refs)==len(TRACES) and trace_refs==tuple(self.traces)
             and mapper is a.mapper and a.material is (self.old.material if self.old else None)
             and self.frame.received_mono_ns<=start<=sync<=clock()<self.limit,'map evidence')
        a._device()
        names=('storage','xyz','origins','beam','offset_ns','firing_ns','distance')
        need(type(cols) is dict and tuple(cols)==names,'column order')
        raw=tuple((k,array_addr(cols[k])) for k in names)
        maps=tuple((k,array_addr(getattr(mapper,k))) for k in
                   ('elevation_map','normal_map','new_map','observation_stamps','last_bins'))
        tracks=tuple((name,array_addr(buf)) for name,buf in zip(TRACES,
                    mapper.deterministic_fusion.audit120[:4]+mapper.deterministic_fusion.audit121,
                    strict=True))
        need(all(addr[0]>0 and addr[4]==0 for _,addr in raw+maps) and
             all(addr[4]==0 and (addr[0]>0 or not addr[2][0]) for _,addr in tracks),
             'device allocation')
        x=a.tensor
        if x is None:
            need(self.frozen[6] is None,'missing device tensor')
            parent=None
        else:
            need(x.device==a.device and tuple(x.shape)==(291,291) and x.is_contiguous()
                 and x.dtype==a.torch.float32 and x.data_ptr()>0 and self.frozen[6] is not None,
                 'parent tensor')
            parent=(int(x.data_ptr()),str(x.dtype),tuple(x.shape),tuple(x.stride()),
                    x.device.index,self.frozen[6])
        ptr=int(a.cp.cuda.get_current_stream().ptr)
        if self.index:need(ptr==self.stream_ptr,'new device stream')
        self.stream_ptr=ptr
        snapshots=[]
        for name,addr in maps:
            begin=clock()
            host=getattr(mapper,name).get()
            data=host.tobytes(order='C')
            need(host.dtype.str==addr[1] and tuple(host.shape)==addr[2],'map snapshot')
            snapshots.append(self.ack('layer',(source,token,freeze,name,addr,begin,clock()),data))
        r=self.call('map',(self.admission,self.bound_ref,self.intake_ref,self.fusion_ref,
            source,previous_state,token,freeze,trace_refs,stats,start,sync,self.uuid,
            ptr,raw,maps,tracks,parent,tuple(snapshots),self.old_map))
        state,layers,kernel,uuid,context,allocation=r.value
        for k in (state,layers,kernel,context,allocation):C.pin(k)
        need(uuid==self.uuid and kernel!=token and
             (not self.index or context==self.context),'device context')
        self.unique(kernel)
        self.context=context;self.allocation=allocation
        self.map_ref=r.original;self.map_out=(state,layers,kernel)
        self.map_times=(start,sync);self.state='observed'
        return self.map_out

    def applied(self,s,batch,paid,out):
        f=self.frame
        need(self.state=='observed' and self.stage=='evidence' and s is self.s and
             type(batch) is P.MapInput106 and paid is self.payment and
             type(out) is P.Applied106 and out is self.arm.applied and batch.index==self.index
             and batch.source==paid.source==out.source
             and batch.previous_state==self.scope_binding[15]
             and batch.previous_version==self.scope_binding[14]
             and (batch.cloud_sha,batch.count,batch.format)==(f.cloud_sha256,len(f.points),P.FORMAT)
             and (out.state,out.layers,out.kernel_ref)==self.map_out
             and out.version==self.frozen[1] and (out.begin_ns,out.sync_ns)==self.map_times
             and out.sync_ns<=out.available_ns<=clock()<self.limit,'unobserved update')
        self.applied_ref=self.ack('applied',(self.map_ref,self.paid_ref,batch[:-1],paid,out))
        self.state='applied'
        return True

    def confirm(self,out,m):
        i=self.index;f=self.frame;a=self.arm
        need(self.state=='applied' and self.stage=='map_confirmed' and
             a.feed.archive[-1]==(self.payment.source,self.payment,out,self.deadline)
             and len(a.feed.archive)==i+1 and type(m) is C.Material and
             m is a.material and out is a.applied and out.version==m.token
             and out.available_ns==m.material_ready_ns and a.previous is self.old
             and self.arm.net is self.resident,'wrong confirmed map or model')
        bind,token,low,stats,layers,src,tid=self.frozen
        exact((m.binding,m.token,m.low,ordered(m.source_ns.items()),m.tensor_sha,m.root),
              (bind,token,low,src,tid,(*f.end_pose,f.gear)),'substituted layer')
        exposed=(m.raw,m.accepted,m.measured,m.direct,m.visited,m.raw_hard,m.map_hard,
                 m.veto,m.prior,m.context,m.scorable,m.history,m.same_xy_proven)
        zone=frozenset((x,y) for x in range(max(-74,low[0]),min(75,low[0]+241))
                       for y in range(max(-74,low[1]),min(75,low[1]+241)) if C.inside((x,y)))
        renew,certain=map(frozenset,layers[12:14])
        need(certain<=renew and m.accepted==frozenset(q for q in renew if C.within(low,q)),
             'renewal')
        for q in renew:
            if q in certain:self.exact_history[q]=f.start_ns
            else:self.exact_history.pop(q,None)
        old=self.old.material if i else None
        empty=frozenset()
        need(tuple(map(ordered,exposed))==layers[:12]+(layers[14],) and
             m.raw==frozenset(m.source_ns) and m.accepted<=m.raw and m.measured<=m.raw
             and all(C.within(low,q) and type(t) is int and 0<=t<=f.start_ns and
                     t%C.T==0 and (t==f.start_ns)==(q in m.accepted)
                     for q,t in src)
             and m.same_xy_proven==frozenset(q for q in m.measured
                                           if self.exact_history.get(q)==m.source_ns[q])
             and m.visited==self.visited|(old.visited if i else empty)
             and m.veto==m.raw_hard|m.map_hard|(old.veto if i else empty)
             and m.history==(self.old.risk if i else empty)
             and m.direct==m.measured-m.veto and m.unvisited==m.direct-m.visited
             and m.scorable==m.direct&m.context and m.prior==zone,'support or history')
        self.material_ref=self.ack('confirmed',(self.applied_ref,self.map_ref,token,
                                     m.material_ready_ns,self.limit,bind[3],bind[14:]))
        self.m=m;self.state='material'

    def prepare(self,b):
        need(self.state=='material' and self.arm.material is self.m,'not current')
        terminal=self.index==2
        if not terminal:
            order=join(self,b)
        else:
            need(b is None,'terminal proposal')
            # Seal only a zero-order closing record. No services or direction keys.
            r=self.call('settlement',(self.material_ref,self.m.token,self.old.token,
                                      self.arm.remaining,self.m.root,self.frame.end_ns))
            enum,stop=r.value
            self.unique(enum)
            need(type(stop) is tuple and stop and ordered(frozenset(C.xy(q) for q in stop))==stop
                 and C.cell(*self.m.root[:2]) in stop,'independent terminal footprint')
            order=Book122(self.m.binding[13],self.m.token,enum,frozenset(stop),(),())
            self.plan_ref=r.original
        self.book=order
        self.journal=Batch125(self.m,order,self.arm.remaining,self.tensor,self.old,self.resident)
        self.state='rating'

    def request(self,scope,m,rid,enumeration_sha,mandatory,words,windows,terminal):
        j=self.journal
        need(self.state=='rating' and self.stage=='before_order' and scope==self.scope and
             m is self.m and terminal is j.terminal and j.request_ref is None
             and j.next=='order' and rid==j.rid and enumeration_sha==self.book.enumeration_sha
             and mandatory==self.book.mandatory and words==j.words and windows==j.wins
             and j.before==self.cap-self.charges==self.arm.remaining,'request mismatch')
        j.request_ref=self.ack('settle_order' if terminal else 'request',
              (self.plan_ref,self.material_ref,rid,enumeration_sha,
               mandatory,words,j.keys,windows,j.before,j.after,terminal))
        return j.request_ref

    def debit(self,scope,i,rid,before,after):
        j=self.journal
        need(self.state=='rating' and self.stage=='debit_allowed' and scope==self.scope and
             i==self.index<2 and j.next=='debit' and j.debit_ref is None and j.wins
             and (rid,before,after)==(j.rid,j.before,j.after) and after==self.arm.remaining
             and before==self.cap-self.charges and 0<=after<before,'invalid debit')
        self.charges+=len(j.wins)
        j.debit_ref=self.ack('debit',(self.payment.payment_ref,j.request_ref,rid,
                                      before,after,j.wins))
        return j.debit_ref

    def commit(self,scope,i,material_token,rid,token,tail,remaining):
        j=self.journal;a=self.arm
        need(self.state=='rating' and self.stage=='pre_commit' and scope==self.scope and
             i==self.index and j.next=='commit' and j.commit_ref is None and
             (material_token,rid,token,tail,remaining)==(self.m.token,j.rid,j.token,j.tail,j.after)
             and a.remaining==remaining==self.cap-self.charges and not j.near
             and self.cur.active[0] is self.frame and token!=material_token
             and (not i or token!=self.old.token),'incomplete commit')
        a._device()
        need(int(a.cp.cuda.get_current_stream().ptr)==self.stream_ptr,'different CUDA stream')
        if j.warm:
            need(a.net is self.resident and self.load_event and self.device_load
                 and not j.asset and j.load_ref is None,'resident replaced')
        elif j.wins:
            need(a.net is not None and j.asset and j.load_ref and self.load_event is None,
                 'first checkpoint')
        else:
            need(a.net is None and not j.asset and not j.load_ref,'phantom load')
        r=self.call('commit',(self.plan_ref,j.request_ref,self.map_ref,j.debit_ref,
                 getattr(self,'student_ref',None),j.load_ref or self.load_event,tuple(j.pairs),
                 material_token,rid,token,tail,remaining,self.uuid,self.context,self.allocation,
                 self.stream_ptr,j.warm,self.device_load,self.current_commit))
        uuid,context,load,ops=r.value
        need((uuid,context)==(self.uuid,self.context) and type(ops) is tuple
             and len(ops)==len(j.pairs),'unobserved operations')
        if j.wins:
            if j.warm:
                need(load==self.device_load,'wrong independently observed model')
            else:
                self.device_load=self.unique(load)
                self.load_event=j.load_ref
                self.resident=a.net
            for pair,op in zip(j.pairs,ops,strict=True):
                kind,pos,operand,timed,result,witness=op
                need((kind,pos,operand,timed,result)==pair[:2]+pair[3:],'wrong raw operation')
                self.unique(witness)
        else:
            need(load is None and not ops and not j.pairs and j.debit_ref is None
                 and j.load_ref is None,'phantom forward')
        self.current_commit=j.commit_ref=r.original
        j.next='committed';self.state='committed'
        return r.original

    def current(self,scope,binding,token,receipt,now_ns):
        need(self.index<2 and self.journal is not None and
             self.current_commit==receipt,'terminal or stale')
        return super().current(scope,binding,token,receipt,now_ns)
