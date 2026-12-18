"""New trusted host only. Read authenticated originals; do not create Paid106."""
from copy import deepcopy
from time import monotonic_ns
from typing import NamedTuple
from research.sim.s02.p56 import port56 as W
from research.sim.s02.p106.native106 import Scope106, Paid106, FAMILY
from research.sim.s02.p110.clock110 import matching, pin, need, clock, WINDOW
from .time113 import ceiling, lasting, key113, decode113


class Delivery(NamedTuple):
    original: dict           # original read93 kw group; independent custody only
    step_mac: str
    reserve_ns: int
    claim: object            # canonical P110 Claim
    safety: object           # canonical Safety (private copy is not authority)
    cdr: bytes
    execution: bytes         # independently held sealed Slot
    causal: str              # proof U precedes ingress on EACH of the three channels
    custody: str             # full original and independent receipt-chain witness
    page_limits: object


class Host113:
    def __init__(self,epoch,limits,scope,link,*,witness,order_key,check_paid):
        need(type(scope) is Scope106 and type(link) is W.Link56 and
             (scope.run,scope.arm,scope.session,scope.startup,scope.generation,scope.wall_ns)==
             (epoch.run,epoch.arm,epoch.session,epoch.startup,epoch.generation,epoch.wall)
             and link.run_id==scope.run and link.i==link.native.index==0, 'initial scope')
        self.s,self.l,self.e=scope,link,epoch
        self.persist=lasting(epoch,limits,epoch.wall)
        self.parent,self.mac=pin(link.parent),pin(link.native.ch.prev.hex())
        self.auth,self.order_key,self.check_paid=witness,order_key,check_paid
        need(witness.initial(epoch,limits,scope,link) is True,'origin')
        self.i,self.phase,self.edge,self.lower=0,'review',None,None
        self.spent=set()
        self.when=clock(epoch.start,monotonic_ns())

    def _enter(self,phase):
        old,self.phase=self.phase,'failed'
        need(old==phase and self.i<3,'sequence')

    def before_review(self,limits,single):
        self._enter('review')
        self.persist=lasting(self.e,limits,self.persist)
        self.maximum=ceiling(self.e,self.persist,self.lower,single)
        self.when=clock(self.when,monotonic_ns())
        need(self.when<self.maximum,'no time for order')
        self.phase='ordering'
        return self.maximum

    def reserved(self,scope,token,reservation,envelope):
        self._enter('ordering')
        e,i,p=self.e,self.i,self.parent
        need((scope['run'],scope['arm'],scope['plan_sha256'])==(e.run,e.arm,e.plan)
             and self.l.i==i and self.l.parent==p, 'order scope')
        self.env=deepcopy(envelope)
        h=self.env['order']
        at,exp=h['checked_mono_ns'],h['before_mono_ns']
        q,permit,ref=h['parts'],h['permit_sha256'],self.env['linkage']
        W.wire_parts(q)
        if i:
            pin(permit);pin(ref)
            need(token is not None and any(d or a for _,d,a in q),'inactive move')
        else:
            need(token is None and permit is None and ref is None and q==W.REST,'not startup')
        self.when=clock(self.when,at,monotonic_ns())
        clock(exp,self.maximum)
        need(self.when<exp and type(h['index']) is int and h['index']==i and
             h['run_id']==e.run and h['source_kind']=='native_live' and
             h['source_parent']==p and h['parent']==token and
             h['issued'] is False and h['authorized'] is False and
             self.env['nonce']==W.digest([e.run,p,i,q,permit]) and
             h['command_sha256']==W.digest([p,e.run,i,q]) and
             h['binding']==self.order_key(scope,i,p,token,q,at,exp,permit,ref),
             'not the registered original')
        self.reservation=pin(reservation)
        need(self.auth.order(self.e,i,self.mac,scope,token,reservation,
                             deepcopy(self.env),self.maximum) is True,'not held')
        self.phase='reserved'

    def dispatch(self,i,raw,deadline):
        self._enter('reserved')
        h=self.env['order']
        need(type(i) is int and i==self.i and W.digest(raw)==W.digest(h['parts'])
             and self.l.native.remote.state=='reserved' and
             self.l.native.remote.nonce==self.env['nonce'] and
             self.l.native.parent==self.parent and self.l.native.permit==h['permit_sha256']
             and type(deadline) is int and deadline==h['before_mono_ns'],
             'dispatch changed')
        self.when=clock(self.when,monotonic_ns())
        need(self.when<deadline,'expired dispatch')
        self.phase='pending'

    def measured(self,data,measured_anchor):
        # After durable measured, before entering mapper. An early receipt may
        # precede private sent_bundle. Require external rendezvous, never republish.
        self._enter('pending')
        i,e=self.i,self.e
        r=self.auth.complete(e,i,self.reservation,pin(measured_anchor))
        need(type(r) is Delivery and self.auth.certified(e,i,r) is True,'no execution proof')
        pin(r.causal);pin(r.custody)
        g=r.original
        h=self.env['order']
        need(W.digest(g['envelope'])==W.digest(self.env) and
             g['reservation_sha']==self.reservation and
             W.digest(g['paid']['data'])==W.digest(data),'journal mismatch')
        a=r.claim
        at=g['bundle']['request_received']
        matching(a,e,i,self.parent,self.mac,h['parts'],h['permit_sha256'],self.env['nonce'],
                 h['before_mono_ns'],at,self.maximum,W.digest)
        need(a.checked==h['checked_mono_ns'] and a.reservation==self.reservation and
             a.ceiling==self.maximum and a.ticket not in self.spent,'wrong ticket')
        self.spent.add(a.ticket)
        k=key113(a,r.step_mac,r.cdr,self.persist,r.safety,W.digest)
        u,v,arrival,lo,hi=decode113(k,r.execution)
        need(type(self.l.native.command113) is bytes and r.cdr==self.l.native.command113 and
             (u,v)==(g['sent']['pub_ns'],g['sent']['done_ns']) and
             self.l.native.ch.prev.hex()==data['mac']==self.l.native.mac and
             self.l.parent==data['stream'],'different payment')
        clock(r.reserve_ns,a.checked,self.when,at,u,v,data['callback_ns'])
        clock(a.checked,data['dispatch']['checked'],self.when)
        self.edge=self.check_paid(run=e.run,i=i,wall_ns=e.wall,earlier_ns=self.maximum,
             lower_ns=u,prior_edge=self.edge,digest=W.digest,**g)
        for item in g['group'][1:4]:
            if item['name']!='clock':
                clock(hi,item['selection']['take_end'])
        self.persist=lasting(e,r.page_limits,self.persist)
        self.lower,self.v=u,v
        self.parent,self.mac=pin(data['stream']),pin(data['mac'])
        self.limit=min(self.persist,u+WINDOW,data['callback_ns']+WINDOW)
        self.when=clock(data['received'],monotonic_ns())
        need(self.when<self.limit,'already paid but stale')
        self.phase='intake'
        return self.limit

    def intake(self,scope,identity,previous,frame,receipt,order,paid):
        # Apply to the existing evidence.paid reply, not to a second acquisition.
        self._enter('intake')
        n=self.l.native
        need(type(paid) is Paid106 and type(scope) is Scope106 and scope==self.s
             and type(frame) is W.Frame56 and frame.i==self.i and n.remote.n==self.i+1
             and n.remote.state==('horizon' if self.i==2 else 'ready')
             and n.mac==self.mac and frame.stream_sha256==self.parent and
             W.digest(order)==W.digest(self.env['order']) and
             paid.source==identity==W.digest([FAMILY,scope,frame.metadata(),n.mac,receipt,
                                              order,frame.points.nbytes,previous,
                                              self.s.pristine if not self.i else self.state])
             and paid.previous_version==previous==(None if not self.i else self.version)
             and (paid.lower_ns,paid.returned_ns,paid.earlier_ns)==
                 (self.lower,self.v,self.persist),'not this active payment')
        clock(paid.lower_ns,paid.returned_ns,receipt['callback_ns'])
        clock(paid.earlier_ns,self.e.wall)
        need(self.auth.payment(self.e,self.i,pin(paid.payment_ref),identity) is True
             and monotonic_ns()<self.limit,'missing payment original')
        self.source=identity
        self.phase='mapping'
        return paid

    def applied(self,output,limit):
        self._enter('mapping')
        need(limit==self.limit and output.index==self.i and output.source==self.source and
             output.generation==self.s.generation,'map timing or source')
        self.when=clock(self.when,output.begin_ns,output.sync_ns,output.available_ns,monotonic_ns())
        need(self.when<limit,'late, no next decision')
        self.version,self.state=pin(output.version),pin(output.state)
        self.i+=1
        self.phase='terminal' if self.i==3 else 'review'
