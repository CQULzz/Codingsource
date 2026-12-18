"""Private book/HT checks only. Does not import the planner, issue identities or load assets."""
from .blind125 import (Inventory125, Source125, Cut125, Packet125, Blind125,
                       ordered, pin as fingerprint, wire, T, math_identity)
from ..t122.book122 import Batch122, Word122, Book122, manifest, C
from ..t122.custody122 import P, exact
from math import pi
need=C.need


def projection(m,parent):
    b=m.binding
    need(b[1] in (0,1) and b[6][2]==(b[1]+1)*T,'not a decision page')
    return Blind125(b[0][2],b[1],parent,m.root,b[6][2],m.low,
                    *(ordered(x) for x in (m.direct,m.unvisited,m.visited,m.veto,
                                           m.history,m.scorable)))


def xyset(t):
    need(type(t) is tuple and t and ordered(frozenset(C.xy(q) for q in t))==t,'body')
    return frozenset(t)


def replay(m,b,ids):
    """Re-index ALL physical occurrences, not the deduplicated frozen.routes.
    Source completeness and spatial truth require the independent original too.
    """
    need(type(b) is Inventory125 and type(ids) is tuple and len(ids)==len(b.paths)
         and type(b.rows) is type(b.paths) is type(b.services) is tuple and
         len(b.services)<=8 and type(b.mandatory) is tuple and len(b.mandatory)==3,
         'missing ledger')
    root=xyset(b.stop)
    left=0
    for j,((sid,xy),lo,hi,work) in enumerate(b.services):
        need(sid=='s'+str(j) and all(type(z) is int for z in (lo,hi,work))
             and lo==left<=hi<=len(b.rows) and 0<=work<=3000,'probe span')
        for r in b.rows[lo:hi]:
            need(r.service==sid and r.goal[:2]==xy[:2],'service ownership')
        left=hi
    need(left==len(b.rows),'orphan route')
    words=[]
    for j,r in enumerate(b.rows):
        need(type(r) is Source125 and type(r.index) is int and r.index==j and
             type(r.route) is str and r.route and type(r.chart) is str and
             type(r.controls) is type(r.packets) is type(r.checks) is tuple and
             type(r.cost_ns) is type(r.paid_ns) is int,'route schema')
        C.pin(r.trace_sha)
        cost=0
        for d,w in r.controls:
            need(bool(d)!=bool(w),'not pure motion')
            t=round((abs(d)+abs(w)*2/pi)*1e9)
            need(t>0,'zero motion')
            cost+=t
        size=len(r.packets)
        need(cost==r.cost_ns and (cost+T-1)//T==size and r.paid_ns==size*T,'price')
        for k,pkt in enumerate(r.packets):
            need(type(pkt) is Packet125 and type(pkt.end_ns) is type(pkt.pad_ns) is int and
                 pkt.end_ns==(k+1)*T and pkt.pad_ns==((-cost)%T if k+1==size else 0),
                 'cut timestamp')
            exact(pkt.start,r.packets[k-1].cut if k else m.root,'packet parent')
            exact(pkt.nav_start,r.packets[k-1].nav_cut if k else m.root,'nav parent')
            exact(P.W.wire_parts(pkt.parts),pkt.effective,'wire increments')
        if not size:
            continue                     # original zero-packet source remains in b.rows
        for n in (size,*range(1,size)):
            t=len(words)
            need(t<len(b.paths),'missing path')
            x=b.paths[t]; pkt=r.packets[n-1]
            full=n==size
            suffix='' if full else '.stop' if n==1 else '.stop.'+str(n)
            kind='full' if full else 'packet_stop' if n==1 else 'prefix_stop'
            need(type(x) is Cut125 and all(type(z) is int for z in
                 (x.position,x.source_index,x.count,x.whole_ns,x.packed_ns,x.offer_ns))
                 and type(x.readers) is tuple,'cut schema')
            exact(x[:12],(t,j,r.route,r.route+suffix,r.service,n,kind,cost,size*T,
                  n*T,pkt.cut,pkt.nav_cut),'incorrect occurrence, cut or price')
            body=set(); raw=[]; start=[]; end=[]
            for name,segment,idx,until,foot,keys in r.checks:
                if not full and not (name in ('root_stop','entry_stop') or
                                     (until is not None and until<=n*T)):
                    continue
                if name=='root_stop':start.append(frozenset(foot))
                if name=='wire_stop' and until==n*T:end.append(frozenset(foot))
                body.update(foot)
                for key in keys:
                    body.update((key[:2],C.centre(key)))
                    raw.append(key)
            need(start==[root] and end==[xyset(x.stop)] and body==xyset(x.body)
                 and tuple(raw)==x.readers,'sweep, stop or repeated reader difference')
            words.append(Word122(C.pin(ids[t]),frozenset(body),tuple(raw)))
    need(len(words)==len(b.paths),'extra occurrence')
    order=Book122(m.binding[13],m.token,C.pin(b.enumeration_sha),root,b.mandatory,tuple(words))
    manifest(order,m)
    keys,wins=C.order(order.mandatory,tuple(x.readers for x in words),m.scorable,58081,False)
    exact((keys,wins),(b.keys,b.windows),'reader or XY order')
    return order


def join(h,b):
    """Before score. The remote verifier already has the complete independently locked
    inventory and records. No digest/occurrence returned to the math producer.
    """
    m=h.m
    need(type(b) is Inventory125 and b.blind_sha==fingerprint(h.blind)
         and b.math_parent==h.math_parent and
         C.pin(b.math_token) not in (m.token,h.math_parent) and
         b.math_token==math_identity(h.blind,h.first_center,h.math_parent) and
         h.blind==projection(m,h.blind_parent),'foreign page')
    # No proposed order in this lookup. The remote must already have its own bytes.
    r=h.call('originals',(h.material_ref,h.blind_ref,m.binding[13],m.token,h.blind.i))
    anchor,original,services,sources,ids,book_ref=r.value
    need(type(original) is bytes and original==wire(b) and type(anchor) is tuple
         and type(services) is type(sources) is type(ids) is tuple
         and (len(services),len(sources),len(ids))==(len(b.services),len(b.rows),len(b.paths)),
         'unbound enumeration or missing originals')
    for ref in (*services,*sources,*ids,book_ref):h.unique(ref)
    a=m.binding
    need(anchor==(a[13],m.token,b.math_token,b.enumeration_sha,a[2],a[7],h.receipt,
                  a[5],h.payment.payment_ref),'physical/math origin')
    order=replay(m,b,ids)
    h.plan_ref=h.ack('book',(h.material_ref,h.blind_ref,r.original,book_ref,anchor,
                  h.arm.remaining,services,sources,ids,manifest(order,m)),original)
    return order


def changes(page,old):
    """Independent common-reader partition. Missing requests are not reversals."""
    current=page.material
    support=(current.direct|current.prior)-current.veto
    if old is None:
        need(page[8:13]==(frozenset(),support,frozenset(),(),()),'initial change')
        return ()
    prior=(old.material.direct|old.material.prior)-old.material.veto
    active=set(page.readers)
    lost=[];kept=[];dropped=[]
    for k in old.readers:
        if k not in active:
            dropped.append(k)
        elif C.status(old,k) in ('input_pass','prior_direction'):
            tag=C.status(page,k)
            if tag in ('input_pass','prior_direction'):
                kept.append(k)
            else:
                lost.append((k,tag))
    need(page[8:13]==(prior-support,support-prior,
          frozenset(old.windows)-frozenset(page.windows),tuple(lost),tuple(kept)),
          'missing change, duplicated reader or unobserved reversal')
    return tuple(dropped)


class Batch125(Batch122):
    """Same bytes, schedule and thresholds as T122. One resident network, three pages."""
    def __init__(self,m,book,remaining,tensor,old,resident):
        super().__init__(m,book,remaining,tensor)
        self.old=old
        self.warm=resident is not None
        self.terminal=m.binding[1]==2
        if self.terminal:
            need(not (book.mandatory or self.words or self.keys or self.wins),'terminal buy')
            self.rid=C.digest('request119',m.token,book.enumeration_sha,(),(),(),(),True)
        need((m.binding[1]==0)==(old is None) and m.history==(old.risk if old else frozenset()),
             'lost low history')

    def event(self,label,t,item,raw,ref):
        need(label==self.next and (not raw or label in ('operand','result')),'event order')
        if label=='order':
            b=self.book
            exact(item,(self.m.token,self.rid,C.pin(self.request_ref),b.enumeration_sha,
                        b.mandatory,self.words,self.wins,self.before,self.terminal),'wrong request')
            self.next=self.next_after_order
        elif label=='export':
            rid,start,end,token,rows,risk,left,comp=item
            need(self.m.material_ready_ns<=start<=end<=t and self.last_end<=end and
                 rid==self.rid and left==self.after and self.cursor==len(self.wins)
                 and not self.near and tuple(self.rows)==self.wins and
                 bool(self.wins)==bool(self.debit_ref)==bool(self.first)
                 and bool(self.load_ref)==self.asset==(bool(self.wins) and not self.warm),
                 'missing, repeated, or phantom work')
            expected=tuple(self.rows.items())
            bits=ordered(self.m.history|C.low_bits(self.rows))
            self.token=C.digest('published119',self.m.token,rid,expected,bits,left)
            self.delta=C.change(self.old,self.m,self.rows,self.keys)
            exact((rows,risk,comp,token),(expected,bits,self.delta[3:],self.token),
                  'scalars, risk, changed readers or publication token')
            self.tail=ref;self.export_end=end;self.next='commit'
        else:
            super().event(label,t,item,raw,ref)
            if label=='debit' and self.warm:
                self.next='operand'

    def final(self,page):
        need(type(page) is C.Page and page.material is self.m and
             page.terminal is self.terminal and self.next=='committed' and
             page.token==self.token and page.order_sha==self.rid and
             type(page.published_ns) is int and page.published_ns>=self.export_end
             and page.receipt==C.pin(self.commit_ref) and page.readers==self.keys and
             page.windows==self.wins and wire(tuple(page.vectors.items()))==wire(tuple(self.rows.items()))
             and page.risk==self.m.history|C.low_bits(self.rows) and
             page.new_low==page.risk-self.m.history and tuple(page[8:13])==self.delta,'page mismatch')
        return tuple((k,C.centre(k),self.rows[k[:2]][k[2]] if k[:2] in self.rows else None,
                      C.status(page,k)) for k in self.keys)
