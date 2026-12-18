"""T122. Trusted-side first-book check. No model, map construction or private data sources."""
from collections import deque
from hashlib import sha256
from math import isfinite
from struct import iter_unpack
from typing import NamedTuple
from ..t119 import contract119 as C

need=C.need

class Word122(NamedTuple):
    occurrence: str               # physical occurrence proof, not just a route label
    body: frozenset               # absolute closed sweep incl. stops & turns
    readers: tuple                # ordered absolute fronts, including repeats

class Book122(NamedTuple):
    source: str
    material: str
    enumeration_sha: str
    stop_body: frozenset
    mandatory: tuple
    paths: tuple                  # every word + separately payable cuts, even rejects

class First122(NamedTuple):
    page: C.Page
    stop: tuple
    keys: tuple
    words: tuple
    first_batch: object
    debit_ref: object
    evidence: str

def body_literal(cells):
    need(type(cells) is frozenset and cells,'missing sweep')
    return tuple(sorted(C.xy(q) for q in cells))

def manifest(book,m):
    need(type(book) is Book122 and C.pin(book.source)==m.binding[13] and
         C.pin(book.material)==m.token and type(book.paths) is tuple,'foreign book')
    C.pin(book.enumeration_sha)
    root=body_literal(book.stop_body)
    need(C.cell(*m.root[:2]) in book.stop_body,'no real stop centre')
    need(type(book.mandatory) is tuple and len(book.mandatory)==3,'missing layers')
    ids=set();parts=[]
    for w in book.paths:
        need(type(w) is Word122 and C.pin(w.occurrence) not in ids,'occurrence')
        ids.add(w.occurrence)
        sweep=body_literal(w.body)
        need(type(w.readers) is tuple and all(C.centre(k) in w.body for k in w.readers),
             'centre outside swept body')
        parts.append((w.occurrence,sweep,w.readers))
    for part in book.mandatory:
        need(type(part) is tuple,'layer order')
        for k in part:C.centre(k)
    return book[:3]+(root,book.mandatory,tuple(parts))

def frozen(m,order,remaining):
    # Separate first-occurrence enumeration, including unavailable keys.
    keys=[];wins=[];ks=set();ws=set()
    for part in order.mandatory+tuple(w.readers for w in order.paths):
        for k in part:
            C.centre(k)
            if k not in ks:keys.append(k);ks.add(k)
            q=k[:2]
            if q in m.scorable and q not in ws:
                need(q in m.direct and q in m.context and q not in m.veto and
                     C.within(m.low,q),'not eligible')
                ws.add(q);wins.append(q)
    need(len(wins)<=remaining,'whole book unaffordable')
    return tuple(keys),tuple(wins)

def exact_crop(tensor,low,q):
    # Byte offsets are reconstructed from the world chart, not from the caller's slice.
    need(type(tensor) is bytes and len(tensor)==291*291*4,'missing parent tensor')
    x,y=C.xy(q);i=low[0]+265-x;j=low[1]+265-y
    need(25<=i<=265 and 25<=j<=265,'window edge')
    return b''.join(tensor[p:p+204] for p in
                    (4*(291*r+j-25) for r in range(i-25,i+26)))

def _schema():
    """Exact architecture expected on the loaded-model event, not a checkpoint parser."""
    expected={}
    def conv(key,out,inp,k=3):
        expected[key+'.weight']=('torch.float32',(out,inp,k,k))
    def bn(key,n):
        for field in ('weight','bias','running_mean','running_var'):
            expected[key+'.'+field]=('torch.float32',(n,))
        expected[key+'.num_batches_tracked']=('torch.int64',())
    conv('conv_grad',8,1)
    prev=8
    for i,n in enumerate((16,24,32,40,48,48),1):
        conv('res_conv'+str(i),n,prev);bn('res_bn'+str(i),n)
        for j in ('1','2'):
            stem='res_block'+str(i)+'.'
            conv(stem+'conv'+j,n,n);bn(stem+'bn'+j,n)
        prev=n
    for i,n in enumerate((56,64,72),1):
        conv('hdc_conv'+str(i),n,prev);bn('hdc_bn'+str(i),n);prev=n
    conv('conv_dim',16,72,1)
    expected['conv_dim.bias']=('torch.float32',(16,))
    return tuple((k,*v) for k,v in expected.items())

class Batch122:
    """Reconcile actual T119 events and independent material bytes, with no second forward."""
    def __init__(self,m,book,remaining,tensor):
        self.m=m;self.book=book;self.tensor=tensor
        self.keys,self.wins=frozen(m,book,remaining)
        self.words=tuple(w.readers for w in book.paths)
        self.rid=C.digest('request119',m.token,book.enumeration_sha,book.mandatory,
                          self.words,self.keys,self.wins,False)
        self.before=remaining;self.after=remaining-len(self.wins)
        self.rows={};self.pairs=[];self.near=deque();self.cursor=0
        self.next='order';self.first=None
        self.request_ref=self.debit_ref=self.load_ref=self.tail=self.commit_ref=None
        self.asset=False;self.last_end=m.material_ready_ns;self.export_end=None
        self.next_after_order='debit' if self.wins else 'export'
        need(not self.wins or (tensor and sha256(tensor).hexdigest()==m.tensor_sha),
             'no current tensor')
    def event(self,label,t,item,raw,ref):
        need(label==self.next and (not raw or label in ('operand','result')),
             'missing, extra or reordered event')
        if label=='order':
            b=self.book
            need(item==(self.m.token,self.rid,C.pin(self.request_ref),b.enumeration_sha,
                        b.mandatory,self.words,self.wins,self.before,False),'changed order')
            self.next=self.next_after_order
        elif label=='debit':
            need(item==(self.rid,self.before,self.after,C.pin(self.debit_ref)),'charge')
            self.next='load.begin'
        elif label=='load.begin':
            need(item==(C.WEIGHT,C.MODEL),'foreign weights or model')
            self.opened=t;self.next='loaded'
        elif label=='loaded':
            start,read,end,weight,model,table=item
            need(self.asset and self.opened<=start<=read<=end<=t and
                 (weight,model)==(C.WEIGHT,C.MODEL) and len(table)==129 and
                 table==_schema(),'installed model schema or loader clock')
            self.last_end=end;self.load_ref=ref;self.next='operand'
        elif label=='operand':
            if self.near:
                kind,pos,count='near',self.near.popleft(),1
            else:
                kind,pos,count='ht',self.cursor,min(8,len(self.wins)-self.cursor)
            need(count>0 and item==(kind,pos,(count,1,51,51),'<f4'),'foreign batch')
            qs=self.wins[pos:pos+count]
            need(raw==b''.join(exact_crop(self.tensor,self.m.low,q) for q in qs),
                 'wrong chart, input, position or crop orientation')
            self.active=(kind,pos,qs,ref,t);self.next='timed'
        elif label=='timed':
            name,b,submitted,end,gpu_ms=item
            need(name==self.active[0] and self.last_end<=self.active[4]<=b<=submitted<=end<=t
                 and isfinite(gpu_ms) and gpu_ms>=0,'batch interval')
            self.last_end=end;self.timed_ref=ref;self.next='result'
        elif label=='result':
            kind,pos,qs,operand,_=self.active
            need(item==(kind,pos,(len(qs),8),'<f4') and len(raw)==32*len(qs),'HT8 result ABI')
            for j,(q,row) in enumerate(zip(qs,iter_unpack('<8f',raw),strict=True)):
                C.channel119(row)
                if kind=='near':
                    C.compare119(self.rows[q],row)
                else:
                    need(q not in self.rows,'repeated charged window')
                    self.rows[q]=row
                    if len(qs)>1 and min(abs(z-g) for z in row for g in (.50,.65))<=.0001:
                        self.near.append(pos+j)
            if kind=='ht':self.cursor+=len(qs)
            pair=(kind,pos,qs,operand,self.timed_ref,ref)
            self.pairs.append(pair)
            if self.first is None:self.first=pair
            self.next='operand' if self.near or self.cursor<len(self.wins) else 'export'
        elif label=='export':
            rid,start,end,token,rows,risk,remaining,comparison=item
            need(self.m.material_ready_ns<=start<=end<=t and self.last_end<=end and
                 rid==self.rid and remaining==self.after and self.cursor==len(self.wins)
                 and not self.near and tuple(self.rows)==self.wins and
                 bool(self.wins)==bool(self.debit_ref)==bool(self.load_ref)==bool(self.first),
                 'incomplete publication')
            expected=tuple(self.rows.items())
            bits=tuple(sorted(C.low_bits(self.rows)))
            self.token=C.digest('published119',self.m.token,rid,expected,bits,self.after)
            need(C.digest(rows)==C.digest(expected) and risk==bits and token==self.token
                 and comparison==((),()),'not first-page values, risk or token')
            self.tail=ref;self.export_end=end;self.next='commit'
        else:
            raise ValueError('unexpected event')
    def final(self,page):
        need(type(page) is C.Page and not page.terminal and page.material is self.m and
             self.next=='committed' and page.token==self.token and page.order_sha==self.rid and
             type(page.published_ns) is int and page.published_ns>=self.export_end and
             page.receipt==C.pin(self.commit_ref) and page.readers==self.keys and
             page.windows==self.wins and C.digest(tuple(page.vectors.items()))==C.digest(tuple(self.rows.items()))
             and page.risk==page.new_low==C.low_bits(self.rows) and
             (page.lost_support,page.gained_support,page.expired_windows,page.removed_pass,
              page.retained_pass)==C.change(None,self.m,self.rows,self.keys),'foreign or stale page')
        return tuple((k,C.centre(k),self.rows[k[:2]][k[2]] if k[:2] in self.rows else None,
                      C.status(page,k)) for k in self.keys)
