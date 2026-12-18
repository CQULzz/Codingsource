"""P113/1. Trusted endpoints only. No discovery, setter for grants or fallback."""
from hashlib import sha256
from struct import pack, unpack_from
from typing import NamedTuple
from time import monotonic_ns

if __package__:
    from research.sim.s02.p110.clock110 import (
        Epoch, Claim, Limits, Session110, validate_epoch, clock, need, pin, WINDOW)
else:  # precisely these same pinned P110 bytes in the private flat source closure
    from clock110 import (Epoch, Claim, Limits, Session110, validate_epoch,
                          clock, need, pin, WINDOW)

SLOT = 15000
KEY = 6352


class Safety(NamedTuple):
    gid: bytes                       # original rmw publisher identity
    physical: int                    # hard expiry of execution, not map delivery
    tx_bound: int                    # certified U through V, inclusive ns
    step_bound: int                  # certified through Step return incl. nested ticks
    domain: int                      # 1 whole-order, 2 explicitly distinct effect clock
    authority: str                   # separate reviewed safety and grant original


def lasting(e, limits, previous):
    validate_epoch(e)
    need(type(limits) is Limits, 'persistent limits')
    for x in (*limits, previous):
        clock(x, e.wall)
    return min(*limits, previous)


def ceiling(e, persistent, lower, single):
    clock(persistent, e.wall)
    clock(single, e.wall)
    if lower is None:
        return min(persistent, single)
    clock(e.start, lower, e.wall)
    return min(persistent, single, lower+WINDOW)


def interval113(*,lower,upper,begin,end,earlier):
    """Diagnostic ONLY. External evidence must enclose this page's first
    ingress A in [lower,upper] and the next send in [begin,end].
    Evidence of a strict violation can survive a missing return.
    Never used to authorize, renew or repair a call.
    """
    clock(lower,upper,begin)
    clock(earlier)
    if end is not None:
        clock(begin,end)
    if begin>=min(earlier,upper+WINDOW):
        return 'outside-if-sent'
    if end is None:
        return 'missing-return'
    if end<min(earlier,lower+WINDOW):
        return 'inside-if-authenticated'
    return 'not-proved'


def key113(a, mac, cdr, cap, safety, digest):
    """Wire for comparison with the independent, read-only grant; not a signature.
    digest is pinned P56.digest. The witness constructs its own expected bytes.
    """
    need(type(a) is Claim and type(safety) is Safety and type(cdr) is bytes and
         0<len(cdr)<=65536 and type(a.index) is int and 0<=a.index<3, 'order input')
    e=a.epoch
    validate_epoch(e)
    s=safety
    need(type(s.gid) is bytes and len(s.gid)==24 and any(s.gid) and
         type(s.domain) is int and s.domain in (1,2), 'publisher and horizon')
    clock(e.start,a.checked,a.expires,a.ceiling,cap,e.wall)
    clock(a.expires,s.physical,cap)
    clock(s.tx_bound)
    clock(s.step_bound)
    need(a.checked<min(s.physical,a.expires) and
         (s.domain==2 or s.physical==a.expires), 'no authority for later effect')
    # Both signed order preimage and original step MAC are mandatory. Never
    # derive the order linkage or the earlier ceiling from the submitted CDR.
    anch = ['P113/1',digest(e),pin(a.ticket),pin(a.reservation),pin(a.parent),
            pin(a.command),pin(a.nonce),pin(a.raw_digest),a.permit,pin(a.previous_mac),
            pin(mac),sha256(cdr).hexdigest(),pin(s.authority),cap]
    rows=a.wire
    need(type(rows) is tuple and 1<=len(rows)<=256,'wire length')
    buf=pack('<32s32s32s24s11Q',bytes.fromhex(pin(digest(e))),bytes.fromhex(a.ticket),
             bytes.fromhex(pin(digest(anch))),s.gid,a.index,e.start,e.wall,a.checked,
             a.expires,a.ceiling,s.physical,s.tx_bound,s.step_bound,s.domain,len(rows))
    last=0
    for t,d,r in rows:
        need(type(t) is int and last<t<=100000000 and type(d) is type(r) is bytes
             and len(d)==len(r)==8, 'position')
        buf+=pack('<Q',t)+d[::-1]+r[::-1]
        last=t
    need(last==100000000, 'incomplete wire')
    return buf.ljust(KEY,b'\0')


def decode113(expected, report):
    """Independent cell-layout read; cannot establish custody/clock authority."""
    need(type(expected) is bytes and len(expected)==KEY and
         type(report) is bytes and len(report)==SLOT, 'receipt ABI')
    tx,rx,u,v,r=unpack_from('<5Q',report)
    i,b,w,checked,expires,top,phys,tx_max,step_max,domain,n=unpack_from('<11Q',expected,120)
    need(tx==4 and rx==3 and report[40:6392]==expected and
         report[6392:6416]==expected[96:120] and
         unpack_from('<2Q',report,6416)==(i*100000000,n) and
         report[6432:12576]==expected[208:], 'different execution, wire or source')
    clock(b,checked,u,v)
    clock(u,r)
    need(u+tx_max<expires and v-u<=tx_max and r<expires and r<phys,'late submission')
    states=tuple(unpack_from('<3Q',report,12576+24*j) for j in range(101))
    ok,lo,hi=states[0]
    clock(r,lo,hi)
    need(ok==2 and lo<expires and lo+step_max<phys and hi-lo<=step_max,'late Step')
    last=lo
    for ok,x,y in states[1:]:
        clock(last,x,y,hi)
        need(ok==2, 'incomplete tick')
        last=y
    return u,v,r,lo,hi


class Private113(Session110):
    """Substitute only for the private timelane. Original cell owns all ROS calls.
    owner supplies independently pre-bound read and durability interfaces.
    """
    def __init__(self,p,owner,abi,digest):
        import ctypes as c
        self.state='failed'
        self.p,self.owner,self.e=p,owner,owner.epoch
        e=self.e
        self.persist=lasting(e,owner.start_limits,e.wall)
        cfg=p.req
        self.last=clock(cfg['start']['mono'])
        need(self.last==e.start and cfg['tag']==e.run and cfg['key']=='in_rate'
             and type(cfg['limit']) is int and cfg['limit']==240 and
             not hasattr(p,'subs') and owner.confirm_start(e,owner.start_limits,cfg) is True,
             'initial session')
        self.abi,self.digest=abi,digest
        for fn,args in ((abi.p113_attach,[c.c_char_p]),
                        (abi.p113_stage,[c.c_uint,c.c_char_p,c.c_uint64]),
                        (abi.p113_begin,[c.c_uint,c.c_uint64]),
                        (abi.p113_return,[c.c_uint,c.c_uint64,c.c_uint64]),
                        (abi.p113_close,[c.c_uint,c.c_void_p,c.c_uint64]),
                        (abi.p113_halt,[])):
            fn.argtypes=args
            fn.restype=c.c_int
        need(abi.p113_attach(bytes.fromhex(pin(digest(e))))==1,'private attach')
        self.i,self.spent=0,set()
        self.edge=self.parent=self.mac=None
        self.bound=self.persist
        self.pre=self._read(self.bound)
        need(self.pre>e.start,'subscriber origin')
        self.state='creating'

    def reserve(self,i,parent,before,received,limits):
        self._enter('ready')
        self._live()
        need(type(i) is int and i==self.i<3 and self.p.count==i, 'slot')
        if i:
            need(self.parent==parent and self.mac==before, 'prior receipt')
        self.last=clock(self.last,received)
        self.persist=lasting(self.e,limits,self.persist)
        self.bound=ceiling(self.e,self.persist,None if not i else self.edge[1],self.e.wall)
        self.parent,self.mac=pin(parent),pin(before)
        self._read(self.bound)
        need(self.owner.check_reserve(self.e,i,parent,before,received,limits) is True,
             'reserve witness')
        self.state='reserved'

    def stage(self,raw,permit,nonce,expires,received,step_mac,digest):
        need(digest is self.digest, 'digest source')
        super().stage(raw,permit,nonce,expires,received,step_mac,digest)
        self.step_mac=pin(step_mac)

    def prepare(self,i,cmd):
        super().prepare(i,cmd)
        self._enter('armed')
        self.k=key113(self.a,self.step_mac,self.body,self.persist,
                      self.owner.safety(self.a),self.digest)
        need(self.abi.p113_stage(i,self.k,len(self.k))==1,'independent key mismatch')
        self._read(self.a.expires)
        self.state='armed'

    def publish(self,cmd,origin,timely):
        self._enter('armed')
        self._live()
        p,a=self.p,self.a
        need(p.frames[-1][0]=='planar_trajectory' and p.frames[-1][2]==self.body and
             p.count==a.index==self.i and p.deadline==a.expires and cmd is self.cmd
             and ((not self.i and origin is None) or
                  (self.i and type(origin) is int and origin==self.edge[2])), 'changed order')
        self.u=p.pub_ns=self._read(a.expires)
        if self.i:
            timely(origin,self.u)
        need(self.abi.p113_begin(self.i,self.u)==1,'not offered')
        try:
            self.pub.publish(cmd)
        except BaseException:
            self.abi.p113_return(self.i,monotonic_ns(),0)
            raise
        self.v=monotonic_ns()
        need(self.abi.p113_return(self.i,self.v,1)==1,'unknown or late publication')
        self.last=clock(self.u,self.v)
        need(self.v<a.expires,'return boundary')
        if self.i:
            timely(origin,self.v)
        self.state='published'
        return self.v

    def physics(self,stream):
        import ctypes as c
        self._enter('published')
        self._live()
        out=c.create_string_buffer(SLOT)
        need(self.abi.p113_close(self.i,out,SLOT)==1,'missing execution')
        raw=out.raw
        u,v,r,lo,hi=decode113(self.k,raw)
        need((u,v)==(self.u,self.v) and self.owner.keep_execution(
             self.a,self.step_mac,self.body,pin(stream),raw) is True,'unheld physical evidence')
        self.state='recorded'

    def sent(self,stream,mac):
        self._enter('recorded')
        self.state='published'
        super().sent(stream,mac)    # stores (old bound, U, callback); do not roll old bound forward
