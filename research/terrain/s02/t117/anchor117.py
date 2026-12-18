"""T117/1. Trusted fusion side only. Complete audited returns are a prerequisite.
No object ID, map, planner, trained value, payment or action permission is accepted.
"""
import math
from bisect import bisect_left
from hashlib import sha256
from struct import Struct, pack
from types import MappingProxyType
from typing import NamedTuple

T=100_000_000
N=48845
ROW=Struct('<3fII3fd')
STATE=Struct('<3db')
LEG=Struct('<qdd')
ROOT=(0.,0.,0.,0)

def need(ok,msg):
    if not ok:
        raise ValueError(msg)

def raw(h):
    need(type(h) is str and len(h)==64 and all(c in '0123456789abcdef' for c in h),'digest')
    return bytes.fromhex(h)

def pose(p):
    need(type(p) is tuple and len(p)==4 and type(p[3]) is int and p[3] in (-1,0,1)
         and all(type(v) is float and math.isfinite(v) for v in p[:3]),'pose')
    return STATE.pack(*p)

def legs(seq):
    need(type(seq) is tuple and 1<=len(seq)<=256,'parts')
    out=bytearray()
    for x in seq:
        need(type(x) is tuple and len(x)==3 and type(x[0]) is int and 0<x[0]<=T
             and all(type(a) is float and math.isfinite(a) for a in x[1:]),'leg')
        out.extend(LEG.pack(*x))
    return bytes(out)

class Table(NamedTuple):
    sha: str
    rows: object

def table117(table,expected_table_sha,rolling):
    need(type(table) is bytes and len(table)==56*N and
         sha256(table).digest()==raw(expected_table_sha),'table binding')
    rows=rolling.table(table)
    need(len(rows)==N and min(rows)>=0 and max(rows)<57600 and
         rolling.T==T and rolling.Z==-.005843221999999981,'nominal table')
    return Table(expected_table_sha,MappingProxyType(rows))

class Frame(NamedTuple):
    family: str
    arm: str
    index: int
    begin_ns: int
    end_ns: int
    parent: str
    basis: str
    chain: str
    hit_sha: str
    start: tuple
    cut: tuple
    effective: tuple
    pad_ns: int

def frame101(motion,basis,chain,hits):
    need(type(motion.pad_ns) is int and motion.pad_ns==0,'P101 has no pad')
    return Frame('P101',motion.arm,motion.index,motion.begin_ns,motion.end_ns,
                 motion.parent,basis,chain,sha256(hits).hexdigest(),motion.start,
                 motion.cut,motion.effective,0)

def frame102(frame,joined,chain,hits):
    # The outer validator retains Frame102/Join102 and the actual independently audited cursor.
    p=frame.packet
    need(type(p) is dict and type(p['end_ns']) is int and p['end_ns']==T and
         type(p['pad_ns']) is int and p['pad_ns']==joined.pad_ns and
         legs(p['parts'])==legs(joined.parts) and legs(p['effective'])==legs(joined.effective)
         and pose(p['start'])==pose(joined.start) and pose(p['cut'])==pose(joined.cut),
         'P102 actual packet')
    return Frame('P102',frame.arm,frame.index,frame.begin_ns,frame.end_ns,frame.parent,
                 joined.basis,chain,sha256(hits).hexdigest(),joined.start,joined.cut,
                 joined.effective,joined.pad_ns)

def _validate(old,f,r,hits,wire):
    need(type(f) is Frame and type(r) is Table and wire.T==T and wire.Z==-.005843221999999981,
         'frame, rig')
    need(f.family in ('P101','P102') and type(f.arm) is str and 1<=len(f.arm)<=128
         and all(33<=ord(c)<=126 for c in f.arm),'family or arm')
    i=f.index
    need(type(i) is type(f.begin_ns) is type(f.end_ns) is type(f.pad_ns) is int and
         0<=i<49 and i*T==f.begin_ns and f.end_ns==f.begin_ns+T and 0<=f.pad_ns<T
         and (not f.pad_ns or f.family=='P102'),'time')
    need(type(hits) is bytes and len(hits)<=40*N and len(hits)%40==0 and
         sha256(hits).digest()==raw(f.hit_sha),'sealed hits')
    start,cut,parts=pose(f.start),pose(f.cut),legs(f.effective)
    if old is None:
        need(i==0 and start==pose(ROOT) and parts==LEG.pack(T,0.,0.) and f.pad_ns==0,
             'initial stationary frame')
        prior=bytes(32)
    else:
        need(type(old) is Evidence and i==len(old.history) and old.table_sha==r.sha,
             'prefix or table')
        prev=old.history[-1][0]
        need((prev.family,prev.arm,prev.end_ns,prev.chain)==(f.family,f.arm,f.begin_ns,f.parent)
             and pose(prev.cut)==start,'discontinuous prefix')
        prior=raw(old.version)
    before=0
    for j,(until,d,a) in enumerate(f.effective):
        need(before<until,'slice order')
        dt=until-before
        need(abs(d)*1e9<=dt+.5+1.e-6 and abs(a)/(math.pi/2)*1e9<=dt+.5+1.e-6
             and not (d and a),'slice rate')
        if f.pad_ns and j==len(f.effective)-1:
            need(before==T-f.pad_ns and LEG.pack(until,d,a)==LEG.pack(T,0.,0.),'tail hold')
        elif i and f.family=='P102':
            need(d or a,'unspecified P102 hold')
        before=until
    need(before==T and (i==0 or any(d or a for _,d,a in f.effective)),'partial or empty')
    end,g=wire._end(f.start[:3],f.start[3],f.effective)
    need(pose((*end,g))==cut,'actual cut')
    need(f.parent!=f.chain and (not old or all(k.chain!=f.chain for k,_ in old.history)),
         'repeated source')
    h=sha256(b'T117/1\0'+prior+raw(r.sha)+f.family.encode()+f.arm.encode()+b'\0')
    h.update(pack('<Bqqq',i,f.begin_ns,f.end_ns,f.pad_ns)+start+cut+parts)
    h.update(raw(f.parent)+raw(f.basis)+raw(f.chain)+raw(f.hit_sha))
    return h.hexdigest()

class Witness(NamedTuple):
    q: tuple
    index: int
    row: int
    beam: int
    offset_ns: int
    fire_ns: int
    piece: int
    tail: bool
    pose: tuple
    origin: tuple
    point: tuple
    distance: float
    band: str
    down: bool

def _one(f,r,j,row,plan,rolling):
    x,y,z,b,t,ox,oy,oz,d=row
    need(b in r.rows and r.rows[b][0]==t and 0<=t<T and .2<=d<=15.
         and all(map(math.isfinite,(x,y,z,ox,oy,oz))),'slot, offset or hit')
    cal=r.rows[b][1]
    p=rolling.where(plan,t)
    need(rolling.transform(p,cal,d)==pack('<6f',ox,oy,oz,x,y,z),'optical origin or endpoint')
    band='H' if z<-.04 or .04<z<.885 else 'G' if z<=.04 else 'A'
    return Witness((math.floor(x/.04+.5),math.floor(y/.04+.5)),f.index,j,b,t,f.begin_ns+t,
                   bisect_left(plan[0],t),t>T-f.pad_ns,p,(ox,oy,oz),(x,y,z),d,band,
                   cal[5]<0 and z<oz)

def iter117(f,r,hits,*,rolling):
    """Exhaust to verify. Never publish a partial iterator as a frame."""
    need(type(hits) is bytes and len(hits)<=N*40 and len(hits)%40==0 and
         sha256(hits).digest()==raw(f.hit_sha),'hit bytes')
    plan=rolling.cuts(f.start[:3],f.effective)
    b=t=-1
    for j,row in enumerate(ROW.iter_unpack(hits)):
        w=_one(f,r,j,row,plan,rolling)
        need(w.beam>b and w.offset_ns>t,'order')
        b,t=w.beam,w.offset_ns
        yield w

class Evidence(NamedTuple):
    version: str
    table_sha: str
    history: tuple              # (Frame, projected version), no old point arrays
    first: object               # q -> (i,row), first downward G, including denied
    veto: object                # q -> (i,row), first hard strike, never rolled off
    ground: frozenset           # G even if not down
    current: object             # q -> ALL downward G in THIS packet, including denied
    hard_now: frozenset
    live: frozenset             # historical downward G minus cumulative hard
    now: frozenset              # this packet downward G minus cumulative hard
    ever: frozenset             # ever live at a published boundary
    new: frozenset
    withdrawn: frozenset
    hits: int
    seen: frozenset             # all raw XY, not a support or a service count
    rows_by_cell: object        # current raw row indices, including high-only and veto

def fold117(old,f,r,hits,*,rolling,wire):
    version=_validate(old,f,r,hits,wire)
    first={} if old is None else dict(old.first)
    veto={} if old is None else dict(old.veto)
    ground=set() if old is None else set(old.ground)
    current={}; rows={}
    hard=set()
    for w in iter117(f,r,hits,rolling=rolling):
        rows.setdefault(w.q,[]).append(w.row)
        if w.band=='H':
            veto.setdefault(w.q,(f.index,w.row))
            hard.add(w.q)
        elif w.band=='G':
            ground.add(w.q)
            if w.down:
                first.setdefault(w.q,(f.index,w.row))
                current.setdefault(w.q,[]).append(w)
    live=frozenset(first).difference(veto)
    now=frozenset(current).difference(veto)
    prev=frozenset() if old is None else old.live
    ever=frozenset() if old is None else old.ever
    gained=live-ever
    loss=prev-live
    need(gained==live-prev and gained<=now and loss==prev&hard and
         (ever-live)<=veto.keys(),'revocation invariant')
    seen=(frozenset() if old is None else old.seen).union(rows)
    history=(() if old is None else old.history)+((f,version),)
    return Evidence(version,r.sha,history,MappingProxyType(first),MappingProxyType(veto),
                    frozenset(ground),MappingProxyType({q:tuple(ws) for q,ws in current.items()}),
                    frozenset(hard),live,now,ever|live,gained,loss,len(hits)//40,
                    seen,MappingProxyType({q:tuple(js) for q,js in rows.items()}))

def resolve117(s,r,ref,hits,*,rolling):
    """Look up a retained compact locator in the caller's sealed packet, without re-casting."""
    i,j=ref
    need(type(i) is type(j) is int and 0<=i<len(s.history) and r.sha==s.table_sha,
         'locator version')
    f,version=s.history[i]
    need(type(hits) is bytes and 0<=j<len(hits)//40 and sha256(hits).digest()==raw(f.hit_sha),
         'locator packet')
    return version,_one(f,r,j,ROW.unpack_from(hits,j*40),rolling.cuts(f.start[:3],f.effective),rolling)

def attribute117(s,version,q,beam,offset_ns):
    """Match an observed slot, not predicted visibility. Only usable current witnesses returned."""
    need(type(q) is tuple and len(q)==2 and all(type(i) is int for i in q)
         and type(beam) is type(offset_ns) is int and 0<=beam<57600 and 0<=offset_ns<T,
         'key syntax')
    if raw(version)!=raw(s.version):
        return 'different_version',None
    if q in s.veto:
        return ('hard_current' if q in s.hard_now else 'hard_history'),None
    if q not in s.current:
        return ('history_only' if q in s.first else 'no_down_anchor'),None
    for w in s.current[q]:
        if w.beam==beam and w.offset_ns==offset_ns:
            return 'current_exact',w
    return 'other_slot',None

def stats117(old,s):
    need(type(s) is Evidence and ((old is None and len(s.history)==1) or
         (old is not None and len(s.history)==len(old.history)+1
          and s.history[-2][1]==old.version)),'comparison prefix')
    prev=frozenset() if old is None else old.live
    local=frozenset(s.current)-s.hard_now
    def diff(p):
        return len(p),len(p-s.live),len(s.live-p)
    return dict(i=len(s.history)-1,version=s.version,rows=s.hits,seen=len(s.seen),
                down_rows=sum(map(len,s.current.values())),down_keys=len(s.current),
                down_seen=len(s.first),hard_now=len(s.hard_now),hard=len(s.veto),
                current_net=len(s.now),historical_only=len(s.live-s.now),live=len(s.live),
                ever=len(s.ever),new=len(s.new),withdrawn=len(s.withdrawn),retained=len(prev&s.live),
                stopped_by_old=len(local-s.live),permanent=diff(s.ever),local_only=diff(local),
                current_latched=diff(s.now),all_ground=diff(s.ground.difference(s.veto)))

def match117(s,*,arm,index,parent,table_sha,start,effective,pad_ns,q,beam,offset_ns):
    """Bind a previously committed query to the actual firing, not to a semantic surface."""
    f=s.history[-1][0]
    if (type(index) is not int or type(pad_ns) is not int or arm!=f.arm or index!=f.index
        or raw(parent)!=raw(f.parent) or raw(table_sha)!=raw(s.table_sha)
        or pose(start)!=pose(f.start) or legs(effective)!=legs(f.effective) or pad_ns!=f.pad_ns):
        return 'different_source',None
    return attribute117(s,s.version,q,beam,offset_ns)
