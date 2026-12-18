"""T119/1. Pure coordinate, ledger and consumer checks. No tensor, sample or device provider."""
from dataclasses import dataclass
from hashlib import sha256
from math import floor,isfinite
from typing import NamedTuple
from struct import pack
import json

T=100_000_000
AGE=30_000_000_000
SIDE=241
OFF=((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))
MODE='BV-native-CuPy-HT8/1'
PROFILE='00dc38c5c963f14606a64afd436822d97adac7065105d8cfd89ea34bf98d7e63'
AUX='465c88d472cf864ec00c8a84e4b605fca864fefa1d9998e68e4533282b924289'
MODEL='1e5a061196c21718ba377589f466cb723df4f136051ab871cc547e4f29e23c3c'
WEIGHT='0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4'

def need(ok,msg):
    if not ok: raise ValueError(msg)

def pin(s):
    need(type(s) is str and len(s)==64 and s!='0'*64 and
         all(c in '0123456789abcdef' for c in s),'missing identity')
    return s

def digest(*v):
    return sha256(json.dumps(v,allow_nan=False,ensure_ascii=True,separators=(',',':')).encode()).hexdigest()

def mode119(kind,device):
    need(type(kind) is str and kind==MODE and type(device) is int and device==0,'BV GPU only')

def xy(v):
    need(type(v) is tuple and len(v)==2 and all(type(i) is int for i in v),'integer XY')
    return v

def cell(x,y):
    need(all(type(z) in (float,int) and isfinite(z) for z in (x,y)),'world coordinate')
    return floor(x/.04+.5),floor(y/.04+.5)

def inside(q):
    x,y=xy(q)
    return (2*abs(x)+1)**2+(2*abs(y)+1)**2<=150**2

def within(low,q):
    a,b=xy(low);x,y=xy(q)
    return a<=x<a+SIDE and b<=y<b+SIDE

def crop(low,q):
    need(within(low,q),'outside 241')
    return tuple(slice(240-i+l,291-i+l) for i,l in zip(q,low))

def world(low,row,col):
    xy((row,col))
    need(0<=row<291 and 0<=col<291,'tensor index')
    x,y=xy(low)
    return x+265-row,y+265-col

def centre(k):
    need(type(k) is tuple and len(k)==4 and all(type(v) is int for v in k)
         and 0<=k[2]<8 and k[3] in (50,65),'absolute direction')
    dx,dy=OFF[k[2]]
    return k[0]-dx,k[1]-dy

def order(mandatory,words,scorable,remaining,terminal):
    """Each family is a tuple of ordered key tuples. Include rejected and unselected words."""
    need(type(mandatory) is type(words) is tuple and type(scorable) is frozenset
         and type(terminal) is bool and type(remaining) is int and remaining>=0,'book')
    need((not terminal and len(mandatory)==3) or (terminal and not mandatory and not words),'terminal/three layers')
    keys={};wins={}
    for part in mandatory+words:
        need(type(part) is tuple,'unordered readers')
        for k in part:
            centre(k);keys[k]=None
            if k[:2] in scorable:wins[k[:2]]=None
    need(len(wins)<=remaining,'no partial payment')
    return tuple(keys),tuple(wins)

def time119(i,begin,end,received,now,expires):
    need(all(type(n) is int for n in (i,begin,end,received,now,expires))
         and i>=0 and begin==T*i and end==begin+T and
         0<received<=now<expires<=received+AGE,'stale or foreign clock')

def phase119(z):
    need(type(z) is float and isfinite(z),'registered height')
    return 'hard' if z<-.04 or .04<z<.885 else 'ground' if z<=.04 else 'above'

def channel119(v):
    need(type(v) is tuple and len(v)==8 and all(type(z) is float and isfinite(z)
         and 0<=z<=1 and z==float32(z) for z in v),'need eight original FP32 channels')

def float32(x):
    from struct import unpack
    return unpack('<f',pack('<f',x))[0]

def compare119(a,b):
    channel119(a);channel119(b)
    need(all(abs(x-y)<=.0001 and all((x<g)==(y<g) for g in (.5,.65))
             for x,y in zip(a,b)),'near-gate disagreement')

def source(q,low,veto,direct):
    xy(q)
    if q in veto:return 'veto'
    if not within(low,q):return 'outside'
    if q in direct:return 'direct'
    return 'prior_only' if inside(q) else 'unknown'

def tag(k,low,direct,veto,history,scorable,scores):
    c=centre(k);q=k[:2]
    a,b=(source(p,low,veto,direct) for p in (q,c))
    if 'veto' in (a,b):return 'veto'
    if q in scores:
        need(q in scorable and q in direct,'unbacked vector')
        channel119(scores[q])
        if scores[q][k[2]]<k[3]/100:return 'input_low'
    if k in history:return 'latched_low'
    if 'outside' in (a,b):return 'outside'
    if b=='unknown':return 'centre_unknown'
    if a=='unknown':return 'front_unknown'
    if q in scores:return 'input_pass'
    if q in scorable:return 'unresolved'
    if inside(q) and inside(c):return 'prior_direction'
    return 'no_context' if a=='direct' else 'no_direct_front'

@dataclass(frozen=True,eq=False)
class Material:
    binding:tuple
    token:str
    low:tuple
    root:tuple
    raw:frozenset
    accepted:frozenset
    measured:frozenset
    source_ns:object
    same_xy_proven:frozenset
    direct:frozenset
    visited:frozenset
    unvisited:frozenset
    veto:frozenset
    raw_hard:frozenset
    map_hard:frozenset
    prior:frozenset
    context:frozenset
    scorable:frozenset
    history:frozenset
    tensor_sha:object
    material_ready_ns:int
    def support(self,q):
        return source(q,self.low,self.veto,self.direct)

    @property
    def prior_only(self):
        return self.prior-self.direct-self.veto

class Page(NamedTuple):
    material:Material
    token:str
    order_sha:str
    readers:tuple
    windows:tuple
    vectors:object
    risk:frozenset
    new_low:frozenset
    lost_support:frozenset
    gained_support:frozenset
    expired_windows:frozenset
    removed_pass:tuple
    retained_pass:tuple
    receipt:str
    published_ns:int
    terminal:bool

def low_bits(vectors):
    out=set()
    for q,v in vectors.items():
        xy(q);channel119(v)
        out.update((*q,k,g) for k,z in enumerate(v) for g in (50,65) if z<g/100)
    return frozenset(out)

def status(page,key):
    m=page.material
    return tag(key,m.low,m.direct,m.veto,m.history,m.scorable,page.vectors)

def change(previous,m,vectors,readers):
    """Compare only common readers. Non-requisition is not an observed edge reversal."""
    supported=(m.direct|m.prior)-m.veto
    if previous is None:return frozenset(),supported,frozenset(),(),()
    prev=previous.material
    active=set(readers)
    old=tuple(k for k in previous.readers if k in active and
              status(previous,k) in ('prior_direction','input_pass'))
    now={k:tag(k,m.low,m.direct,m.veto,m.history,m.scorable,vectors) for k in old}
    removed=tuple((k,now[k]) for k in old if now[k] not in ('prior_direction','input_pass'))
    kept=tuple(k for k in old if now[k] in ('prior_direction','input_pass'))
    prior_supported=(prev.direct|prev.prior)-prev.veto
    return (prior_supported-supported,supported-prior_supported,
            frozenset(previous.vectors).difference(vectors),removed,kept)

def segment119(page,body,keys):
    """Trusted evidence only. The caller must prove that body includes the full sweep,
    both stops and every intermediate turn, and bind the ordered keys to this occurrence."""
    need(not page.terminal and type(body) is frozenset and body and type(keys) is tuple,
         'missing swept area or terminal')
    need(all(centre(k) in body and k in page.readers for k in keys),'unrequested or foreign reader')
    b=tuple((q,page.material.support(q)) for q in sorted(body))
    g=tuple((k,status(page,k)) for k in keys)
    errors=tuple((q,v) for q,v in b if v not in ('direct','prior_only'))
    denied=tuple((k,v) for k,v in g if v not in ('prior_direction','input_pass'))
    hard=any(v in ('veto','latched_low','input_low') for _,v in errors+denied)
    return ('rejected' if hard else 'unknown' if errors or denied else 'supported',
            errors,denied,tuple(q for q,v in b if v=='prior_only'),g)
