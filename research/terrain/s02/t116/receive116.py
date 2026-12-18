"""T116/1. Consumer sees only ordered 40 B rows, never an optical object label."""
from collections import Counter
from hashlib import sha256
from math import floor, isfinite
from struct import Struct
from types import MappingProxyType
from typing import NamedTuple

ROW=Struct('<3fII3fd')
PERIOD=100000000

class Cell(NamedTuple):
    counts: tuple                 # horizontal band / hard / other
    first: tuple                  # (index, row, beam, offset_ns, z)
    last: tuple
    first_by: tuple               # first witness of each class
    pages: tuple                  # bit set for every contributing packet per class
    min_z: float
    max_z: float

class Prefix(NamedTuple):
    index: int
    end_ns: int
    digest: str
    cells: object
    possible: frozenset
    rows: int

def need(ok,reason):
    if not ok:
        raise ValueError(reason)

def xy116(x,y):
    return floor(x/.04+.5),floor(y/.04+.5)

def band116(z):
    if .04<z<.885 or z<-.04:
        return 1
    return 0 if -.04<=z<=.04 else 2

def inside116(q):
    # Whole closed cell, fixed centre (0,0); units are 2 cm half-cells.
    return (2*abs(q[0])+1)**2+(2*abs(q[1])+1)**2<=150**2

def fold116(previous,*,index,begin_ns,end_ns,hits):
    """Model only. Caller owns chain authentication, original row bytes and horizontal datum."""
    need(type(index) is type(begin_ns) is type(end_ns) is int and 0<=index<49 and
         begin_ns==index*PERIOD and end_ns==begin_ns+PERIOD,'epoch')
    need((previous is None and index==0) or
         (type(previous) is Prefix and previous.end_ns==begin_ns and previous.index+1==index),
         'source continuity')
    need(type(hits) is bytes and len(hits)%40==0 and len(hits)<=48845*40,'hit layout')
    old={} if previous is None else previous.cells
    cells=dict(old)
    possible=set() if previous is None else set(previous.possible)
    prior=bytes(32) if previous is None else bytes.fromhex(previous.digest)
    token=sha256(b'T116/1:raw'+prior+end_ns.to_bytes(8,'little')+hits).hexdigest()
    last_beam=last_offset=-1
    for n,(x,y,z,b,t,ox,oy,oz,d) in enumerate(ROW.iter_unpack(hits)):
        need(last_beam<b<57600 and last_offset<t<PERIOD and .2<=d<=15. and
             all(map(isfinite,(x,y,z,ox,oy,oz))),'order, range or coordinate')
        last_beam,last_offset=b,t
        q=xy116(x,y)
        k=band116(z)
        ref=(index,n,b,t,z)
        prev=cells.get(q)
        if prev is None:
            prev=Cell((0,0,0),ref,ref,(None,)*3,(0,0,0),z,z)
        counts=list(prev.counts)
        rows=list(prev.first_by)
        masks=list(prev.pages)
        counts[k]+=1
        masks[k]|=1<<index
        if rows[k] is None:
            rows[k]=ref
        cells[q]=Cell(tuple(counts),prev.first,ref,tuple(rows),tuple(masks),
                      min(prev.min_z,z),max(prev.max_z,z))
        # T89 native origin uncertainty envelope. No shift of T72 raw veto.
        a,c=q
        for i in (a-1,a,a+1):
            if abs(.04*i-x)<=.0201:
                for j in (c-1,c,c+1):
                    if abs(.04*j-y)<=.0201:
                        possible.add((i,j))
    need(cells.keys()<=possible,'source envelope')
    return Prefix(index,end_ns,token,MappingProxyType(cells),frozenset(possible),
                  (0 if previous is None else previous.rows)+len(hits)//40)

def keysets(s):
    g={q for q,c in s.cells.items() if c.counts[0]}
    v={q for q,c in s.cells.items() if c.counts[1]}
    other={q for q,c in s.cells.items() if c.counts[2]}
    return g,v,other

def _earliest(s,keys,by=None):
    if not keys:
        return None
    def stamp(q):
        c=s.cells[q]
        if by is None:
            return c.first
        if by=='conflict':
            return max(c.first_by[0],c.first_by[1])
        return c.first_by[by]
    q=min(keys,key=stamp)
    c=s.cells[q]
    return dict(q=q,at=stamp(q),first=c.first,last=c.last,first_by=c.first_by,counts=c.counts,
                pages=c.pages,z_span=(c.min_z,c.max_z))

def compare116(state):
    s=state
    g,v,a=keysets(s)
    pool=set(s.cells)
    clear=g-v
    same={q for q in g&v if s.cells[q].pages[0]&s.cells[q].pages[1]}
    bit=1<<s.index
    def status(i):
        return {q for q,c in s.cells.items() if band116(c[i][4])==0}
    proposals={'all_xy':pool,'first':status(1),'last':status(2),'any_ground':g,
               'only_ground':clear-a,
               'recent_packet':{q for q,c in s.cells.items()
                                 if c.pages[0]&bit and not c.pages[1]&bit}}
    above_and_usable=a&clear
    def compare(p):
        bad=p-clear
        return dict(kept=len(p),extra=len(bad),missed=len(clear-p),veto_included=len(p&v),
                    unsupported=len(bad-v),earliest_hard=_earliest(s,p&v,1),
                    example_miss=_earliest(s,clear-p))
    first=proposals['first']
    last=proposals['last']
    return dict(index=s.index,end_ns=s.end_ns,token=s.digest,rows=s.rows,unique=len(pool),
                duplicates=s.rows-len(pool),
                rows_by_band=[sum(c.counts[j] for c in s.cells.values()) for j in range(3)],
                distinct_by_band=[len(r) for r in (g,v,a)],
                mixed_ground_hard=len(g&v),mixed_same_packet=len(same),
                mixed_only_across=len((g&v)-same),
                first_g_then_hard=len(first&v),last_g_after_hard=len(last&v),
                first_conflict=_earliest(s,g&v,'conflict'),
                first_in_packet=_earliest(s,same,'conflict'),
                first_only_across=_earliest(s,(g&v)-same,'conflict'),
                first_false=_earliest(s,first&v,1),last_false=_earliest(s,last&v),
                high_ground_no_hard=len(above_and_usable),high_example=_earliest(s,above_and_usable),
                high_only=len(a-(g|v)),temporal_keys=sum(sum(c.counts)>1 for c in s.cells.values()),
                multi_packet=sum(c.first[0]!=c.last[0] for c in s.cells.values()),
                span_over_4cm=sum(c.max_z-c.min_z>.04 for c in s.cells.values()),
                candidate=len(clear),in_prior=sum(map(inside116,clear)),
                outside_prior=sum(not inside116(q) for q in clear),
                hard_in_prior=sum(map(inside116,v)),
                native_envelope=len(s.possible),direct_lower=0,
                effective_direct_upper=len(s.possible-v),
                alternatives={k:compare(p) for k,p in proposals.items()})

def transition116(prev,cur):
    need((prev is None and cur.index==0) or (prev is not None and cur.index==prev.index+1),'transition')
    og,ov=(set(),set()) if prev is None else keysets(prev)[:2]
    g,v,_=keysets(cur)
    a,b=og-ov,g-v
    need(ov<=v and a-b==a&(v-ov),'latched conflict')
    return dict(new_xy=len(set(cur.cells)-(set() if prev is None else set(prev.cells))),
                new_hard=len(v-ov),kept_hard=len(ov&v),new_ground=len(g-og),
                retained=len(a&b),gained=len(b-a),withdrawn=len(a-b),
                first_withdrawn=_earliest(cur,a-b,1),veto_never_released=True)

def compare_end116(correct,wrong):
    g,v,_=keysets(correct)
    gw,vw,_=keysets(wrong)
    observed,predicted=g-v,gw-vw
    conflict=predicted&v
    return dict(extra=len(predicted-observed),lost=len(observed-predicted),
                hard_missed=len(v-vw),hard_added=len(vw-v),false_over_hard=len(conflict),
                first_lost_hard=_earliest(correct,v-vw,1),first_invented_hard=_earliest(wrong,vw-v,1),
                first_false_open=_earliest(correct,conflict,1))
