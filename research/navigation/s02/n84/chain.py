"""C73 causality and ownership checks. T72 and the execution owner retain the source."""
from collections.abc import Mapping
from time import monotonic_ns
from math import isfinite,remainder,tau
from .access import need,wire,HORIZON,integer,pose,sha,current,LIMIT,TICK,kind_of

def clocks(received,material,published,now,prior):
    need(all(integer(v) for v in (received,material,now,prior)) and 0<received<=material<=now
         and prior<received and (published is None or integer(published) and material<=published<=now)
         and now-received<LIMIT,'host deadline, duplicate or causality')
def index(i,expected,begin,end,version):
    need(all(integer(v) for v in (i,expected,begin,end,version)) and 0<=i<=2
         and i==expected and begin==i*TICK and end==begin+TICK and version==i+1,
         'sequence, version or time')
    return i<2
def same(a,b):
    return (len(a)==len(b)==3 and all(type(x) in (int,float) and isfinite(x) for x in (*a,*b))
         and max(abs(a[0]-b[0]),abs(a[1]-b[1]),abs(remainder(a[2]-b[2],tau)))<2e-7)
def center_of(c):
    need(type(c) in (tuple,list) and len(c)==2 and
         all(type(x) in (float,int) and isfinite(x) for x in c),'fixed center')
    return tuple(c)
def packet_digest(stream,run,i,parts):
    need(sha(stream) and integer(i) and i in (1,2),'first command requires a predecessor')
    wire.wire_parts(parts)
    return wire.digest([stream,run,i,tuple((t,float(d),float(a)) for t,d,a in parts)])

class Chain:
    def __init__(self,run_id,kind,center,owner):
        need(type(run_id) is str and run_id.strip() and owner is not None,'task binding')
        self.run=run_id;self.kind=kind;self.mode=kind_of(kind);self.center=center_of(center)
        need(self.center==(0.,0.),'unregistered Indoor centre')
        self.owner=owner;self.owner_id=None;self.startup=None
        self.prev=None;self.stream=None;self.root=(*self.center,0.,0);self.last=-1
        self.next=0;self.offered={};self.seen=set();self.pending=None
    def inspect(self,p,phase,token,now,gear):
        need(isinstance(p,Mapping) and current(p,self.owner,token,now,phase),'not current T72')
        i=p['i'];decision=index(i,self.next,p['source_ns'],now,p['version'])
        need(p["contract_sha256"]=="dbbae47f19580b2ec902285020f03c1ca5a87b65dd9e5db81f239b1566f45c63"
             and p["prior_sha256"]=="26aaf4d114b4a7de8fd9440fc2aa5c3a48fd54f255e0e017966d82a6dd2fe9b8"
             and p["clock_domain"]==("gazebo_paused" if self.mode=="G3" else "offline_frozen")
             and p["prior_stream"]==self.stream and p["start_gear"]==self.root[3], "clock or parent binding")
        need(p['mode']==self.mode and p['run_id']==self.run and p['source_kind']==self.kind
             and center_of(p['center'])==self.center and p['parent']==self.prev and
             (self.next==0 or (p['owner_id']==self.owner_id and p['startup_sha256']==self.startup)),
             'changed profile, source, parent, owner or prior')
        need(all(sha(p[k]) for k in ('stream','command_sha256','material_token','source_digest',
                  'startup_sha256','receipt_sha256','prefix_sha256'))
             and p['stream'] not in self.seen and token not in self.seen and p['material_token'] not in self.seen,
             'missing signature or replayed page')
        need((phase=='material')==(p['material_token']==token) and
             (phase=='material')==(p['published_mono_ns'] is None) and
             p['material_ready_ns']==now and p['decision_page'] is decision,'publication or scope')
        clocks(p['received_mono_ns'],p['material_ready_mono_ns'],p['published_mono_ns'],monotonic_ns(),self.last)
        if p['ht_delivery_ns'] is not None:
            need(decision and phase=='published' and p['ht_delivery_ns']==now
                 and p['material_ready_mono_ns']<=p['ht_delivery_mono_ns']<=p['published_mono_ns'],
                 'delivery after cutoff')
        else:need(p['ht_delivery_mono_ns'] is None,'missing HT clock')
        root=tuple(p['root'])
        need(integer(gear) and pose(root) and integer(p['incoming']) and gear==p['incoming']==root[3]
             and same(p['source_pose'],self.root[:3]),'start, root or gear mismatch')
        if i==0:
            need(gear==0 and same(root[:3],self.root[:3]),'unverified cold start')
        else:
            parts=self.offered.get(p['command_sha256'])
            need(parts is not None,'wire not in last reviewed packet set')
            end,last=wire._end(tuple(p['source_pose']),self.root[3],wire.wire_parts(parts))
            need(same(end,root[:3]) and last==gear,'wire vs observed motion or gear')
        if self.pending is not None:
            need(phase=='published' and (p['material_token'],root,p['stream'])==self.pending[:3],
                 'multiple requests or material changed')
    def commit(self,p):
        self.owner_id=p['owner_id'];self.startup=p['startup_sha256']
        self.seen.update((p['stream'],p['material_token'],p['token']))
        self.prev=p['token'];self.root=tuple(p['root']);self.stream=p['stream']
        self.last=p['published_mono_ns'];self.next+=1;self.offered.clear();self.pending=None

