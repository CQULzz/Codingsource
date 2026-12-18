"""C73 read-only evidence. No authority, service, model, hardware or input stream."""
from collections.abc import Mapping
from math import isfinite
from time import monotonic_ns
from ..n82.motion import T, S, need, pose, geometry, TICK
from ..n82.source82 import integer
from research.leader.s02.c73 import prior
from research.sim.s02.p56 import port56 as wire

MODES={'native_live':'G3','offline_strict_cpu':'O3'}
LIMIT=30_000_000_000
HORIZON=3*TICK

def kind_of(source):
    need(type(source) is str and source in MODES,'C73 source required')
    return MODES[source]
def sha(s):
    return type(s) is str and len(s)==64 and all(c in '0123456789abcdef' for c in s)
def current(p,owner,token,now,phase):
    if not (isinstance(p,Mapping) and p.get('phase')==phase and sha(token)
            and p.get('token')==token==p.get('map_token') and integer(now)
            and now==p.get('end_ns')==p.get('ready_ns') and owner is not None):
        return False
    try:
        from research.terrain.s02.t72 import native72
        return (native72.check_current(p,token=token,now_ns=now,owner=owner) is True
                and native72.owner(p) is owner and 0<=monotonic_ns()-p['received_mono_ns']<LIMIT)
    except (KeyError,TypeError,ValueError,RuntimeError,ImportError,AttributeError):
        return False

def source(q,blocked,direct,zone,bounds):
    if q in blocked:return 'veto'
    x,y=q;l,b,r,t=bounds
    if not(l<=x<=r and b<=y<=t):return 'outside'
    if q in direct:return 'direct'
    return 'prior_only' if q in zone else 'unknown'

def centre(key):
    x,y,k,z=key
    need(all(integer(v) for v in key) and 0<=k<8 and z in (50,65),'absolute reader')
    a,b=T.OFF[k];return x-a,y-b

def direction(key,*,front,center,both,risk,scorable,evaluated,score):
    """Price gates are independent. Missing, low and unavailable are not interchangeable."""
    need((evaluated and scorable and type(score) is float and isfinite(score) and 0<=score<=1)
         or (not evaluated and score is None),'invalid evaluation state')
    if 'veto' in (front,center):return 'veto'
    if evaluated and score<key[3]/100:return 'input_low'
    if risk:return 'latched_low'
    if 'outside' in (front,center):return 'outside'
    if center=='unknown':return 'centre_unknown'
    if front=='unknown':return 'front_unknown'
    need({front,center}<={'direct','prior_only'},'unrecognised support')
    if evaluated:return 'input_pass'
    if scorable:return 'unresolved'
    if both:return 'prior_direction'
    return 'no_context' if front=='direct' else 'no_direct_front'

def root_box(d,*,raw=False):
    body=geometry(d.origin,d.root,(0.,0.))[0]
    by={k:[] for k in ('direct','prior_only','missing','wall','outside')}
    for q in sorted(body):
        tag=d.source(q) if not raw else source(q,d.raw_veto,d.direct,(),d.bounds)
        by[{'veto':'wall','unknown':'missing'}.get(tag,tag)].append(q)
    gaps=sorted(by['missing']+by['outside'])
    return dict(**by,total=len(body),counts={k:len(v) for k,v in by.items()},
                first_missing=gaps[0] if gaps else None,first_wall=next(iter(by['wall']),None),
                supported=not gaps and not by['wall'])

def closure(old_veto,old_risk,new_veto,new_risk):
    need(old_veto<=new_veto and old_risk<=new_risk,'latched evidence lost')
    for key in new_risk:
        centre(key)
        if key[3]==50:need((*key[:3],65) in new_risk,'inconsistent threshold nesting')

class Page:
    def __init__(self,p,owner,center,phase):
        self.ref=p;self.owner=owner;self.token=p['token'];self.end_ns=p['end_ns']
        self.phase=phase
        need(self.valid(self.token,self.end_ns),'expired T72')
        # C73 Indoor requires the raw hit hook, not a bare Task72. No hits
        # are decoded or passed to the planner here. Bind only its public mask.
        from research.terrain.s02.t72 import indoor72
        cov=indoor72.coverage(p,token=self.token,now_ns=self.end_ns,owner=owner)
        need(center==(0.,0.) and cov['token']==self.token and cov['i']==p['i']
             and sha(cov['hit_sha256']) and cov['veto_world']==p['veto_world'],
             'missing Indoor hit evidence')
        self.hit_sha256=cov['hit_sha256']
        self.center=center
        need(p['scene']=='indoor' and p['frame_id']=='map' and p['mode']==kind_of(p['source_kind'])
             and p['cell']==S and tuple(p['origin'])==(0.,0.) and tuple(p['center'])==center
             and p['rig_id']==wire.RIG and p['rig_config_sha256']==wire.RIG_CONFIG
             and p['root_z']==wire.Z and p['issued'] is False and p['authorized'] is False,
             'T72 registration')
        self.origin=tuple(p['origin']);self.root=tuple(p['root'])
        self.run_id=p['run_id'];self.parent=p['parent'];self.scene=p['scene']
        self.rig=p['rig_id'];self.kind=p['source_kind'];self.frame_id=p['frame_id']
        self.i=p['i'];self.low=tuple(p['low']);x,y=self.low
        need(pose(self.root) and integer(x) and integer(y) and p['reference']=='front','T72 geometry')
        self.bounds=(x,y,x+240,y+240)
        def mask(name):
            a=p[name]
            need(tuple(a.shape)==(241,241) and a.dtype.kind=='b' and not a.flags.writeable,
                 'unsealed layer '+name)
            return a
        def pts(a):
            j,i=a.nonzero()
            return frozenset(zip((i+x).tolist(),(j+y).tolist()))
        self.zone=prior.zone(center,self.low,(241,241))
        self.veto=frozenset(p['veto_world']);self.risk=frozenset(p['risk_keys'])
        self.direct=pts(mask('direct'));self.raw_veto=pts(mask('veto'))
        self.context=pts(mask('context'));self.scorable=pts(mask('scorable'))
        unvisited=pts(mask('unvisited'));self.visited=pts(mask('visited'))
        self.evaluated=pts(mask('evaluated'));self._score=p['scores']
        self.latched=pts(mask('latched_veto'))
        need(self.zone==pts(mask('zone')) and self.raw_veto<=self.veto and
             self.latched=={q for q in self.veto if x<=q[0]<=x+240 and y<=q[1]<=y+240} and
             self.zone-self.direct-self.latched==pts(mask('prior_only')) and
             (self.direct|self.zone)-self.latched==pts(mask('support')) and
             self.scorable==(self.direct & self.context)-self.latched and
             unvisited<=self.direct and not self.direct.intersection(self.raw_veto)
             and pts(cov['effective_direct'])==self.direct-self.latched
             and self.evaluated<=self.scorable,'layer consistency or prior leakage')
        self.unvisited=unvisited-self.latched
        need(tuple(self._score.shape)==(241,241,8) and self._score.dtype.kind=='f'
             and not self._score.flags.writeable,'immutable scores')
        need(bool(self.evaluated)==(p['ht_delivery_ns'] is not None)
             and (not self.evaluated or p['ht_delivery_ns']==self.end_ns)
             and (not self.evaluated or (phase=='published' and self.i<2)),'score clock or stage')
        self.gates={}
        self.box=root_box(self);self.direct_box=root_box(self,raw=True)
        need(self.box['supported']==p['root_stop']['supported']
             and self.direct_box['supported']==p['root_stop_direct']['supported'],'stop checks disagree')
        for group,original in (('direct','direct'),('prior_only','prior_only'),
                               ('missing','unknown'),('wall','veto'),('outside','outside')):
            need(set(self.box[group])==set(p['root_stop'][original]),'root footprint mismatch')
    def source(self,q):
        return source(q,self.veto,self.direct,self.zone,self.bounds)
    def valid(self,token,t):
        return current(self.ref,self.owner,token,t,self.phase)
    def read(self,key):
        if key in self.gates:return self.gates[key]
        xy=key[:2];c=centre(key);a=self.source(xy);b=self.source(c)
        evaluated=xy in self.evaluated
        score=float(self._score[xy[1]-self.low[1],xy[0]-self.low[0],key[2]]) if evaluated else None
        status=direction(key,front=a,center=b,both=xy in self.zone and c in self.zone,
            risk=key in self.risk,scorable=xy in self.scorable,evaluated=evaluated,score=score)
        if self.phase=='published':
            from research.terrain.s02.t72 import native72
            row=native72.query(self.ref,key,token=self.token,now_ns=self.end_ns,owner=self.owner)
            permitted=self.i<2 and status in ('input_pass','prior_direction')
            need(tuple(row['key'])==key and tuple(row['centre'])==c and row['ok'] is permitted and
                 row['status']==status and
                 score==row['score'],
                 'independent terrain and navigation decisions disagree')
        self.gates[key]=(status,score)
        return status,score

