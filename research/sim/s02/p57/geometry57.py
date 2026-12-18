"""C73 trusted Indoor veto. Import does not load a scene, native library or ROS."""
from dataclasses import asdict
from hashlib import sha256
from math import isfinite
from copy import deepcopy
from research.sim.s02.p56.port56 import (T, Z, MESH, REST, need, wire_parts,
                                          digest, _match, _end)
BODY = dict(length_m=.93, width_m=.70, low_m=.04, top_m=.885)
ROOT = (0.,0.,0.)

def sha(s):
    return type(s) is str and len(s)==64 and all(c in '0123456789abcdef' for c in s)

def pose(p):
    need(type(p) in (tuple,list) and len(p)==3 and
         all(type(x) in (int,float) and isfinite(x) for x in p),'pose')
    return tuple(map(float,p))

def canonical(parts):
    wire_parts(parts)
    return tuple((t,float(d),float(a)) for t,d,a in parts)

def _mesh(tri):
    need(tri.dtype.str=='<f8' and tri.shape==(211832,3,3) and tri.flags.c_contiguous and
         sha256(memoryview(tri).cast('B')).hexdigest()==MESH,'unregistered Indoor mesh')
    tri.flags.writeable=False

def build(stack,tri,*,run_id,parent_sha256):
    """Authorized deployment only. The caller owns the mesh lifetime via stack."""
    _mesh(tri)
    from spatial import Mesh
    from scout.plant import Referee
    mesh=Mesh(tri)
    stack.callback(mesh.close)
    return from_referee(Referee(tri,mesh,Z),run_id=run_id,parent_sha256=parent_sha256)

def from_referee(judge,*,run_id,parent_sha256):
    """Official unmirrored data. Rebuild any pre-existing spatial indices; never take a mock."""
    from scout.plant import Referee
    from judge.level_scene import Level
    from spatial import Mesh
    from bench.drive import Span
    need(type(judge) is Referee and Referee.geometry is Level.geometry and
         type(judge.mesh) is Mesh and judge.mesh.digest==MESH and judge.mesh._p and
         judge.grid==.05 and judge.height==Z and asdict(judge.body)==BODY and
         not {'geometry','holes'} & vars(judge).keys(),'wrong geometric referee')
    _mesh(judge.tris)
    # Recreate the filtering/index/cache from the signed triangles, not from policy history.
    fresh=Referee(judge.tris,judge.mesh,Z)
    return _Ledger(fresh.geometry,Span,run_id,parent_sha256)

class _Ledger:
    """Not a capability for policy code. All errors are terminal, including malformed calls."""
    def __init__(self,check,span,run_id,parent):
        need(sha(parent) and type(run_id) is str and run_id.strip(),'session')
        self.check,self.span,self.run_id=check,span,run_id
        self.n=0; self.parent=parent; self.gear=0; self.last=ROOT
        self.log=[]; self.state='fault'; self.seen={parent}
        need(self._rest(0,ROOT,0,'initial'),'invalid initial body')
        self.state='ready'

    def _one(self,span,kind,lo,hi):
        failure=self.check(span)
        self.log.append(dict(kind=kind,slot=self.n,lo_ns=lo,hi_ns=hi,
            start=span.start,gear=span.gear,ds=span.distance,da=span.dyaw,
            reject=None if failure is None else failure['status']))
        if failure is not None:
            self.state='veto'
            return False
        return True

    def _rest(self,t,p,g,kind):
        # Same epsilon interval as voyage_core.scene, never a clock tick or a paid observation.
        return self._one(self.span(t/1.e9,t/1.e9+1.e-6,p,0.,0.,g),kind,t,t)

    def preflight(self,i,parts,*,start,gear,parent_sha256,permit_sha256):
        state,self.state=self.state,'fault'
        need(state=='ready' and type(i) is int and i==self.n<3 and
             type(gear) is int and gear==self.gear and parent_sha256==self.parent and
             pose(start)==self.last,'bad sequence, start or parent')
        raw=canonical(parts); eff=wire_parts(raw)
        need((i==0 and raw==REST and permit_sha256 is None) or
             (i>0 and sha(permit_sha256) and permit_sha256 not in self.seen and
              any(d or a for _,d,a in eff)),'startup, permit replay or idle substitute')
        if permit_sha256 is not None:self.seen.add(permit_sha256)
        self.log.append(dict(kind='committed_choice',slot=i,permit=permit_sha256,
            parent=self.parent,command=digest([self.parent,self.run_id,i,raw]),parts=raw,effective=eff))
        p=self.last; g=gear; t=i*T
        if not self._rest(t,p,g,'at_start'):return False
        for u,d,a in eff:
            end=i*T+u
            s=self.span(t/1.e9,end/1.e9,p,d,a,g)
            if not self._one(s,'span',t,end):return False
            p,g=_end(p,g,((u,d,a),))
            _match(p,s.at(s.t1))
            if not self._rest(end,p,g,'cut'):return False
            t=end
        self.pending=(raw,p,g)
        self.state='pending'
        return True

    def commit(self,i,parts,*,end,gear,stream_sha256):
        state,self.state=self.state,'fault'
        need(state=='pending' and type(i) is int and i==self.n,'no reserved packet')
        raw,expected,g=self.pending
        need(canonical(parts)==raw and type(gear) is int and gear==g and sha(stream_sha256)
             and stream_sha256 not in self.seen,'payment mismatch')
        actual=pose(end)
        _match(actual,expected)
        self.log.append(dict(kind='physical',slot=i,end=actual,gear=g,stream=stream_sha256))
        need(self._rest((i+1)*T,actual,g,'actual_stop'),'unsafe paid endpoint')
        self.seen.add(stream_sha256)
        self.last=actual;self.gear=g;self.parent=stream_sha256
        self.n+=1;self.state='ready' if self.n<3 else 'horizon'

    def audit(self):
        return deepcopy(dict(run_id=self.run_id,mesh=MESH,floor=Z,body=BODY,grid=.05,
            confirmed=self.n,parent=self.parent,state=self.state,checks=self.log))
