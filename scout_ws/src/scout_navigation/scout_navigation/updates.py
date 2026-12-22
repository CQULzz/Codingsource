"""Incremental swept-support tests for site extraction and old edge review."""
from collections import Counter

from . import lattice as T
from .motion import template
from .storage import SIZE
from .terrain import Layer


def patch(m,xy,radius):
    """Exact bytes in tile order. A missing tile is distinct from any present one."""
    x,y=xy
    key="support" if m.prior else "direct"
    parts=[]
    for i in range((x-radius)//SIZE,(x+radius)//SIZE+1):
        x0,x1=max(0,x-radius-i*SIZE),min(SIZE,x+radius+1-i*SIZE)
        for j in range((y-radius)//SIZE,(y+radius)//SIZE+1):
            tile=m.tiles.get((i,j))
            y0,y1=max(0,y-radius-j*SIZE),min(SIZE,y+radius+1-j*SIZE)
            parts.append(tile[key][y0:y1,x0:x1].tobytes() if tile else None)
    return tuple(parts)


class LocalChecks(Layer):
    """One previous version of swept support. The online motion layer stays separate.

    This view exposes only Boolean extraction and audited edge replay. Every
    score, latch, missing score veto, prior count and margin is read on the
    current layer. A previously rejected cell can only keep an action rejected.
    """
    def __init__(self, *, witness=True):
        self.radius=max(max(abs(x),abs(y)) for h in range(16) for c in T.CMDS+"S"
                        for x,y in template(h,c)[2])
        self.witness=witness
        self.recent={}
        self.next={}
        self.stats=Counter()

    def begin(self, layer):
        layer.current()
        consecutive = (getattr(self, "m", None) is layer.m and
                       getattr(self, "version", -1)+1 == layer.version)
        if not consecutive:
            self.next, self.blocked = {},{}
        self.layer, self.m, self.version = layer,layer.m,layer.version
        self.direct_runs, self.transposed_runs = layer.direct_runs,layer.transposed_runs
        self.recent,self.next=self.next,{}
        self.stats=Counter()
        self.memo={}
        self.blocked,self.prior_blocked={},getattr(self,"blocked",{})

        return self

    def check(self,u,c):
        self.current()
        x,y,h=u[:3]
        xy=(x,y)
        key=x,y,h,c
        if key in self.memo:
            return self.memo[key]
        if self.witness:
            q=self.prior_blocked.get(key)
            if q is not None and q not in self.layer.support:
                self.stats["blocking_cell_reuse"]+=1
                self.blocked[key]=q
                self.memo[key]=("unsupported_patch",None,-1.)
                return self.memo[key]
        if xy not in self.next:
            bits=patch(self.m,xy,self.radius)
            old=self.recent.get(xy)
            stable=bool(old and old[0]==bits)
            self.next[xy]=(bits,old[1] if stable else {})
            self.stats["unchanged_centres" if stable else "fresh_centres"]+=1
        local=self.next[xy][1]
        if (h,c) in local:
            self.stats["support_reuse"]+=1
            if local[h,c]:
                result=self.layer.gates((x+i,y+j,k,z) for i,j,k,z in template(h,c)[1])
            else:
                # Site extraction only consumes the Boolean; reconstruct current
                # obstacle/unknown details separately for any actual edge rejection.
                result=("unsupported_patch",None,-1.)
        else:
            self.stats["support_recheck"]+=1
            result=self.layer._check(u[:3],c)
            local[h,c]=result[0] not in ("obstacle","unknown")
            if self.witness and not local[h,c]:
                self.blocked[key]=result[1]
        self.memo[key]=result
        return result

    def _check(self,p,c):
        # Layer.replay(audit=True) uses this hook for every old edge atom.
        # A Boolean rejection alone cannot determine the current reason/location.
        result = self.check(p,c)
        if result[0]=="unsupported_patch":
            return self.layer._check(p,c)
        return result
