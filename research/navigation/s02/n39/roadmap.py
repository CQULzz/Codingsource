"""Pre-task macro routes and independently checked motion receipts. No file access or actuation."""
from math import pi,cos,sin,hypot,remainder
from heapq import heappop,heappush
from .terrain import V,TH,S,CMDS,step,invert,ns,signed,template,need
def arc(p,w):
    start=p;g=0;price=0
    for c in w:
        h=p[2];p=step(p,c);price+=ns(h,c)
        if c in 'FR':g=1 if c=='F' else -1
    return (p,w,price,g)
def expand(page,s,w,target,*,details=False):
    """Recheck every atomic motion, body, admitted heading cells, stops and continuous end pose."""
    p=tuple(s[:3]);g=s[3];x,y,t=page.world(p);price=0;trace=[];cmd=[];keys=set();body=set()
    need(page.guard(p)[0]=='pass','start stop')
    for c in w:
        status,key=page.guard(p,c);need(status=='pass',('unverified move',p,c,status,key))
        dx,da=signed(p[2],c);q=step(p,c)
        need(page.guard(q)[0]=='pass',('stop',q))
        x+=dx*cos(t);y+=dx*sin(t);t+=da
        xx,yy,tt=page.world(q)
        need(hypot(x-xx,y-yy)<1e-10 and abs(remainder(t-tt,2*pi))<1e-11,'propagation error')
        if c in 'FR':g=1 if c=='F' else -1
        price+=ns(p[2],c)
        if details:
            mask,k=template(page.phase,p[2],c,page.ref)
            keys.update((p[0]+i,p[1]+j,h,d) for i,j,h,d in k)
            body.update((p[0]+i,p[1]+j) for i,j in mask)
            trace.append((x,y,remainder(t,2*pi),g,price))
            cmd.append((c,dx,da))
        p=q
    need(p==tuple(target[:3]) and (target[3] is None or g==target[3]),'unmet terminal')
    ans=dict(start=s,goal=target,end=(*p,g),word=w,cost_ns=price,authorized=False,issued=False,
             status='static_witness',version=page.token,unvisited_center=p[:2] in page.direct-page.veto and p[:2] not in page.visited)
    if details:ans.update(commands=cmd,waypoints=trace,body=sorted(body),gates=sorted(keys))
    return ans
def _check(s,goal=False):
    need(len(s)==4 and all(type(z) is int for z in s[:3]) and 0<=s[2]<16,'pose')
    need((goal and s[3] is None) or (type(s[3]) is int and s[3] in ((-1,1) if goal else (-1,0,1))),'gear')
def _anchors(s,ts):
    # Protect the last write of the gear even if the preceding motion is a short reversal.
    anchor={tuple(s[:3])}
    for x,y,h,g in ts:
        for k in range(16):
            p=x,y,k;anchor.add(p)
            if g is not None:anchor.add(step(p,'R' if g==1 else 'F'))
    return anchor
def search(adj,s,targets,heuristic=False):
    """Complete finite search in either unit or macro graph. Integer nanosecond edge clock."""
    start=(s[:3],s[3]);dist={start:0};parent={};settled=set();work=0
    qtarget=targets[0] if heuristic else None
    def lower(p):
        if qtarget is None:return 0
        x,y,h=qtarget[:3]
        # 1 ns discount per possible unit is replaced by using a slightly slower cost metric.
        return int(.99999995*(hypot(p[0]-x,p[1]-y)*S+abs(remainder(TH[p[2]]-TH[h],2*pi))*2/pi)*1e9)
    heap=[(lower(start[0]),0,start)]
    while heap:
        _,dt,a=heappop(heap)
        if a in settled or dist[a]!=dt:continue
        settled.add(a);p,g=a
        if heuristic and p==qtarget[:3] and qtarget[3] in (None,g):break
        for u,w,dc,z in adj(p):
            work+=1;b=(u,z or g);t=dt+dc
            if t<dist.get(b,10**24):
                dist[b]=t;parent[b]=(a,w);heappush(heap,(t+lower(u),t,b))
    out=[]
    for t in targets:
        best=min(((dist[(t[:3],g)],g) for g in (-1,0,1) if t[3] in (None,g) and (t[:3],g) in settled),default=None)
        if best is None:out.append(None);continue
        z=t[:3],best[1];words=[]
        while z!=start:z,w=parent[z];words.append(w)
        out.append((best[0],''.join(reversed(words)),tuple(reversed(words))))
    return out,dict(settled=len(settled),arcs_seen=work)
class Network:
    """A subgraph with expandable directed arcs. Uniform costs, no shift penalty.
    'ports' keeps useful turn/drive interfaces. 'series' uses ordinary degree-two contraction.
    """
    def __init__(self,layers,mode='ports'):
        need(mode in ('ports','series'),'method')
        self.version=layers.map.token;self.mode=mode;self.policy=layers.mode
        # Store only local incident links necessary for a query starting or ending inside a chain.
        self.grid=layers
        self.keep=set()
        for p,es in layers.out.items():
            if mode=='series':
                if len(es)!=2:self.keep.add(p)
            else:
                # Endpoints where a legal translation and a change of heading meet.
                if any(c in 'FR' for u,c in es) and any(c in '+-' for u,c in es):
                    self.keep.add(p)
        self.arcs={};self.word_count=0
        for p in sorted(self.keep):
            a=self._rays(p,self.keep)
            if a:
                self.arcs[p]=tuple(a);self.word_count+=sum(len(z[1]) for z in a)
    def _rays(self,p,keep):
        ans=[]
        for u,c in self.grid.out.get(p,()):
            w=c;last=p
            while u not in keep:
                es=self.grid.out[u]
                if len(es)!=2:break
                v,k=es[0] if es[0][0]!=last else es[1]
                last,u=u,v;w+=k
            if u in keep and u!=p:ans.append(arc(p,w))
        return ans
    def summary(self):
        return dict(site_xy=len({p[:2] for p in self.keep}),poses=len(self.keep),
             directed=sum(map(len,self.arcs.values())),expanded_words=self.word_count)
    def export(self):
        return dict(version=self.version,policy=self.policy,mode=self.mode,
              stats=self.summary(),nodes=sorted(self.keep),arcs=[(p,*z) for p in sorted(self.arcs) for z in self.arcs[p]],
              authorized=False,issued=False)
    def ask(self,s,targets,active,details=False):
        need(self.version==active and self.policy=='full','version or diagnostic only')
        s=tuple(s);targets=[tuple(t) for t in targets];_check(s)
        for t in targets:_check(t,True)
        need(self.grid.can(s[:3]),'unverified start stop')
        for t in targets:
            x,y,h,g=t;l,b,r,a=self.grid.map.bounds;need(l<=x<=r and b<=y<=a,'outside chart')
        fresh=(_anchors(s,targets)&self.grid.out.keys())-self.keep
        keep=self.keep|fresh;ext={}
        for v in sorted(fresh):
            for z in self._rays(v,keep):
                u,w,_,_=z;ext.setdefault(v,[]).append(z)
                if u in self.keep:ext.setdefault(u,[]).append(arc(u,invert(w)))
        def adj(p):
            yield from self.arcs.get(p,());yield from ext.get(p,())
        rows,counts=search(adj,s,targets)
        counts.update(fresh=len(fresh),extra=sum(map(len,ext.values())))
        out=[]
        for t,r in zip(targets,rows):
            if r is None:
                out.append(dict(status='no_certified_route_in_chart',authorized=False,issued=False,goal=t,
                                version=active,cost_ns=None));continue
            dt,w,macros=r
            row=expand(self.grid.map,s,w,t,details=details)
            need(row['cost_ns']==dt,'price mismatch')
            row['macros']=macros;out.append(row)
        return out,counts
    def recheck(self,page,receipt):
        need(receipt['version']==page.token==self.version and self.policy=='full','stale or wrong evidence')
        fresh=expand(page,receipt['start'],receipt['word'],receipt['goal'],details=True)
        need(fresh['cost_ns']==receipt['cost_ns'] and tuple(receipt['end'])==fresh['end'],'mismatched receipt')
        return fresh
