"""C73 variant of N82 graph. Same controls, different evidence contract."""
from math import pi,cos,sin,hypot,ceil,floor,atan2
from collections import Counter
from heapq import heappush,heappop
from .motion import T,S,need,tile,phase,evaluate,geometry,next_state,angle,advance,play,chart_atoms,time_ns,rotations,direct,hits
from ..n71.connect import quick,integrate
from ..n39.roadmap import arc

def capok(n): return type(n) is int and 0<=n<=12000
def seeds(root):
    """Two *paid* rotations into bordering headings; no projection of the actual yaw."""
    a=root[2]
    plus=min(range(16),key=lambda h:(T.TH[h]-a)%(2*pi))
    minus=min(range(16),key=lambda h:(a-T.TH[h])%(2*pi))
    for h in sorted({plus,minus}):
        da=angle(T.TH[h]-a)
        if not da:yield h,()
        elif round(abs(da)*2e9/pi)>0:yield h,((0.,da),)

def initial(root):
    if any(not prefix for _,prefix in seeds(root)):
        h=next(h for h,prefix in seeds(root) if not prefix)
        return [(c,T.signed(h,c)) for c in T.CMDS]
    return [('F',(.04,0.)),('R',(-.04,0.))]+[('+' if w[0][1]>0 else '-',w[0]) for h,w in seeds(root) if w]

def dt(cmds):return sum(map(time_ns,cmds))
def advanced(p,cmds):
    for a in cmds:p=advance(p,a)
    return p

class Layer:
    """No dense materialization. A new instance is needed for every map and root phase."""
    def __init__(self,page,now):
        self.p=page;self.now=now;self.root=page.root
        self.zero=tile(*self.root[:2],page.origin)
        self.ph=phase(*self.root[:2],*self.zero,page.origin)
        self.cache={};self.templates={};self.reasons=Counter();self.examples={};self.needed=set()
        self.root_pass=play(page,now,page.root,())
        self.distinct=0
    def world(self,v):
        i,j,h=v[:3];x,y=self.zero
        return self.root[0]+(i-x)*S,self.root[1]+(j-y)*S,T.TH[h]
    def state(self,u):return (*self.world(u),u[3])
    def goals(self,g):
        x,y=self.zero;dx=(g[0]-self.root[0])/S;dy=(g[1]-self.root[1])/S
        # Integral values get a single chart seam. Nonintegral endpoints always need an actual shot.
        def nearby(a):return {round(a)} if abs(a-round(a))<1e-10 else {floor(a),ceil(a)}
        return {(x+i,y+j) for i in nearby(dx) for j in nearby(dy)}
    def template(self,h,c):
        if (h,c) not in self.templates:
            # N39 core plus the closed-cell reader at a half-grid pivot.
            need(max(map(abs,self.ph))<=S/2+1e-12,'root phase')
            b,k=T.template(self.ph,h,c,'front') if max(map(abs,self.ph))<S/2 else ((),())
            body,keys=geometry((0.,0.),(*self.ph,T.TH[h],1),T.signed(h,c))
            self.templates[h,c]=(tuple(sorted(body|set(b))),tuple(sorted(keys|set(k))))
        return self.templates[h,c]
    def get(self,v,c):
        i,j,h=v[:3];a=(i,j,h,c)
        if a in self.cache:
            err,margin,req=self.cache[a]
            if err:
                self.reasons[err[0]]+=1
                self.examples.setdefault(err[0],dict(at=(i,j,h),cmd=c,detail=err))
                self.needed.update(req)
            return err,margin
        b,k=self.template(h,c)
        err,margin,requests=evaluate(self.p,self.now,((i+x,j+y) for x,y in b),
                                      ((i+x,j+y,d,t) for x,y,d,t in k))
        self.distinct+=1
        if err:
            self.reasons[err[0]]+=1
            self.examples.setdefault(err[0],dict(at=(i,j,h),cmd=c,detail=err))
            self.needed.update(requests)
        if len(self.cache)<58000:self.cache[a]=err,margin,requests
        return err,margin
    def ok(self,v,c):return self.get(v,c)[0] is None
    def risk(self,v,c):return self.get(v,c)[1]
    def why(self,v,c):
        e=self.get(v,c)[0];return e[0],e[1:]
    def row(self,u):
        return tuple(c for c in T.CMDS if self.ok(u,c))
    def outgoing(self,u,targets,macro):
        for c in self.row(u):
            w=c;v=T.step(u[:3],c)
            if macro and c in 'FR':
                # Only straight non-junction interiors. Never skip a terminal attachment.
                while v[:2] not in targets and len(w)<32 and self.row(v)==('F','R'):
                    w+=c;v=T.step(v,c)
                if len(w)>1:
                    # A reversal at an interior may be necessary to write a terminal gear.
                    yield arc(u[:3],c+T.invert(c))
            yield arc(u[:3],w)

def _offer(layer,s,cmds,g):
    try:
        for x in cmds:time_ns(x)
    except ValueError:return None
    if not hits(advanced(s,cmds),g):return None
    ok=play(layer.p,layer.now,s,cmds)
    if not ok['ok']:
        layer.reasons[ok['reason']]+=1
        layer.examples.setdefault(ok['reason'],dict(at=ok.get('at'),detail=ok['detail']))
        layer.needed.update(ok.get('requested',()))
        return None
    return ok['cost_ns'],-ok['tie_rank'],cmds

def analytic(layer,s,goal,ceiling):
    best=None
    for cmds in direct(s,goal):
        try:price=dt(cmds)
        except ValueError:continue
        if price>ceiling or (best and price>best[0]):continue
        a=_offer(layer,s,cmds,goal)
        if a and (not best or a<best):best=a
    return best

def _heuri(state,g):
    # Translational cost minus >1 ns per minimum-length atom. Rotations can only add.
    return max(0,int(hypot(state[0]-g[0],state[1]-g[1])*999999940)-2)

def local(layer,seed,t,bound,cap):
    """N71 bounded hybrid proposal, using the real chart and N39 reaching shots.
    Coarse labels can alias extra candidates. They never certify no route.
    """
    def bucket(s,h,g):
        return (floor((s[0]-layer.root[0])/.08+.25),floor((s[1]-layer.root[1])/.08+.25),h,g)
    state=layer.world(seed);end=layer.world(t)
    best={bucket(state,*seed[2:]):0}
    heap=[(0,0,seed,state,'')];pops=0
    while heap and pops<cap:
        f,d,u,pose,w=heappop(heap)
        if d!=best.get(bucket(pose,*u[2:])):continue
        if f>=bound:break
        pops+=1
        if pops%5==1:
            shot,_=quick(layer,u,t,elbows=False,limit=4)
            if shot and d+shot[0]<bound:return w+''.join(shot[1]),pops
        for c in layer.row(u):
            v=next_state(u,c);x=integrate(pose,u[2],c);z=bucket(x,*v[2:])
            a=d+T.ns(u[2],c)
            if a>=bound or best.get(z,10**21)<=a:continue
            if v[:3]==t[:3] and t[3] in (None,v[3]):return w+c,pops
            best[z]=a;heappush(heap,(a+_heuri(x,end),a,v,x,w+c))
    return None,pops

def entry(layer):
    for h,c in seeds(layer.root):
        u=(*layer.zero,h,layer.root[3]);x=_offer(layer,layer.root,c,layer.state(u))
        if x:yield u,c,x[0]

def unpack(u,prev):
    pieces=[]
    while prev[u][0] is not None:
        parent,w=prev[u];pieces.append((parent,u,w));u=parent
    acts=list(prev[u][1]);segments=[]
    for v,z,w in reversed(pieces):
        start=len(acts);acts.extend(chart_atoms(v,w))
        segments.append(dict(source=v,target=z,word=w,lo=start,hi=len(acts)))
    return tuple(acts),segments

def run(layer,g,method,cap,hybrid_cap=32):
    """Same endpoint and paid entry choices in both searches. Dijkstra for full."""
    s=layer.root
    meta=dict(method=method,expanded=0,arcs=0,macro_arcs=0,entry=[],cluster=[],hybrid=[],
              proved=False,scope='paid entry, translated N39 chart, terminal shots and direct')
    huge=10**21
    direct0=analytic(layer,s,g,huge)
    ans=None;ub=huge
    if direct0:
        ub,_,actions=direct0;ans=(actions,[],'direct')
    if method=='direct' or ub==0:
        meta.update(status='direct' if ans else 'direct_rejected',proved=(ub==0))
        return ans,meta
    macro=method=='v1'
    targets=layer.goals(g)
    prev={};dist={};heap=[]
    aligned=[p for p in targets if hypot(*(a-b for a,b in zip(layer.world((*p,0)),g[:2])))<=1e-10]
    for u,c0,fee in entry(layer):
        meta['entry'].append(dict(node=u,price=fee))
        prev[u]=None,c0;dist[u]=fee
        heappush(heap,(fee+(_heuri(layer.state(u),g) if macro else 0),fee,u))
        if macro and aligned and fee<ub:
            # Use the N71 primitive-cluster bound only when its exact terminal heading exists.
            h=u[2] if g[2] is None else min(range(16),key=lambda k:abs(angle(T.TH[k]-g[2])))
            if g[2] is not None and abs(angle(g[2]-T.TH[h]))>1e-12:continue
            t=(*aligned[0],h,g[3])
            val,stats=quick(layer,u,t,limit=12)
            if 'margin' in stats:stats['tie_rank']=stats.pop('margin')
            meta['cluster'].append(stats)
            if val and fee+val[0]<ub:
                acts=c0+tuple(chart_atoms(u,''.join(val[1])))
                test=_offer(layer,s,acts,g)
                if test:ub=test[0];ans=acts,[],'cluster'
            if not val and hybrid_cap:
                w,n=local(layer,u,t,ub-fee,min(hybrid_cap,cap))
                meta['hybrid'].append(dict(pops=n,proposal=w))
                if w:
                    acts=c0+tuple(chart_atoms(u,w));test=_offer(layer,s,acts,g)
                    if test and test[0]<ub:ub=test[0];ans=acts,[],'hybrid'
    while heap:
        f,d,u=heappop(heap)
        if dist.get(u)!=d:continue
        if f>=ub:break
        if meta['expanded']>=cap:
            meta.update(status='budget',had_incumbent=ans is not None)
            return ans,meta
        meta['expanded']+=1
        if u[:2] in targets:
            q=analytic(layer,layer.state(u),g,ub-d)
            if q and d+q[0]<ub:
                a,b=unpack(u,prev)
                ub=d+q[0];ans=(a+q[2],b,'roadmap' if macro else 'full')
        for v,w,price,gear in layer.outgoing(u,targets,macro):
            meta['arcs']+=1;meta['macro_arcs']+=int(len(w)>1)
            z=(*v,gear or u[3]);nd=d+price
            if nd>=dist.get(z,huge) or nd>=ub:continue
            key=nd+(_heuri(layer.state(z),g) if macro else 0)
            if key>=ub:continue
            prev[z]=u,w;dist[z]=nd;heappush(heap,(key,nd,z))
    meta.update(status='optimal_in_library' if ans else 'exhausted',proved=True)
    return ans,meta

