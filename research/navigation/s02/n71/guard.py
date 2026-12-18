"""C60 motion eligibility. Static O(1) queries after bitset erosion, separate literal audit."""


from ..n39 import terrain as T
from ..n70.board import region, next_state, cost, PH, DOMAIN, DIRECT
from ..n39.roadmap import expand


PLATES=frozenset((x,y) for x,y in DIRECT if region(x,y) is not None)
def valid_pose(p,goal=False):
    return (type(p) in (list,tuple) and len(p)==4 and all(type(x) is int for x in p[:3])
            and 0<=p[2]<16 and ((goal and p[3] is None) or (type(p[3]) is int and p[3] in (-1,1))))
def hit(u,t):
    return u[:3]==t[:3] and (t[3] is None or u[3]==t[3])

class Layer:
    """All geometry stops, native direction gates and additional swept-board guard.
    Possible mode bounds absence of evidence only. It cannot authorize any route.
    """
    def __init__(self,page,possible=False):
        self.map=page;self.possible=possible
        T.need(page.ref=='front' and tuple(page.phase)==PH,'C60 phase/front')
        # In this fixture the supplied exterior is hard. For ordinary missing samples
        # only locations in the declared ground are allowed in the possible bound.
        p=page
        if possible:
            outer=set(page.direct)
            if tuple(page.bounds)==DOMAIN:outer.update(DIRECT-page.veto)
            val={(*q,k):page.scores.get((*q,k),1.) for q in outer for k in range(8)}
            p=T.Terrain('diagnostic-upper',page.bounds,PH,outer,page.veto,val,page.visited,reference='front')
        core=T.Layers(p);self.stop=core.stop;self.native=core.stats()
        self.masks={};self.denied={};w=p.width
        self.blocked=dict()
        for k in range(8):
            self.blocked[k]=p.pack((x,y) for x,y in PLATES if p.scores.get((x,y,k),-1)<.50)
        all_board=p.pack(PLATES)
        for (h,c),m in core.masks.items():
            block=all_board if c in '+-' else self.blocked[T.BIN[h]]
            n=m
            if block and n:
                for i,j in T.template(PH,h,c,'front')[0]:
                    n &= ~T.shift(block,i+w*j)
                    if not n:break
            self.masks[h,c]=n;self.denied[h,c]=m^n
        self.out={}
        for (h,c),m in self.masks.items():
            i,j,z=T.step((0,0,h),c)
            T.need(m==T.shift(self.masks[z,T.invert(c)],i+w*j)&page.domain,'unexpected asymmetric physical edge')
            for b in T.bits(m):
                u=(*p.xy(b),h)
                self.out.setdefault(u,[]).append((T.step(u,c),c))
        self.out={v:tuple(a) for v,a in self.out.items()}
        self.labels={}
    def can(self,u):
        x,y,h=u[:3];a,b,c,d=self.map.bounds
        return a<=x<=c and b<=y<=d and bool((self.stop[h]>>self.map.index(x,y))&1)
    def ok(self,u,c):
        x,y,h=u[:3]
        return self.can(u) and bool((self.masks[h,c]>>self.map.index(x,y))&1)
    def edges(self):
        return {(*p,c) for p,row in self.out.items() for _,c in row}
    def risk(self,u,c):
        """Minimum excess over every required gate. No invented shift or risk charge."""
        key=(*u[:3],c)
        if key not in self.labels:
            x,y,h=u[:3];body,g=T.template(PH,h,c,'front')
            vals=[self.map.scores[x+i,y+j,k]-z/100 for i,j,k,z in g]
            if x>=12 or y>=12:
                # N39 templates range over -20..20. Plates start at index 32.
                vals.extend(self.map.scores[x+i,y+j,T.BIN[h]]-.5 for i,j in body if (x+i,y+j) in PLATES)
            self.labels[key]=min(vals)
        return self.labels[key]
    def why(self,u,c):
        return literal(self.map,u,c)[0]

def literal(page,u,c,pending=False):
    """Independent of bitmaps and search. Return reason, minimum excess, readers."""
    x,y,h=u[:3];v=T.step(u[:3],c)
    for at,a in ((u[:3],'S'),(u[:3],c),(v,'S')):
        r,key=page.guard(at,a)
        if r!='pass':return (r,key),None,()
    body,keys=T.template(PH,h,c,'front')
    req=[(x+i,y+j,k,z) for i,j,k,z in keys]
    extra=[(x+i,y+j,T.BIN[h],50) for i,j in body if (x+i,y+j) in PLATES]
    if pending and any((i,j) in PLATES for i,j,k,z in req):return ("pending_board",None),None,extra
    if extra and (pending or c in '+-'):
        return ('pending_board' if pending else 'board_turn',extra[0][:2]),None,extra
    margin=1.
    for i,j,k,z in req+extra:
        val=page.scores.get((i,j,k))
        if val is None:return ('context',(i,j,k)),None,extra
        if val<z/100:return ('swept_low',(i,j,k,z,val)),None,extra
        margin=min(margin,val-z/100)
    return None,margin,extra

def verify(page,s,t,w,*,pending=False):
    """A second geometry and accumulated continuous-pose check before returning a word."""
    T.need(valid_pose(s) and valid_pose(t,True) and type(w) is str and all(c in T.CMDS for c in w),'invalid control')
    s=tuple(s);t=tuple(t);a=s;dt=0;points=[];primitives=[];min_margin=1.;swept=set()
    T.need(page.guard(a[:3])[0]=='pass','uncertified start')
    for j,c in enumerate(w):
        err,margin,read=literal(page,a,c,pending)
        T.need(err is None,('word refused',j,a,c,err))
        h=a[2];ds,da=T.signed(h,c);dur=cost(h,c);b=next_state(a,c)
        front=[[a[0]+i,a[1]+k,q,z] for i,k,q,z in T.template(PH,h,c,'front')[1]]
        min_margin=min(min_margin,margin);swept.update(read)
        primitives.append(dict(cmd=c,ds_m=ds,dyaw_rad=da,start_ns=dt,dt_ns=dur,margin=margin,
            front=front,board_cells=len(read)))
        dt+=dur;a=b;points.append([*a,dt])
    T.need(hit(a,t),'end state not attained')
    base=expand(page,s,w,t,details=True)
    T.need(base['cost_ns']==dt and tuple(base['end'])==a,'integration mismatch')
    return dict(word=w,waypoints=points,primitives=primitives,cost_ns=dt,end=list(a),
        metric=[list(q) for q in base['waypoints']],min_margin=min_margin if w else None,
        swept_board_keys=len(swept),swept_cells=len(base['body']),swept_unvisited=len(set(base['body'])-page.visited),
        goal_unvisited=base['unvisited_center'],authorized=False,issued=False)
