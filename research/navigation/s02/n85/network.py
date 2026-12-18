"""N85 public read-only C73 analysis API. No motion, score requests, publication or I/O."""
from .masks import Masks,LEVELS,CATEGORIES,actual,T,need,PITCH
from .search import Overlay,METHODS,Budget,Exhausted
from .transfer import select
from .proof import entry_menu,witness,metric
from .revision import check_proposal,reconcile,transfer_cache
from ..n84.motion import evidence
from ..n84.join84 import Navigator

def state(v,goal=False):
    need(type(v) in (list,tuple) and len(v)==4 and
         all(type(i) is int for i in v[:2]) and
         ((goal and v[2] is None) or (type(v[2]) is int and 0<=v[2]<16)) and
         ((goal and v[3] is None) or (type(v[3]) is int and v[3] in (-1,0,1))),
         'absolute XY chart indices, heading and gear')
    return tuple(v)

def targets(goals):
    need(type(goals) in (tuple,list) and 1<=len(goals)<=128,'bounded service group')
    return tuple(state(v,True) for v in goals)

def binding(nav,p,token):
    need(type(nav) is Navigator and nav._page is not None and nav._page.ref is p and
         nav._page.token==token and nav._page.phase=='published' and
         nav._active(token,terminal=True),'current registered N84/T72 required')
    return nav._page

def decision(i,prior_token,prior_i,parent):
    need(type(i) is int and i in (0,1,2) and parent==prior_token and
         ((prior_i is None and i==0 and parent is None) or
          (prior_i is not None and prior_token is not None and i==prior_i+1)),
         'skipped, foreign or repeated version')
    return i<2

class World:
    def __init__(self):
        self._grid=self._nav=self._page=self._overlay=None
        self._broken=False

    def _check(self,token,routing=False):
        need(not self._broken and self._page is not None and
             (not routing or self._page.i<2),'inactive or terminal')
        return binding(self._nav,self._page.ref,token)

    def _out(self,token,**data):
        d=self._check(token)
        return dict(data,token=token,i=d.i,version=d.ref['version'],owner_id=d.ref['owner_id'],
                    source=d.kind,terminal=d.i==2,
                    issued=False,authorized=False,analysis_only=True)

    def refresh(self,nav,p,*,token):
        need(not self._broken,'failed transaction')
        self._broken=True
        d=binding(nav,p,token);old=self._grid
        need(self._nav is None or nav is self._nav,'new run requires new World')
        routing=decision(d.i,old.token if old else None,old.i if old else None,d.parent)
        grid=Masks(d)
        report=reconcile(old,grid) if old else None
        next_graph=Overlay(grid) if routing else None
        if old and routing:
            report['row_reuse']=transfer_cache(self._overlay,next_graph)
        self._page=d;self._nav=nav;self._grid=grid
        self._overlay=next_graph
        counts=grid.count()
        need(binding(nav,p,token) is d,'retired during build')
        self._broken=False
        return self._out(token,counts=counts,update=report,low=grid.low,pitch=PITCH,
                         routing=routing,root=d.root,old_quotes_valid=False)

    def ports(self,*,token,category='direct',h=0,c='F',unvisited='touch',offset=0,limit=64):
        """All physical crossings by category, paginated; no root or winner preselection."""
        self._check(token);g=self._grid
        need(category in CATEGORIES and type(h) is int and 0<=h<16 and c in ('F','R')
             and unvisited in ('touch','whole','all') and type(offset) is int and offset>=0
             and type(limit) is int and 1<=limit<=512,'port request')
        rows=[]
        for i,(x,y) in enumerate(g.frontier(category,h,c,unvisited)):
            if i<offset:continue
            if len(rows)==limit:
                return self._out(token,records=rows,next_offset=i)
            u=(x,y,h);v=T.step(u,c)
            rows.append(dict(source=u,cmd=c,target=(*v,1 if c=='F' else -1),
                        category=category,cost_ns=T.ns(h,c),incoming_domain=(0,-1,1),
                        root_reachability='unchecked'))
        return self._out(token,records=rows,next_offset=None)

    def inspect(self,u,c,*,token):
        d=self._check(token);u=state(u)
        need(c in ('S','F','R','+','-') and self._grid.flag(u),'atom domain')
        b,k=actual(u,c)
        e=evidence(d,b,k)
        tag=self._grid.category(u,c)
        if tag!='outside':
            need(e['ok']==(tag in ('direct','prior')),'mask vs literal evidence')
            if tag in ('unpaid','prior_unpaid'):
                need(e['missing_keys'] and not e['unknown'] and not e['low'] and not e['veto']
                     and all(d.read(q)[0]=='unresolved' for q in e['missing_keys']),'unpaid classification')
        return self._out(token,origin=u,cmd=c,category=tag,evidence=e,
             current_chart_edge=d.i<2 and tag in ('direct','prior'),
             touched_unvisited=sorted(set(b)&d.unvisited),wholly_unvisited=set(b)<=d.unvisited)

    def query(self,goals,*,token,start=None,level='strict',method='cover',cap=50000,cold=True):
        """start=None attaches the measured root. Otherwise a conditional chart question."""
        d=self._check(token,True);g=self._grid;goals=targets(goals)
        need(level in LEVELS and method in METHODS and type(cold) is bool,'search parameters')
        if start is None:
            seeds,join=entry_menu(d,g,level);s=d.root
        else:
            v=state(start);seeds={v:()};join=None;s=metric(v)
        graph=Overlay(g) if cold else self._overlay
        answer=graph.solve(seeds,goals,level,method,cap)
        result=dict(method=method,level=level,goals=goals,join=join,
                    chart_only=start is not None,work=answer['work'],cold=cold,
                    scope='same page, fixed world phase, stipulated entries and terminal set')
        if answer['status']!='found':
            return self._out(token,**result,status=answer['status'],no_physical_impossibility_claim=True)
        verified=witness(d,g,answer,s,level)
        return self._out(token,**result,**verified)

    def compare(self,goals,*,token,start=None,level='strict',cap=50000):
        """No incumbent from another method. Equal expansion allowance, including local SSSP."""
        results={m:self.query(goals,token=token,start=start,level=level,method=m,cap=cap,cold=True)
                 for m in METHODS}
        def mark(row):
            return (row['status'],row.get('cost_ns',row.get('optimistic_graph_cost_ns')))
        valid={'verified_literal','conditional_only','exhausted','no_entry'}
        ref=mark(results['full']);verdict={}
        for name,r in results.items():
            kind,price=mark(r)
            if ref[0] not in valid or kind not in valid:label='unresolved'
            elif ref==(kind,price):label='same'
            elif name in ('cover','boundary','spin') or ref[1] is None or (price is not None and price<ref[1]):
                label='contradiction'
            elif price is None:label='lost'
            else:label='slower'
            verdict[name]=label
        return self._out(token,rows=results,comparison=verdict,
                         stop_claim='contradiction' in verdict.values())

    def audit_rows(self,*,token,cap=50000):
        """Optional cold cross-check of all retained local rows, including absent exits."""
        self._check(token,True)
        rows=[];meter=Budget(cap)
        for (level,u),expected in tuple(self._overlay.cache.items()):
            try:
                actual,_=Overlay(self._grid).row(u,level,(),meter)
            except Exhausted:
                return self._out(token,status='budget',rows=rows,work=vars(meter))
            rows.append(dict(level=level,entry=u,match=expected==actual))
        return self._out(token,status=('empty' if not rows else 'same' if all(v['match'] for v in rows)
                         else 'contradiction'),rows=rows,work=vars(meter))

    def transfer(self,start,landing_xy,goals,*,token,level='strict',cap=50000):
        """A conditional local price relation. Not an instruction to visit that landing."""
        self._check(token,True);u=state(start);goals=targets(goals)
        need(level in LEVELS and type(landing_xy) in (tuple,list) and len(landing_xy)==2
             and all(type(v) is int for v in landing_xy),'specific crossing required')
        g=self._grid;meter=Budget(cap)
        if not g.ok(u,'S',level):return self._out(token,status='no_entry')
        try:groups,_=self._overlay.row(u,level,goals,meter)
        except Exhausted:return self._out(token,status='budget',work=vars(meter))
        rows=groups.get(tuple(landing_xy),{})
        if not rows:return self._out(token,status='no_first_crossing',work=vars(meter))
        report=select(g,rows,goals,level,True)
        return self._out(token,status='conditional' if level in ('pending','possible') else 'chart_relation',
                         level=level,origin=u,arrivals=list(sorted(rows.items())),profile=report,work=vars(meter))

    def reconcile(self,proposed,*,token,low,level='paid'):
        self._check(token)
        need(tuple(low)==self._grid.low,'proposed chart offset')
        return self._out(token,level=level,**check_proposal(self._grid,proposed,level))

