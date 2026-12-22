"""Single-root resumable A* on the frozen Scout lattice. No menu or reference solution API."""
from heapq import heapify, heappop, heappush, heapreplace
from common import T, work, terrain, direct, clocks, time_since, hit, PAGE
from scout_navigation.connect import spin

assert T.CMDS=='FR+-'
A,B,C=(T.ns(i,'F') for i in range(3))


def light(u,t):
    """Exact relaxed translation price with free heading, plus unavoidable net rotation."""
    x,y=abs(u[0]-t[0]),abs(u[1]-t[1])
    if x<y:x,y=y,x
    p=(x-2*y)*A+y*B if x>=2*y else (x-y)*B+(2*y-x)*C
    return p+spin(u[2],t[2])


class Label:
    __slots__=('state','g','parent','move','cursor')
    def __init__(self,state,price,parent=None,move=''):
        self.state=state
        self.g=price
        # These four fields are never edited. An improved price allocates a new object.
        self.parent=parent
        self.move=move
        self.cursor=-1  # unstarted, 0..3 next unchecked action, 4 complete

    def word(self):
        pieces=[]
        p=self
        while p.parent is not None:
            pieces.append(p.move)
            p=p.parent
        return ''.join(reversed(pieces))


class Continuation:
    def __init__(self,layer,root):
        assert layer.m.layer is layer and layer.m.root==root
        self.layer=layer
        self.root=terrain.pose(root)
        self.version=layer.m.version
        self.best={root:Label(root,0)}
        self.active={root}
        self.remaining=PAGE
        self.created=1
        self.alive=True

    def close(self):
        self.alive=False
        self.best.clear()
        self.active.clear()
        self.layer=None

    def _current(self):
        if not self.alive:
            raise ValueError('closed chart')
        l=self.layer
        if l.m.layer is not l or l.m.version!=self.version or l.version!=self.version or l.m.root!=self.root:
            raise ValueError('new chart required')

    def _target(self,t):
        best=None
        for gear in ((-1,0,1) if t[3] is None else (t[3],)):
            q=self.best.get((*t[:3],gear))
            if q and (best is None or q.g<best.g):
                best=q
        return best

    def _relax(self,label,c,t,Q,r):
        u=label.state
        v=T.next_state(u,c)
        price=label.g+T.ns(u[2],c)
        prev=self.best.get(v)
        if prev and prev.g<=price:
            return
        if prev:
            r['improvements']+=1
            if prev.cursor==4:
                r['closed_reopens']+=1
            elif prev.cursor>=0:
                r['discarded_partial']+=1
        new=Label(v,price,label,c)
        self.best[v]=new
        self.active.add(v)
        self.created+=1
        heappush(Q,(price+direct.turn_bound(v,t),-price,v,True))
        r['new_exact_keys']+=1
        if hit(v,t):
            return new

    def plan(self,goal):
        self._current()
        t=terrain.pose(goal,goal=True)
        l=self.layer
        s=self.root
        r=self.stats=dict(goal=t,start=s,labels_before=len(self.best),open_before=len(self.active),
                cap_before=self.remaining,pops=0,completed=0,resumes=0,reordered=0,refinements=0,
                new_exact_keys=0,stale=0,improvements=0,closed_reopens=0,discarded_partial=0,
                checked=0,heap_peak=0,bound_at_stop=None,cut_empty=False,certified=False,
                stopped_phase=None,paused=None,preexisting_target=None,rekey=None)
        base=dict(start=s,goal=t,ok=False)
        Q=[]
        phase='endpoints'
        candidate=None
        try:
            if not l.ok(s) or not l.ok(t):
                return dict(base,status='unsupported_pose',why=l.why(s if not l.ok(s) else t,'S'))
            phase='rekey'
            rekey=clocks()
            candidate=self._target(t)
            if candidate:
                r['preexisting_target']=dict(price=candidate.g,end=candidate.state,cursor=candidate.cursor)
            # The old priority is never consulted for a new destination. All unfinished
            # labels get a key immediately, including partially expanded ones.
            Q=[(q.g+light(u,t),-q.g,u,False) for u in self.active for q in (self.best[u],)]
            heapify(Q)
            r['rekey']=time_since(rekey)
            r['heap_peak']=r['reordered']=len(Q)
            phase='expand'
            while True:
                while Q:
                    lb,ng,u,exact=Q[0]
                    node=self.best[u]
                    if node.g!=-ng or node.cursor==4:
                        heappop(Q)
                        r['stale']+=1
                        continue
                    if candidate and lb>=candidate.g:
                        break
                    if exact:
                        break
                    bound=node.g+direct.turn_bound(u,t)
                    assert bound>=lb
                    heapreplace(Q,(bound,ng,u,True))
                    r['refinements']+=1
                if candidate and (not Q or Q[0][0]>=candidate.g):
                    # Keep the target in active unless it was actually expanded.
                    # The upper bound is never borrowed from an outside answer.
                    r['bound_at_stop']=Q[0][0] if Q else None
                    r['cut_empty']=not Q
                    r['bound_closed']=True
                    word=candidate.word()
                    phase='audit'
                    proof=l.replay(s,word,audit=True)
                    assert proof['ok'] and proof['ns']==candidate.g and proof['end']==candidate.state and hit(candidate.state,t)
                    r['certified']=True
                    return dict(start=s,goal=t,ok=True,status='verified',word=word,waypoints=[s,proof['end']],
                            **{k:proof[k] for k in ('end','ns','margin','prior_checks')})
                if not Q:
                    assert not self.active and candidate is None
                    r['cut_empty']=True
                    return dict(base,status='direct_exhausted')
                lb,ng,u,exact=heappop(Q)
                assert exact and u in self.active and node.g==-ng
                if node.cursor<0:
                    if not self.remaining:
                        r['bound_at_stop']=lb
                        r['stopped_phase']='page_budget'
                        return dict(base,status='direct_budget')
                    r['pops']+=1
                    self.remaining-=1
                    node.cursor=0
                else:
                    r['resumes']+=1
                # The node is still active while its actions are being processed.
                # charge() may raise before check(). Only advance past a returned check.
                for i in range(node.cursor,4):
                    c=T.CMDS[i]
                    if l.ok(u,c):
                        new=self._relax(node,c,t,Q,r)
                        if new and (candidate is None or (new.g,new.state)<(candidate.g,candidate.state)):
                            candidate=new
                    node.cursor=i+1
                    r['checked']+=1
                    if len(Q)>r['heap_peak']:r['heap_peak']=len(Q)
                self.active.remove(u)
                r['completed']+=1
        except work.BudgetExhausted:
            r['stopped_phase']=phase
            if phase=='expand':
                # Reconsider this exact partial label alongside the entire new
                # frontier on the next call. Its lower bound is still admissible.
                assert 0<=node.cursor<4 and node.state in self.active
                r['paused']=dict(state=node.state,price=node.g,cursor=node.cursor,next=T.CMDS[node.cursor])
                r['bound_at_stop']=min(lb,Q[0][0]) if Q else lb
            return dict(base,status='work_budget')
        finally:
            r.update(cap_after=self.remaining,labels_after=len(self.best),open_after=len(self.active),
                     created_to_date=self.created,upper_ns=candidate.g if candidate else None,
                     upper_end=candidate.state if candidate else None,upper_cursor=candidate.cursor if candidate else None)
            assert r['pops']==r['cap_before']-self.remaining and self.remaining>=0
            assert not r['certified'] or r['cut_empty'] or r['bound_at_stop']>=r['upper_ns']
