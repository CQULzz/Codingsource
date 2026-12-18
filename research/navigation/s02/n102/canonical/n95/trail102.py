"""Private, append-only by convention. Requires external custody before scoring.
No environment hooks, capability creation, replanning or control.
"""
SCHEMA='N102/1'


class Trail:
    def __init__(self,d,probes,level):
        self.token=d.token
        self.events=[]
        self.offers=[]
        self.pending={}
        self.site=set(probes)
        self.emit('map',d.run_id,d.i,d.phase,d.token,d.root,d.low,level,
                  tuple(probes.items()),tuple((xy,xy in d.direct,xy in d.unvisited,
                                                xy in d.visited) for xy in probes))

    def emit(self,*fields):
        slot=len(self.events)
        self.events.append(fields)
        return slot

    def origin(self,slot):
        return self.token,slot

    def retain(self,chart,slot):
        # Strong reference prevents object-id recycling. Object IDs are never exported.
        self.pending[id(chart)]=(chart,slot)

    def offer(self,rid,chart):
        if chart:
            original,slot=self.pending[id(chart)]
            if original is not chart:
                raise ValueError('N102 unbound chart')
        else:
            slot=None
        self.offers.append((rid,slot))


class Walk:
    def __init__(self,G,t,level,method,cap,avoid):
        self.log=G.trail
        self.G=G
        self.sid=self.log.emit('search',G.branch,t,level,method,cap,avoid)
        self.parents={}
        self.pop=None

    def emit(self,kind,*args):
        return self.log.emit(kind,self.sid,*args)

    def seed(self,u,lead,cost):
        self.parents[u]=self.emit('seed',u,tuple(lead),cost)

    def expand(self,u,price,goal):
        # Pop is not synonymous with successor expansion. Goals are absorbing.
        self.pop=self.emit('pop',u,price,self.parents[u],u[:2] in self.log.site,goal,
                           u[:2] in self.G.probes)

    def trial(self,kind,dst,got,r):
        return self.emit('trial',self.pop,kind,dst,
                         None if got is None else (got[0],''.join(got[1])),
                         r.get('status'),r.get('pops'),r.get('tried'))

    def consider(self,u,w,v,dt,price,old,edge):
        if old is not None and price>=old:
            self.emit('skip',self.pop,w,v,dt,price,old,self.parents[v],edge)
        else:
            prev=self.parents.get(v)
            self.parents[v]=self.emit('relax',self.pop,u,w,v,dt,price,old,prev,edge)

    def capture(self,chart,u,tail=None):
        # Read the current mutable parent map NOW, not the state of this map at
        # the end of the query and not the immutable chain at a prior pop.
        path=[]
        for _ in range(len(chart['words'])-int(tail is not None)):
            slot=self.parents[u]
            path.append(slot)
            u=self.log.events[slot][3]  # relax,sid,pop,FROM,word,...
        path.reverse()
        slot=self.emit('chart',self.pop,self.parents[u],tuple(path),tail)
        self.log.retain(chart,slot)

    def done(self,status,rec):
        self.emit('done',status,rec['pops'],rec['hybrid_pops'])


def snapshot(nav,book):
    """Detach only private immutable event fields from this original material cycle."""
    d=nav.d
    tape=nav.graph.trail
    s=book['scope']
    refs=tuple(tape.offers)
    if not (d.phase=='material' and not d.evaluated and d.token==tape.token==s['material_token']
            and s['root']==d.root and book['complete'] is True and book['frozen'] is not None
            and tuple(r for r,_ in refs)==tuple(r['route_id'] for r in book['rows'])):
        raise ValueError('N102 no complete current source book')
    return (SCHEMA,d.token,book['enumeration_sha'],book['frozen']['fingerprint'],
            tuple(tape.events),refs)
