"""T78 D. No IO, planning, model or command. N91 inspection imports its public class lazily."""
from dataclasses import dataclass, asdict
from hashlib import sha256
import json
import math
import struct
from time import monotonic_ns

OFF=((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))
WEIGHT='0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4'
PROFILE='00dc38c5c963f14606a64afd436822d97adac7065105d8cfd89ea34bf98d7e63'
AGE=30_000_000_000
TICK=100_000_000

def need(ok,why):
    if not ok: raise ValueError(why)

def digest(v):
    return sha256(json.dumps(v,sort_keys=True,allow_nan=False,separators=(',',':')).encode()).hexdigest()

def sha(v):
    return type(v) is str and len(v)==64 and v!='0'*64 and all(c in '0123456789abcdef' for c in v)

def ints(v,n):
    need(type(v) in (list,tuple) and len(v)==n and all(type(x) is int for x in v),'world integer tuple')
    return tuple(v)

def key(k):
    t=ints(k,4)
    need(0<=t[2]<8 and t[3] in (50,65),'head or gate')
    return t

def centre(k):
    x,y,h,_=key(k)
    a,b=OFF[h]
    return x-a,y-b

def region(q):
    x,y=(4*abs(n) for n in ints(q,2))
    if (x+2)**2+(y+2)**2<=90000: return 'inside'
    if max(0,x-2)**2+max(0,y-2)**2<=90000: return 'boundary'
    return 'outside_disk'

def unique(seq):
    return tuple(dict.fromkeys(seq))

def _debt_fields(debt,token):
    d=debt['diagnostic']
    need(debt['control_eligible'] is False and debt['cannot_extend_request'] is True and
         d['token']==token and d['terminal'] is False and d['issued'] is False and
         d['authorized'] is False and d['analysis_only'] is True and
         d['method']=='boundary' and d['cold'] is True and d['chart_only'] is False and
         d['level'] in ('possible','pending'),'not N91 debt')
    if d['status']!='conditional_only':
        need(d['status'] in ('budget','no_entry','exhausted','undecided') and
             debt['windows'] is None,'false zero debt')
        return None
    s=d['support']
    keys=tuple(map(key,s['keys']))
    due=tuple(map(key,s['unpaid_keys']))
    xy=tuple(sorted({k[:2] for k in due}))
    need(s['ok'] is True and keys==tuple(sorted(set(keys))) and due==tuple(sorted(set(due)))
         and set(due)<=set(keys) and due==tuple(map(key,d['unpaid'])) and
         all(xy==tuple(ints(q,2) for q in seq) for seq in
             (s['needed_windows'],d['windows'],debt['windows'])),'debt list mismatch')
    need(d['depends_on_prior'] is bool(s['prior_cells'] or s['prior_direction']) and
         (d['level']=='possible' or not d['depends_on_prior']),'prior in pending')
    return keys,due,xy

def inspect91(world,debt,*,token):
    from research.navigation.s02.n85.network import World
    need(type(world) is World and sha(token),'registered N85 only')
    p=world._check(token,True)
    d=debt['diagnostic']
    need(d['i']==p.i and d['version']==p.ref['version'] and d['owner_id']==p.ref['owner_id']
         and d['source']==p.kind,'foreign debt')
    fields=_debt_fields(debt,token)
    out=dict(token=token,status=d['status'],level=d['level'],keys=None,unpaid=None,windows=None,
             analysis_only=True,cannot_extend_request=True,control_eligible=False,issued=False,authorized=False)
    if fields is not None:
        keys,due,xy=fields
        states={k:p.read(k)[0] for k in keys}
        need(all(v in ('input_pass','prior_direction','unresolved') for v in states.values())
             and due==tuple(k for k,v in states.items() if v=='unresolved')
             and all(q in p.scorable and q not in p.evaluated for q in xy),'changed gate')
        s=d['support']
        pc={ints(q,2) for q in s['prior_cells']}
        need(all(p.source(q)=='prior_only' for q in pc) and
             tuple(map(key,s['prior_direction']))==tuple(k for k,v in states.items() if v=='prior_direction'),
             'prior evidence')
        index={q:[] for q in xy}
        for k in due:index[k[:2]].append(k)
        out.update(keys=keys,unpaid=due,windows=xy,prior_cells=tuple(sorted(pc)),
                   references=tuple((q,tuple(v)) for q,v in index.items()))
    need(world._check(token,True) is p,'retired during inspection')
    return out

@dataclass(frozen=True)
class Binding:
    run:str
    arm:str
    source:str
    i:int
    version:int
    parent:object
    previous_stream:object
    stream:str
    material_token:str
    prefix:str
    root:tuple
    low:tuple
    source_ns:int
    end_ns:int
    callback:int
    received:int
    ready:int
    deadline:int
    remaining:int
    source_id:str
    terminal:bool=False

    def expiry(self):
        return min(self.deadline,self.callback+AGE,self.received+AGE)

    def check(self):
        need(all(type(x) is str and x.strip() for x in (self.run,self.arm,self.source_id)) and
             type(self.source) is str and self.source in ('native_live','offline_strict_cpu')
             and self.terminal is False,'source, arm or terminal')
        for n in (self.i,self.version,self.source_ns,self.end_ns,self.callback,self.received,
                  self.ready,self.deadline,self.remaining):
            need(type(n) is int and n>=0,'clock or count')
        need(self.remaining<=241**2 and self.version==self.i+1 and self.end_ns-self.source_ns==TICK and
             self.source_ns==self.i*TICK and
             0<self.callback<=self.received<=self.ready<self.expiry(),'clock/version')
        need(all(sha(x) for x in (self.material_token,self.prefix,self.stream))
             and ((self.parent is self.previous_stream is None) if self.i==0 else
             (sha(self.parent) and sha(self.previous_stream) and self.stream!=self.previous_stream
              and self.parent!=self.material_token)),'chain')
        need(type(self.low) is tuple and ints(self.low,2)==self.low and type(self.root) is tuple
             and len(self.root)==4 and all(type(v) in (int,float) and math.isfinite(v) for v in self.root[:3])
             and type(self.root[3]) is int and self.root[3] in (-1,0,1),'root and crop')

@dataclass(frozen=True)
class Request:
    binding:Binding
    cells:tuple
    risks:tuple
    routes:tuple
    mandatory:tuple
    keys:tuple
    windows:tuple
    coverage:tuple

    @property
    def request_id(self):
        return digest(['T78.v1',PROFILE,WEIGHT,asdict(self)])

    def bounds(self):
        # Slice starts and exclusive ends for tensor axis 0=X reversed, axis 1=Y reversed.
        u,v=self.binding.low
        return tuple((x,y,240-x+u,291-x+u,240-y+v,291-y+v) for x,y in self.windows)

def _spot(low,q,bits):
    x,y=q
    a,b=low
    direct,context,veto=bits
    if veto:return 'veto'
    if not (a<=x<a+241 and b<=y<b+241):return 'outside'
    if direct:return 'direct'
    return 'prior_only' if region(q)=='inside' else 'unknown'

def plan(binding,cells,risks,routes,*,mandatory=()):
    need(type(binding) is Binding,'binding')
    binding.check()
    need(type(mandatory) in (tuple,list) and type(routes) in (tuple,list),'ordered inputs')
    mandatory=tuple(map(key,mandatory))
    immutable=[]
    names=set()
    for name,level,body,keys in routes:
        need(type(name) is str and name and name not in names and type(level) is str
             and level in ('strict','paid') and type(body) in (tuple,list,set,frozenset) and body
             and type(keys) in (tuple,list),'complete labelled route')
        names.add(name)
        immutable.append((name,level,tuple(sorted({ints(q,2) for q in body})),tuple(map(key,keys))))
    legs=tuple(immutable)
    ks=unique((*mandatory,*(k for _,_,_,seq in legs for k in seq)))
    deps={q for _,_,body,_ in legs for q in body}
    deps.update(q for k in ks for q in (k[:2],centre(k)))
    old=set(map(key,risks))
    need(all((*k[:3],65) in old for k in old),'partial low latch')
    need(binding.i!=0 or not old,'foreign history at startup')
    # Sparse inputs are a projection of authenticated world masks. No implicit zero for a missing cell.
    need(type(cells) is dict and all(type(q) is tuple and ints(q,2)==q for q in cells),
         'sparse absolute XY dictionary')
    snap={}
    for q in sorted(deps):
        need(q in cells,'missing cell evidence')
        row=cells[q]
        bits=tuple(row[n] for n in ('direct','context','veto'))
        need(all(type(x) is bool for x in bits),'boolean evidence')
        x,y=q;u,v=binding.low
        need((u<=x<u+241 and v<=y<v+241) or not any(bits[:2]),'outside crop has data')
        snap[q]=bits
    w=unique(k[:2] for k in ks if snap[k[:2]]==(True,True,False))
    need(len(w)<=binding.remaining,'insufficient window budget; no truncation')
    coverage=[]
    for q,bits in snap.items():
        row=cells[q]
        flags=tuple(row.get(n) for n in ('seen','visited','unvisited'))
        if flags!=(None,None,None):
            seen,visited,unvisited=flags
            need(all(type(x) is bool for x in flags) and (not bits[0] or seen)
                 and (not unvisited or (bits[0] and not visited)),'inconsistent coverage')
            coverage.append((q,flags))
    return Request(binding,tuple(snap.items()),tuple(sorted(old)),legs,mandatory,ks,w,tuple(coverage))

def needed92(routes,mandatory=()):
    """Cells for the complete ordered N92 projection plus the unmodified local readers."""
    out=set()
    for _,_,body,ks in routes:
        out.update(ints(q,2) for q in body)
        out.update(q for k in map(key,ks) for q in (k[:2],centre(k)))
    out.update(q for k in map(key,mandatory) for q in (k[:2],centre(k)))
    return tuple(sorted(out))

def freeze92(binding,frozen,cells,risks,*,mandatory,material_token,root):
    """Caller passes N92.freeze78 result from this material phase, not a post-score winner."""
    need(binding.material_token==material_token and digest(binding.root)==digest(root),'projection root/token')
    routes=frozen['routes']
    need(type(routes) in (tuple,list) and
         {ints(q,2) for q in frozen['cells']}==set(needed92(routes)),'incomplete N92 geometry')
    for field in ('token','material_token'):
        if field in frozen:need(frozen[field]==material_token,'wrong N92 material')
    if 'root' in frozen:need(digest(frozen['root'])==digest(root),'wrong N92 pose')
    req=plan(binding,cells,risks,routes,mandatory=mandatory)
    need(len(req.coverage)==len(req.cells),'missing sweep coverage')
    return req

def _explain(req,values):
    bits=dict(req.cells)
    spots={q:_spot(req.binding.low,q,b) for q,b in bits.items()}
    old=set(req.risks)
    low={(*q,k,g) for q,v in values.items() for k,f in enumerate(v) for g in (50,65) if f<g/100}
    # Independent of the display order: unknown support/context remains unknown after removing lows.
    gates={}
    for k in req.keys:
        q=k[:2];c=centre(k);a,b=spots[q],spots[c]
        eligible=bits[q]==(True,True,False)
        if 'veto' in (a,b): base='veto'
        elif 'outside' in (a,b): base='outside'
        elif b=='unknown': base='centre_unknown'
        elif a=='unknown': base='front_unknown'
        elif q in values: base='input_pass'
        elif eligible: base='unresolved'
        elif region(q)==region(c)=='inside': base='prior_direction'
        else: base='no_context' if a=='direct' else 'no_direct_front'
        status=('veto' if base=='veto' else 'input_low' if k in low else
                'latched_low' if k in old else base)
        gates[k]=dict(front=q,centre=c,front_status=a,centre_status=b,scorable=eligible,
                      evaluated=q in values,base_without_lows=base,status=status,
                      current_low=k in low,history_low=k in old)
    reports=[]
    for name,level,body,keys in req.routes:
        readers=unique(keys)
        pts=unique((*body,*(q for k in readers for q in (k[:2],centre(k)))))
        missing=tuple(q for q in pts if spots[q] in ('unknown','outside'))
        veto=tuple(q for q in pts if spots[q]=='veto')
        prior=tuple(q for q in pts if spots[q]=='prior_only')
        pd=tuple(k for k in readers if gates[k]['base_without_lows']=='prior_direction')
        undecided=tuple(k for k in readers if gates[k]['base_without_lows'] not in
                        ('input_pass','prior_direction'))
        here=tuple(k for k in readers if k in low)
        past=tuple(k for k in readers if k in old)
        base=not (veto or missing or undecided or (level=='strict' and (prior or pd)))
        ok=base and not (here or past)
        zones={r:tuple(q for q in body if region(q)==r) for r in ('inside','boundary','outside_disk')}
        reports.append(dict(route_id=name,level=level,body_zones=zones,
             crosses_disk=bool(zones['boundary'] or (zones['inside'] and zones['outside_disk'])),
             prior_cells=prior,prior_direction=pd,missing=missing,veto=veto,other_gate_blocks=undecided,
             history_low=past,current_low=here,terrain_pass=ok,without_all_low=base,
             without_current_low=base and not past,current_decisive=bool(base and here and not past),
             state='veto' if veto else 'low' if here or past else 'unknown' if not base else 'supported'))
    coverage=dict(req.coverage)
    return dict(request_id=req.request_id,binding=req.binding,windows=req.windows,evaluated=tuple(values),
                coverage=coverage,coverage_complete=len(coverage)==len(bits),
                effective_unvisited=tuple(q for q,f in coverage.items() if f[2] and not bits[q][2]),
                no_direct_history=tuple(q for q,f in coverage.items() if not f[0]),
                history_only=tuple(q for q,f in coverage.items() if f[0] and not bits[q][0]),
                unpaid=tuple(q for q in req.windows if q not in values),gates=gates,spots=spots,
                routes=tuple(reports),risk_keys=tuple(sorted(old|low)),new_low=tuple(sorted(low-old)),
                issued=False,authorized=False,analysis_only=True)

def explain(req):
    """Material-only report. No numeric input path."""
    return _explain(req,{})

def route92(route_id,level,body,readers,*,keys,windows):
    """Cross-check one control OR first from the public N92 ordered projection."""
    seq=[]
    for segment,ordinal,refs in readers:
        need(type(segment) is int and type(ordinal) is int and type(refs) in (list,tuple),
             'N92 reader occurrence')
        seq.extend(map(key,refs))
    need(unique(seq)==tuple(map(key,keys)) and
         unique(k[:2] for k in seq)==tuple(ints(q,2) for q in windows),'N92 projection mismatch')
    return route_id,level,body,tuple(seq)

def _vectors(row,q,batch):
    need(type(row) is dict and set(row)=={'xy','patch','accepted','margin','vectors'}
         and ints(row['xy'],2)==q and row['accepted'] is True and sha(row['patch']),
         'bad patch or order')
    vv=row['vectors']
    need(type(vv) in (list,tuple) and len(vv) in (2,4) and all(
         type(v) in (list,tuple) and len(v)==8 and all(type(x) is float and math.isfinite(x)
         and 0<=x<=1 for x in v) for v in vv),'need eight FP32 and reference channels')
    delta=min(abs(x-g) for v in vv[:2] for x in v for g in (.50,.65))
    need(type(row['margin']) is float and delta==row['margin']
         and len(vv)==(4 if batch>1 and delta<=1e-4 else 2),'single-window recheck')
    for col in zip(*vv):
        need(struct.unpack('<f',struct.pack('<f',col[0]))[0]==col[0] and
             max(col)-min(col)<=1e-4 and all((min(col)>=g)==(max(col)>=g) for g in (.50,.65)),
             'dual implementation drift or gate disagreement')
    return tuple(vv[0])

def _delivery(req,d):
    b=req.binding
    need(d['request_id']==req.request_id and sha(d['token']) and
         d['token'] not in (b.material_token,b.parent) and d['profile']==PROFILE,
         'different request, model profile or publication')
    for t in ('compute_start','compute_end','published'):
        need(type(d[t]) is int,'monotonic ns')
    need(b.ready<=d['compute_start']<=d['compute_end']<=d['published']<b.expiry(),
         'late or unordered publication')
    n=len(req.windows)
    need(type(d['answers']) in (list,tuple) and len(d['answers'])==n and
         type(d['debited']) is int and d['debited']==n,'incomplete or overbilled')
    if n:
        need(d['weight']==WEIGHT and type(d['ht_ns']) is int and d['ht_ns']==b.end_ns and
             type(d['ht_mono']) is int and d['ht_mono']==d['published'],'HT identity or clock')
    else:
        need(d['weight'] is d['ht_ns'] is d['ht_mono'] is None,'false HT delivery')
    return {q:_vectors(row,q,min(8,n-8*(j//8)))
            for j,(q,row) in enumerate(zip(req.windows,d['answers']))}

def successor(previous,token,now,*,debit,low_keys,published):
    """Pairwise necessary checks. Full veto/history/prefix and receipt remain issuer obligations."""
    b=previous.binding;c=now.binding
    b.check();c.check()
    need(sha(token) and c.parent==token and c.previous_stream==b.stream and c.source_id==b.source_id and
         (c.run,c.arm,c.source,c.i,c.source_ns)==(b.run,b.arm,b.source,b.i+1,b.end_ns)
         and c.prefix!=b.prefix and type(published) is int and
         b.ready<=published<b.expiry() and c.received>published and
         type(debit) is int and debit==len(previous.windows) and
         c.remaining==b.remaining-debit,'chain or debit')
    need(set(previous.risks)<=set(now.risks) and set(now.risks)==set(map(key,low_keys)),
         'lost low latch')
    table=dict(now.cells)
    need(all(q not in table or table[q][2] for q,bits in previous.cells if bits[2]),
         'lost veto')
    history=dict(now.coverage)
    need(all(q not in table or (q in history and history[q][0])
             for q,f in previous.coverage if f[0]),'lost direct history')
    return True

class Inbox:
    """One material request. Caller holds serialized owner lock. No fallback on any failure."""
    def __init__(self,request,*,current,authenticate):
        need(type(request) is Request and callable(current) and callable(authenticate),'trust boundary')
        request.binding.check()
        self._req=request
        self._current=current
        self._authenticate=authenticate
        self._expiry=request.binding.expiry()
        self._state='new'
        self._values=None
        self._check(request.binding.material_token,request.binding.ready)

    def _check(self,token,ready):
        b=self._req.binding
        try:
            need(self._current(b,token) is True and ready<=monotonic_ns()<self._expiry,
                 'foreign, expired or retired version')
        except BaseException:
            self.retire()
            raise

    def retire(self):
        self._state='retired'
        self._values=None

    def for_i98(self,page):
        """Compare a separately trusted I98 page. Never manufacture a link, receipt or permission."""
        try:
            out=self.read()
            b=self._req.binding
            need(page['verified'] is True and page['previous_token_retired'] is (b.i>0)
                 and (b.i>0 or page['stationary_first_scan'] is True),'unverified successor')
            expected=dict(run=b.run,arm=b.arm,source=b.source_id,i=b.i,observed_i=b.i,
                source_ns=b.source_ns,end_ns=b.end_ns,version=b.version,parent=b.parent,
                previous_stream=b.previous_stream,stream=b.stream,origin_stream=b.stream,
                received=b.received,published=self._published,token=self._token,root=b.root)
            need(digest({k:page[k] for k in expected})==digest(expected),'foreign I98 page')
            ready=self._published if self._values else b.ready
            need(type(page['ready']) is int and ready<=page['ready']<=self._published
                 and type(page['expires']) is int and self._published<page['expires']<=b.expiry()
                 and monotonic_ns()<page['expires'],'I98 clock')
            need(out['coverage_complete'] and type(page['root_stop_ok']) is bool,'incomplete support')
            self._expiry=min(self._expiry,page['expires'])
            out.update(root_stop_ok=page['root_stop_ok'],ready=page['ready'],expires=page['expires'])
            self._check(self._token,self._published)
            need(monotonic_ns()<page['expires'] and self._state=='accepted','expired I98 page')
            return out
        except BaseException:
            self.retire()
            raise

    def for_i99(self,page):
        """Trusted receipt, no registration. Never infer gate status for a proposal absent from routes."""
        record=self.for_i98(page)
        rows=[]
        for row in record['routes']:
            state=row['state']
            verdict=('reject' if state in ('veto','low') else
                     'allow' if state=='supported' and record['root_stop_ok'] else 'unknown')
            rows.append(dict(route_id=row['route_id'],terrain=verdict,
                reason=state if record['root_stop_ok'] or verdict=='reject' else 'root_unverified',
                current_decisive=row['current_decisive'] and record['root_stop_ok'],
                evidence=digest(row)))
        self._check(self._token,self._published)
        return dict(request_id=record['request_id'],token=self._token,root=self._req.binding.root,
                    routes=tuple(rows),authorized=False,issued=False,analysis_only=True)

    def receive(self,delivery):
        try:
            need(self._state=='new','one receipt only')
            self._state='checking'
            req=self._req
            frozen=digest(delivery)
            values=_delivery(req,delivery)
            token=delivery['token'];published=delivery['published']
            self._check(token,published)
            need(self._authenticate(req,delivery) is True and digest(delivery)==frozen
                 and self._state=='checking','unverified issuer, patch or response')
            self._token=token
            self._published=published
            self._values=values
            self._state='accepted'
            return self.read()
        except BaseException:
            self.retire()
            raise

    def read(self):
        try:
            need(self._state=='accepted','no current receipt')
            self._check(self._token,self._published)
            req=self._req
            result=_explain(req,self._values)
            result.update(token=self._token,published=self._published,
                          evaluated_count=len(self._values),channels=8*len(self._values))
            self._check(self._token,self._published)
            need(self._state=='accepted','retired during read')
            return result
        except BaseException:
            self.retire()
            raise
