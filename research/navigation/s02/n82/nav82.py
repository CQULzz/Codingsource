"""N82 C71. Read-only worker API. Does not own a clock, scene, trajectory stream or actuator."""
from hashlib import sha256
from heapq import heappush,heappop
from math import hypot,pi,isfinite,cos,sin
from .motion import T,S,advance,hits,play,need,TICK,pose,tile,angle,time_ns,name
from .source82 import Delivered,integer
from .graph import Layer,initial,capok,run,entry,unpack,advanced
from .t70 import request_local,delivered
from .evidence import root_box

def _id(token,start,goal,acts,ns):
    return sha256(repr((token,tuple(start),tuple(goal),tuple(tuple(a) for a in acts),ns)).encode('ascii')).hexdigest()
def _bad(reason,**kw):
    return dict(ok=False,reason=reason,issued=False,authorized=False,**kw)
def _stale(token):return _bad('stale',token=token)
def _diag(layer):
    return dict(reasons=dict(layer.reasons),first=dict(layer.examples),
                total_cached=len(layer.cache),requested=sorted(layer.needed))
def _reason(layer):
    missing={'outside','support','front_outside','front_support','context','unresolved','unscored',
             'centre_unknown','front_unknown','no_context','unpublished','unrequested','missing_score'}
    if missing.intersection(layer.reasons):return 'missing'
    return 'not_connected_in_library'
def _parts(primitives):
    """One immutable packet only. Never silently round a partial primitive up."""
    parts=[];left=TICK
    for c in primitives:
        if not left:break
        paid=min(left,c['dt_ns']);f=paid/c['dt_ns']
        left-=paid
        parts.append((TICK-left,c['ds_m']*f,c['dyaw_rad']*f))
    if left:parts.append((TICK,0.,0.))
    return parts,left

class Navigator:
    def __init__(self,*,hybrid_cap=32):
        need(capok(hybrid_cap),'hybrid cap')
        self.p=None;self.now=None;self.layer=None;self.hybrid_cap=hybrid_cap
    def _live(self,tok):
        return self.p is not None and self.p.valid(tok,self.now)
    def update(self,page,*,now_ns,gear):
        prev=self.p;d=page if type(page) is Delivered else delivered(page,now_ns)
        need(integer(gear) and gear==d.root[3] and d.valid(d.token,now_ns) and d.end_ns==now_ns,'clock/gear/version')
        if prev:
            need((prev.run_id,prev.scene,prev.rig,prev.frame_id,prev.origin)==
                 (d.run_id,d.scene,d.rig,d.frame_id,d.origin),'mixed run, frame or rig')
            if prev.token==d.token:
                need(d.end_ns==prev.end_ns and d.root==prev.root and self._live(d.token),'token collision')
                if d.kind=='unit':need(prev is d,'unit token collision')
                return dict(self._info(),unchanged=True)
            need(d.parent==prev.token and d.end_ns==prev.end_ns+TICK,'missing predecessor')
        self.p=d;self.now=now_ns;self.layer=Layer(d,now_ns)
        return self._info()
    def _info(self):
        p=self.p
        return dict(ok=True,token=p.token,parent=p.parent,epoch_ns=self.now,root=p.root,source=p.kind,
                    run_id=p.run_id,scene=p.scene,frame_id=p.frame_id,gear=p.root[3],
                    chart_zero=self.layer.zero,phase_m=self.layer.ph,root_box=root_box(p),stop=self.layer.root_pass,
                    unchanged=False,retired_previous=True,authorized=False,issued=False)
    def requests(self,*,token,steps=3):
        if not self._live(token):return _stale(token)
        return request_local(self.p,token=token,now_ns=self.now,steps=steps)
    def _quote(self,goal,actions,method,how,search,macro=(),proof=None):
        page=self.p
        if proof is None:proof=play(page,self.now,page.root,actions,detail=True)
        if not proof['ok']:
            return _bad('replay_rejected',token=page.token,detail=proof,search=search)
        if not hits(proof['end'],goal):return _bad('wrong_end',token=page.token,end=proof['end'])
        if not self._live(page.token):return _stale(page.token)
        end=proof['end'];q=tile(*end[:2],page.origin)
        cmds=proof['primitives']
        return dict(ok=True,reason='pass',id=_id(page.token,page.root,goal,actions,proof['cost_ns']),
             token=page.token,version=page.token,start=page.root,now_ns=self.now,goal=tuple(goal),end=end,
             cost_ns=proof['cost_ns'],end_ns=self.now+proof['cost_ns'],method=method,selected=how,
             search=search,word=''.join(z['cmd'] for z in cmds),primitives=cmds,
             waypoints=[page.root]+[z['end'] for z in cmds],macro=list(macro),
             unvisited=None if page.unvisited is None else q in page.unvisited,
             body=proof['body'],keys=proof['keys'],margin=proof['margin'],
             issued=False,authorized=False)
    def options(self,*,token):
        if not self._live(token):return _stale(token)
        rows=[];p=self.p
        for c,a in initial(p.root):
            check=play(p,self.now,p.root,(a,),detail=True)
            if check['ok']:
                rows.append(self._quote(check['end'],(a,),'local','root',{},proof=check))
            else:rows.append(_bad(check['reason'],cmd=c,detail=check,token=token))
        if not self._live(token):return _stale(token)
        return dict(ok=True,token=token,start=p.root,records=rows,admitted=sum(v['ok'] for v in rows),
                    stop=self.layer.root_pass,issued=False,authorized=False)
    def query(self,goal,*,token,method='v1',max_expand=12000):
        if not self._live(token):return _stale(token)
        if not pose(goal,True) or method not in ('direct','v1','full') or not capok(max_expand):
            return _bad('invalid_request',token=token)
        p=self.p;g=tuple(goal)
        if not self.layer.root_pass['ok']:
            return _bad('root_'+self.layer.root_pass['reason'],token=token,detail=self.layer.root_pass)
        if hypot(g[0]-p.root[0],g[1]-p.root[1])>16:return _bad('outside_local_library',token=token)
        if abs(g[2] or 0)>1000:return _bad('yaw_out_of_range',token=token)
        # Retain only same-page physical evidence, distinguish query-specific rejections.
        layer=self.layer;layer.reasons.clear();layer.examples.clear();layer.needed.clear()
        ans,meta=run(layer,g,method,max_expand,self.hybrid_cap)
        meta['feedback']=_diag(layer)
        if not self._live(token):return _stale(token)
        if ans is None:
            why='budget' if meta['status']=='budget' else _reason(layer)
            if method=='direct' and why!='missing':why='direct_rejected'
            return _bad(why,token=token,search=meta)
        acts,macros,how=ans
        return self._quote(g,acts,method,how,meta,macros)
    def candidates(self,*,token,limit=8,max_expand=256):
        """Reachable paid anchors. This menu is finite, separate from exact goal search."""
        if not self._live(token):return _stale(token)
        need(capok(limit) and limit<=64 and capok(max_expand),'candidate budget')
        layer=self.layer;layer.reasons.clear();layer.examples.clear();layer.needed.clear()
        page=self.p
        opt=self.options(token=token)
        if not opt['ok']:return opt
        rows=[z for z in opt['records'] if z['ok']]
        heap=[];prev={};best={};settled=[];edges=macros=0
        if layer.root_pass['ok'] and limit:
            for u,commands,fee in entry(layer):
                heappush(heap,(fee,u));prev[u]=None,commands;best[u]=fee
        while heap and len(settled)<max_expand:
            price,u=heappop(heap)
            if best[u]!=price:continue
            settled.append((price,u))
            for v,w,fee,z in layer.outgoing(u,set(),True):
                edges+=1;macros+=len(w)>1
                to=(*v,z or u[3]);new=price+fee
                if new<best.get(to,10**20):
                    best[to]=new;prev[to]=u,w;heappush(heap,(new,to))
        seen={tuple(x['end']) for x in rows};extra=[]
        # No scoring of future views. Keep distinct physical directions and a range of depths.
        buckets={}
        for price,u in settled:
            if price==0:continue
            v=layer.state(u)
            if v in seen:continue
            x,y,h,g=u;i,j=layer.zero
            bins=(1 if x>i else -1 if x<i else 0,1 if y>j else -1 if y<j else 0,g)
            old=buckets.get(bins)
            if old is None or old[0]<price:buckets[bins]=(price,u)
        ordered=sorted(buckets.values(),reverse=True)+settled
        for price,u in ordered:
            if not price or len(extra)>=limit:continue
            v=layer.state(u)
            if v in seen:continue
            acts,path=unpack(u,prev)
            out=self._quote(v,acts,'v1','reachable',dict(label_ns=price),path)
            seen.add(v)
            if out['ok']:extra.append(out)
        if not self._live(token):return _stale(token)
        rows=(rows+extra)[:limit]
        return dict(ok=True,token=token,records=rows,local_denials=[z for z in opt['records'] if not z['ok']],
            search=dict(settled=len(settled),edges=edges,macro=macros,budget=bool(heap),
                        feedback=_diag(layer)),issued=False,authorized=False)
    def review(self,quote,*,token):
        if not self._live(token):return _stale(token)
        if not isinstance(quote,dict) or not quote.get('ok') or quote.get('token')!=token:
            return _bad('invalid_receipt')
        try:
            start=self.p.root;g=tuple(quote['goal'])
            need(quote['now_ns']==self.now and tuple(quote['start'])==start and pose(g,True),'start/goal')
            need(quote['issued'] is False and quote['authorized'] is False,'flags')
            acts=tuple((v['ds_m'],v['dyaw_rad']) for v in quote['primitives'])
            proof=play(self.p,self.now,start,acts,detail=True)
            need(proof['ok'] and hits(proof['end'],g),'recheck')
            need(_id(token,start,g,acts,proof['cost_ns'])==quote['id'],'altered id')
            need(tuple(quote['end'])==proof['end'] and quote['cost_ns']==proof['cost_ns'] and
                 quote['end_ns']==self.now+proof['cost_ns'] and
                 quote['word']==''.join(v['cmd'] for v in proof['primitives']),'changed control')
            for a,b in zip(quote['primitives'],proof['primitives']):
                need(all(a[k]==b[k] for k in ('cmd','dt_ns','start_ns','end_ns','ds_m','dyaw_rad'))
                     and tuple(a['start'])==b['start'] and tuple(a['end'])==b['end'],'different trace')
        except (KeyError,TypeError,ValueError,OverflowError):return _bad('invalid_receipt',token=token)
        if not self._live(token):return _stale(token)
        return dict(ok=True,token=token,proof=proof,issued=False,authorized=False)
    def packet(self,quote,*,token):
        audit=self.review(quote,token=token)
        if not audit['ok']:return audit
        items=audit['proof']['primitives']
        if not items:return _bad('already_there',token=token)
        parts,tail=_parts(items);s=self.p.root;before=0;data=[]
        total=[0.,0.];dist=0.
        for until,d,a in parts:
            gap=until-before
            if gap<=0:return _bad('timing')
            values=(d,a);actual=[]
            for j,limit in enumerate((1.,pi/2)):
                z=total[j]+values[j];actual.append(z-total[j]);total[j]=z
                if max(abs(actual[j]),abs(values[j]))*1e9/limit>gap+.500001:return _bad('rate')
            if d or a:
                # Re-audit both requested increments and the cumulative-wire interpretation.
                for pair in ((d,a),tuple(actual)):
                    bad,margin,req=self._piece(s,pair)
                    if bad:return _bad('packet_guard',token=token,detail=bad,requested=req)
                dist+=abs(d);s=advance(s,tuple(actual))
            data.append((until,d,a));before=until
        if not self._live(token):return _stale(token)
        return dict(ok=True,token=token,id=quote['id'],parts=data,start=self.p.root,end=s,travel_m=dist,
            start_ns=self.now,end_ns=self.now+TICK,tail_hold_ns=tail,irrevocable_ns=TICK,
            issued=False,authorized=False)
    def _piece(self,s,cmd):
        from .motion import geometry,evaluate
        b,k=geometry(self.p.origin,s,cmd)
        return evaluate(self.p,self.now,b,k)

