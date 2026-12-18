"""C73 G3/O3 read-only navigation. All terminal, stale or unpaid paths fail closed."""
from collections.abc import Mapping
from ..n82.nav82 import _bad,_stale
from .access import Page,closure,need,TICK,HORIZON
from .chain import Chain,packet_digest
from .requests84 import requests,gather,verify_set,explain
from .motion import play
from .engine import Engine
from .audit import register,reconsider,diff,audit_packet,snapshot,audit_edges

class Navigator:
    def __init__(self,*,run_id,source_kind,center,owner):
        self._chain=Chain(run_id,source_kind,center,owner)
        self._failed=False;self._page=None;self._engine=None
        self._archive={};self._retired={};self._versions=set();self._veto=frozenset();self._risk=frozenset()

    def _active(self,tok,*,terminal=False):
        d=self._page
        return (not self._failed and d is not None and (terminal or d.i<2)
                and tok==d.token and d.valid(tok,d.end_ns))

    def request_material(self,m,*,token,now_ns,steps=3):
        need(not self._failed,'closed navigation session')
        self._failed=True
        c=self._chain
        c.inspect(m,'material',token,now_ns,m['incoming'])
        need(c.next<2 and c.pending is None,'no terminal or repeated requests')
        d=Page(m,c.owner,c.center,'material')
        closure(self._veto,self._risk,d.veto,d.risk)
        need(d.risk==self._risk and d.veto-self._veto==m['new_veto_world'],'prior risk or veto mismatch')
        out=gather(d,steps=steps)
        need(d.valid(token,now_ns),'request expired')
        c.pending=(token,d.root,m['stream'],out['keys'])
        self._failed=False
        return out

    def update(self,p,*,now_ns,gear):
        need(not self._failed,'closed navigation session')
        self._failed=True
        c=self._chain
        need(isinstance(p,Mapping),'signed original page')
        c.inspect(p,'published',p.get('token'),now_ns,gear)
        d=Page(p,c.owner,c.center,'published')
        closure(self._veto,self._risk,d.veto,d.risk)
        need(d.veto-self._veto==p['new_veto_world'] and d.risk-self._risk==p['new_risk_keys'],
             'unaccounted latch changes')
        # Reconstruct the same support-only requests if the caller used the module function.
        keys=() if d.i==2 else c.pending[3] if c.pending else gather(d)['keys']
        count=verify_set(p['requested_keys'],keys,d.scorable,d.evaluated)
        need(frozenset(keys)==p['request_set'],'key set mismatch')
        # Publish must latch all eight directions, both gates, including non-requested heads.
        paid=set()
        for x,y in d.evaluated:
            for k,value in enumerate(d._score[y-d.low[1],x-d.low[0]]):
                score=float(value)
                need(0<=score<=1,'invalid real score')
                for gate in (50,65):
                    if score<gate/100:paid.add((x,y,k,gate))
        need(self._risk|paid==d.risk,'missing low or extra denial')
        old=self._page
        # Full retirement is unconditional, including when the new crop happens to match.
        if self._engine is not None:self._retired[old.token]=snapshot(self._engine.layer)
        self._engine=Engine(d) if d.i<2 else None
        self._page=d;self._veto=d.veto;self._risk=d.risk
        stop=play(d,now_ns,d.root,(),detail=True)
        need(stop['ok']==d.box['supported'] and d.valid(d.token,now_ns),'stop disagreement or stale')
        info=dict(ok=True,token=d.token,parent=d.parent,root=d.root,gear=gear,epoch_ns=now_ns,
                  source_kind=d.kind,source=d.kind,mode=c.mode,run_id=c.run,scene=d.scene,frame_id=d.frame_id,
                  center=c.center,source_ns=p['source_ns'],version=p['version'],i=d.i,
                  hit_sha256=d.hit_sha256,
                  retired_cached_edges=0 if old is None else len(self._retired[old.token][-1]),
                  root_box=d.box,root_box_direct=d.direct_box,stop=stop,
                  can_decide=d.i<2 and stop['ok'],terminal=d.i==2,remaining_ns=HORIZON-now_ns,
                  retired_previous=old is not None,retired_token=c.prev,cache_inherited=False,
                  new_veto_world=sorted(p['new_veto_world']),new_risk_keys=sorted(p['new_risk_keys']),
                  requested_count=count,scored_windows=len(d.evaluated),issued=False,authorized=False)
        if self._engine:
            info.update(phase_m=self._engine.layer.ph,chart_zero=self._engine.layer.zero)
        c.commit(p)
        self._versions.add(d.token);self._failed=False
        return info

    def _dispatch(self,name,token,*args,**kwargs):
        if not self._active(token):return _stale(token)
        self._failed=True
        out=getattr(self._engine,name)(*args,token=token,**kwargs)
        if out.get('ok'):
            for q in out.get('records',()):register(q,self._archive)
            register(out,self._archive)
        if not self._page.valid(token,self._page.end_ns):return _stale(token)
        self._failed=False
        return out
    def options(self,*,token):
        return self._dispatch('options',token)
    def candidates(self,*,token,limit=8,max_expand=256):
        return self._dispatch('candidates',token,limit=limit,max_expand=max_expand)
    def query(self,goal,*,token,method='v1',max_expand=12000):
        return self._dispatch('query',token,goal,method=method,max_expand=max_expand)
    def review(self,quote,*,token):
        if not self._active(token):return _stale(token)
        if not isinstance(quote,dict) or type(quote.get('id')) is not str or (token,quote['id']) not in self._archive:
            return _bad('not_a_current_offer',token=token)
        return self._dispatch('review',token,quote)
    def packet(self,quote,*,token):
        if not self._active(token):return _stale(token)
        if not isinstance(quote,dict) or type(quote.get('id')) is not str or (token,quote['id']) not in self._archive:
            return _bad('not_a_current_offer',token=token)
        base=self._dispatch('packet',token,quote)
        if not base['ok']:return base
        self._failed=True
        d=self._page;out=audit_packet(d,base,quote)
        if not d.valid(token,d.end_ns):return _stale(token)
        if out['ok']:
            c=self._chain;parts=tuple(out['parts'])
            digest=packet_digest(c.stream,c.run,c.next,parts)
            c.offered[digest]=parts
            out['command_sha256']=digest
        self._failed=False
        return out
    def explain(self,*,token):
        if not self._active(token):return _stale(token)
        self._failed=True
        out=explain(self._page)
        if not self._page.valid(token,self._page.end_ns):return _stale(token)
        self._failed=False
        return out
    def recheck(self,old_quote,*,token):
        if not self._active(token,terminal=True):return _stale(token)
        if not isinstance(old_quote,dict):return _bad('unknown_quote',token=token)
        key=old_quote.get('token'),old_quote.get('id')
        if (not all(type(x) is str for x in key) or key[0]==token or key not in self._archive):
            return _bad('unregistered_or_current',token=token)
        # Only the original immutable registration is used. No caller-provided controls.
        self._failed=True
        out=reconsider(self._page,self._archive[key])
        if not self._page.valid(token,self._page.end_ns):return _stale(token)
        self._failed=False
        return dict(out,ok=True,token=token,old_token=key[0],id=key[1])
    def compare_retirement(self,*,token,previous_token,proposed):
        """Hypothetical retained booleans vs every registered quote on a past page."""
        if not self._active(token,terminal=True):return _stale(token)
        need(previous_token in self._versions and previous_token!=token,'previous page only')
        known={uid:row for (ver,uid),row in self._archive.items() if ver==previous_token}
        self._failed=True
        now={uid:reconsider(self._page,row)['admitted'] for uid,row in known.items()}
        report=diff(now,proposed)
        if not self._page.valid(token,self._page.end_ns):return _stale(token)
        self._failed=False
        return dict(report,ok=True,token=token,previous_token=previous_token,
                    scope='registered world motions only',admitted=now,terminal_audit=self._page.i==2)
    def compare_edges(self,*,token,previous_token,start=0,limit=64,proposed=None):
        if not self._active(token,terminal=True):return _stale(token)
        need(previous_token in self._retired,'retired chart required')
        self._failed=True
        out=audit_edges(self._page,self._retired[previous_token],start,limit,proposed)
        if not self._page.valid(token,self._page.end_ns):return _stale(token)
        self._failed=False
        return dict(out,ok=True,token=token,previous_token=previous_token)

