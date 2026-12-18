"""Read-only T70 material and delivered pages. No scoring, ingestion or publication."""
from .source82 import Delivered,integer,scalar
from .motion import T,need,geometry,tile,advance,S,play,angle,pose
from .graph import initial,seeds
from collections.abc import Mapping
from collections import deque
from .evidence import root_box,local,diagnostic

def _current(p,tok,now):
    from research.terrain.s02.t70.native70 import check_current
    try:
        ok=check_current(p,token=tok,now_ns=now)
        return ok is not False and p['token']==tok and p['end_ns']==now
    except (ValueError,TypeError,KeyError,RuntimeError):return False

def _extract(p,token,now,*,material):
    need(isinstance(p,Mapping) and type(token) is str and token==p['token'] and integer(now)
         and now==p['end_ns'] and p['reference']=='front' and p['frame_id']=='map'
         and p['cell']==S and tuple(p['origin'])==(0.,0.),'T70 frame, origin or clock')
    need(_current(p,token,now),'retired T70 page')
    if not material:
        need(p['map_token']==token and p['material_token']!=token and p['ready_ns']<=now
             and p['published_mono_ns'] is not None,'not a delivered page')
    low=tuple(int(z) for z in p['low'])
    def points(name):
        a=p[name]
        need(tuple(a.shape)==(241,241) and a.dtype.kind=='b' and not a.flags.writeable,'immutable boolean layer '+name)
        r,c=a.nonzero()
        return frozenset((low[0]+int(i),low[1]+int(j)) for j,i in zip(r,c))
    def score(key,t):
        if material:return 'unscored',None
        from research.terrain.s02.t70.native70 import query
        row=query(p,key,token=token,now_ns=t)
        reason=row['status']
        if reason in ('input_pass','input_low'):
            x,y,k,z=key
            val=float(p['scores'][y-low[1],x-low[0],k])
            need(p['ht_delivery_ns'] is not None and p['ht_delivery_ns']<=t,'score not delivered')
            return ('pass' if reason=='input_pass' else 'low'),val
        return reason,None
    return Delivered(token=token,parent=p['parent'],run_id=p['run_id'],scene=p['scene'],
        frame_id=p['frame_id'],rig=p['rig_id'],root=tuple(p['root']),end_ns=p['end_ns'],
        ready_ns=p['material_ready_ns'] if material else p['ready_ns'],origin=tuple(p['origin']),
        bounds=(*low,low[0]+240,low[1]+240),direct=points('direct'),veto=points('veto'),
        context=points('context'),visited=points('visited'),lookup=score,
        active=lambda:_current(p,token,now),kind='T70',
        unvisited=points('unvisited') if 'unvisited' in p else None)

def delivered(p,now):
    return _extract(p,p['token'],now,material=False)

def request_local(d,*,token,now_ns,steps=3):
    """Breadth-first physical preflight. Unrevealed keys are requests, NEVER permissions."""
    need(d.valid(token,now_ns) and now_ns==d.end_ns and type(steps) is int and 1<=steps<=8,'request scope')
    q=deque([(d.root,0)]);seen=set();keys={};denials=[];examined=0
    initial_support=play(d,now_ns,d.root,())
    while q and initial_support['ok']:
        p,depth=q.popleft()
        # A deduplication collision only limits requests. No aliased state passes the motion guard.
        sig=(round(p[0],10),round(p[1],10),round(angle(p[2]),10))
        if sig in seen or depth>=steps:continue
        seen.add(sig)
        for c,cmd in initial(p):
            examined+=1
            body,reads=geometry(d.origin,p,cmd)
            err=next(((d.supply(x),x) for x in sorted(body) if d.supply(x)!='pass'),None)
            if not err:
                for x,y,k,z in sorted(reads):
                    u=(x-T.OFF[k][0],y-T.OFF[k][1])
                    if d.supply(u)!='pass':err=('centre_unknown',u);break
                    if d.supply((x,y))!='pass':err=('front_'+d.supply((x,y)),(x,y));break
                    if (x,y) not in d.context:err=('context',(x,y));break
            if err:
                if len(denials)<12:denials.append(dict(pose=p,cmd=c,detail=err))
                continue
            for key in sorted(reads):keys[key]=None
            q.append((advance(p,cmd),depth+1))
    need(d.valid(token,now_ns),'retired material')
    why='root_'+initial_support['reason'] if not initial_support['ok'] else ('requested' if keys else 'no_supported_step')
    return dict(token=token,start=d.root,now_ns=now_ns,steps=steps,keys=list(keys),
        windows=list(dict.fromkeys(a[:2] for a in keys)),attempted=examined,denials=denials,
        reason=why,stop=initial_support,root_box=root_box(d),local=local(d),diagnostic=diagnostic(d,keys),issued=False,authorized=False)

def requests(material,*,token,now_ns,steps=3):
    return request_local(_extract(material,token,now_ns,material=True),token=token,now_ns=now_ns,steps=steps)

