"""BS1 native physical checks. No file, logger, process, driver or grant on import."""
import hashlib
import json
import math

from research.sim.s02.p56 import port56 as w

T, LIMIT = w.T, 30_000_000_000
ROOT = (0.,0.,0.)
PROFILE = '00dc38c5c963f14606a64afd436822d97adac7065105d8cfd89ea34bf98d7e63'
PRIOR = '26aaf4d114b4a7de8fd9440fc2aa5c3a48fd54f255e0e017966d82a6dd2fe9b8'
CONTRACT = 'dbbae47f19580b2ec902285020f03c1ca5a87b65dd9e5db81f239b1566f45c63'


def require(ok, reason):
    if not ok:
        raise ValueError('P69/'+reason)


def blob(x):
    return json.dumps(x,sort_keys=True,ensure_ascii=True,allow_nan=False,
                      separators=(',',':')).encode('ascii')


def same(x,y,reason):
    require(blob(x)==blob(y), reason)


def fields(x,**check):
    for k,v in check.items():
        same(x[k],v,k)


def name(s):
    require(type(s) is str and s.strip(), 'name')
    return s


def pin(x):
    require(len(name(x))==64 and x!='0'*64 and all(c in '0123456789abcdef' for c in x),'digest')
    return x


def chain(*times):
    require(all(type(t) is int and t>0 for t in times) and
            all(a<=b for a,b in zip(times,times[1:])), 'monotonic clock')


def initial(run):
    return w.digest(['P56v1',name(run),'indoor',w.RIG,w.RIG_CONFIG,w.MESH,w.Z,ROOT])


def physical_delta(actual,reference):
    require(len(actual)==len(reference)==4 and
            all(type(x) is int and x in (-1,0,1) for x in (actual[3],reference[3])) and
            all(type(x) in (float,int) and math.isfinite(x)
                for x in (*actual[:3],*reference[:3])), 'pose')
    dx,dy=actual[0]-reference[0],actual[1]-reference[1]
    dh=math.remainder(actual[2]-reference[2],math.tau)
    return dict(dx=dx,dy=dy,dyaw=dh,metres=math.hypot(dx,dy),
                same_gear=actual[3]==reference[3],same_literal=blob(actual)==blob(reference),
                physical=max(abs(dx),abs(dy),abs(dh))<2.e-7 and actual[3]==reference[3])


def clocks(*, order, mark, publication, callback, last, rx, received, wall_now, prior_callback):
    chain(order['checked_mono_ns'],mark['checked'],publication,callback,last,rx,received,wall_now)
    limit=order['before_mono_ns']
    chain(limit)
    require(publication<limit and publication<received and wall_now<callback+LIMIT,'payment window')
    if order['index']:
        chain(prior_callback,order['checked_mono_ns'])
        require(limit<=prior_callback+LIMIT,'renewed time limit')
    else:
        require(prior_callback is None,'prior callback at startup')


def inspect_frame(*, link, current, remote, frame, receipt, order, previous, wall_now):
    """Read only inside the original active callback. Does not commit or invoke sensors."""
    f,n=frame,link.native
    i=order['index']
    require(type(i) is int and 0<=i<=2 and type(f) is w.Frame56 and
            type(link) is w.Link56 and current.active[0] is f and
            current.profile==PROFILE and current.available(f.end_ns) is True and
            not (link.failed or n.closed or n.failed) and
            link.i==n.index==i+1 and remote is n.remote and
            remote.link is link and remote.n==i and remote.state=='issued','live capability')
    same(current.active[1],receipt,'different receipt')
    prior = previous['stream'] if i else initial(link.run_id)
    parent= previous['token'] if i else None
    body = previous['physical'] if i else (*ROOT,0)
    same([f.start_pose,f.start_gear],[body[:3],body[3]],'physical start')
    raw=order['parts']
    eff=w.wire_parts(raw)
    require(all(type(v) is float for _,d,a in raw for v in (d,a)), 'wire literal')
    if not i:
        same(raw,w.REST,'stationary first scan')
        require(order['permit_sha256'] is None,'startup permit')
    else:
        pin(order['permit_sha256'])
        require(any(d or a for _,d,a in eff),'idle fallback')
    command=w.digest([prior,link.run_id,i,raw])
    fields(order,run_id=link.run_id,source_kind='native_live',source_parent=prior,
           parent=parent,issued=False,authorized=False,command_sha256=command)
    same([n.parent,n.permit,n.deadline,remote.permit,remote.raw,remote.nonce],
         [prior,order['permit_sha256'],order['before_mono_ns'],order['permit_sha256'],raw,
          w.digest([link.run_id,prior,i,raw,order['permit_sha256']])],'physical reservation')
    fields(f.metadata(),i=i,start_ns=i*T,end_ns=(i+1)*T,scene='indoor',frame_id='map',
           run_id=link.run_id,z=w.Z,rig_id=w.RIG,rig_config_sha256=w.RIG_CONFIG,
           parts=raw,effective=eff,parent_sha256=prior,command_sha256=command)
    same([n.model,link.last,link.gear],[f.entity_pose,f.entity_pose,f.gear],'entity readback')
    expected,gear=w._end(f.start_pose,f.start_gear,eff)
    body=(*f.entity_pose,f.gear)
    root=(*f.end_pose,f.gear)
    checks=dict(body_to_odo=physical_delta(body,root),
                body_to_integral=physical_delta(body,(*expected,gear)),
                odo_to_integral=physical_delta(root,(*expected,gear)))
    require(all(r['physical'] for r in checks.values()),'physical tolerance')
    view=n.raw_view(i)
    require(view.readonly and not f.points.flags.writeable and f.points.flags.c_contiguous
            and 0<len(f.points)<=48845 and view.nbytes==f.points.nbytes==40*len(f.points)
            and hashlib.sha256(view).hexdigest()==f.cloud_sha256
            ==hashlib.sha256(memoryview(f.points)).hexdigest(),'original cloud')
    stream=w.digest([prior,link.run_id,i,command,f.cloud_sha256,f.start_pose,
                     f.end_pose,f.entity_pose,f.start_gear,f.gear])
    require(stream==link.parent==n.note['stream']==f.stream_sha256 and
            pin(n.mac)==n.ch.prev.hex(),'stream or MAC')
    fields(n.mark,side='dispatch',slot=i)
    pub,cb=n.note['published_ns'],n.note['callback_ns']
    clocks(order=order,mark=n.mark,publication=pub,callback=cb,last=n.last,rx=n.rx,
           received=f.received_mono_ns,wall_now=wall_now,
           prior_callback=previous['callback_ns'] if i else None)
    keys='i run_id start_ns end_ns parent_sha256 stream_sha256 command_sha256 cloud_sha256 start_gear gear'
    src={k:getattr(f,k) for k in keys.split()}
    src.update(source_kind='native_live',published_ns=pub,callback_ns=cb,rx_ns=n.rx)
    cert=w.digest(['G3-receipt',PROFILE,n.mac,src])
    same(receipt,dict(src,source_receipt_sha256=cert),'source receipt')
    return dict(i=i,stream=stream,command=command,wire=w.digest(raw),observation=f.cloud_sha256,
                source_receipt_sha256=cert,submitted=pub,callback_ns=cb,last_ns=n.last,rx_ns=n.rx,
                received=f.received_mono_ns,physical=body,arrived=root,delta=checks,mac=n.mac,
                dispatch=n.mark,raw_count=len(f.points),effective=eff)
