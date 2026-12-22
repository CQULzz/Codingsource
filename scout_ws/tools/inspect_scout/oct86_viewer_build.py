"""Offline October evidence viewer. Decode only sealed measurements and saved replies.
Never query a planner or run inference. Arrays use x-fast, descending y display order.
"""
from collections import Counter
from pathlib import Path
from hashlib import sha256
from base64 import b64encode,b64decode
from math import dist,fsum
import sys,json,zlib,os
import numpy as np
from oct86_run import (ROOT,REF,WS,OUT,read,read_wire,digest,HASHES,grid,expand,
                      require,aligned,GOAL,KEYS,FLAGS)
from oct86_reselect_run import Fields

HERE=Path(__file__).resolve().parent
NAME='oct86_viewer'
HTML=OUT/(NAME+'.html')
AUDIT=OUT/(NAME+'_audit.json')
DATA=OUT/'oct86_layers'
NAV=WS/'evidence/navigation/ingress_reselect01'
PAIR=WS/'evidence/navigation/auto_reselect01/paired01.jsonl'
CACHE=OUT/'.oct86-viewer-stage'
INLINE=range(19,25)
N=358
C=241**2
def js(a):
    return json.dumps(a,ensure_ascii=False,separators=(',',':'),allow_nan=False).replace('<','\\u003c')
def atomic(p,b):
    if isinstance(b,str):b=b.encode()
    if p.exists() and digest(p)==sha256(b).hexdigest():return
    q=p.with_suffix(p.suffix+'.partial');q.write_bytes(b);os.replace(q,p)
def pack(raw):
    b=b64encode(zlib.compress(raw,3)).decode()
    require(zlib.decompress(b64decode(b))==raw,'lossless deflate')
    return b
def crc(q):return f'{zlib.crc32(q):08x}'
def geometry(man):
    root=Path(man['installed_runtime']['scout_navigation']['root'])
    for k in ('motion.py','lattice.py','terrain.py','storage.py'):
        f='src/scout_navigation/scout_navigation/'+k
        require(man['source_sha256'][f]==digest(root/k),'frozen geometry '+k)
    sys.path.insert(0,str(root.parent))
    from scout_navigation import motion
    sys.path.pop(0)
    require(Path(motion.__file__).resolve()==(root/'motion.py').resolve(),'wrong geometry')
    return motion
def raw_layers(ht,f,sl,driven):
    # ph and me are identical, so the one byte is six original flags plus three derived flags.
    require(np.array_equal(ht['ph'],ht['me']),'ph == me')
    bits=[ht[k] for k in ('me','v','ob','hard','fresh')]+[f.hard[sl],f.veto[sl],driven[sl]]
    flags=sum(mask.astype('u1')<<i for i,mask in enumerate(bits)).T[::-1].copy().ravel()
    valid=(flags&7)==3
    require(all(np.array_equal((flags>>i&1).reshape(241,241)[::-1].T,a) for i,a in enumerate(bits)),'bits XY')
    # Missing scores stay missing. Preserve all h including NaN payloads, and every finite score bit.
    maps=[ht[k].T[::-1].copy().ravel() for k in ['h']+KEYS[7:]]
    require(not np.isinf(maps[0]).any() and all(np.array_equal(np.isfinite(z),valid)
        and np.isnan(z[~valid]).all() and (z[valid]>=0).all() and (z[valid]<=1).all() for z in maps[1:]),'score mask')
    data=np.concatenate([maps[0]]+[z[valid] for z in maps[1:]]).astype('<f4',copy=False)
    raw=data.view('u1').reshape(-1,4).T.copy().tobytes()
    encoded=pack(raw)
    copy=np.frombuffer(zlib.decompress(b64decode(encoded)),dtype='u1').reshape(4,-1).T.copy().ravel().view('<f4')
    sc=copy[C:].reshape(8,-1)
    require(copy[:C].tobytes()==maps[0].tobytes() and all(sc[i].tobytes()==maps[i+1][valid].tobytes()
        for i in range(8)),'float32 round trip')
    return dict(mask=pack(flags.tobytes()),mc=crc(flags),dc=crc(raw),n=int(valid.sum()),
        nh=int(np.isfinite(maps[0]).sum()),lo=float(np.nanmin(maps[0])),hi=float(np.nanmax(maps[0]))),encoded
def make_plan(r,path,hubs):
    return dict(state=r['status'],why=r['why'],goal=r['target'],word=r['word'],path=path,hubs=hubs,
        changes=r['changes'],prefix=r['ingress'])
def main():
    seal=read(ROOT/'sealed.json');man=read(ROOT/'manifest.json');device=read(ROOT/'device.json')
    inp=read(WS/man['inputs']);ind=read(ROOT/'frames.jsonl');clocks=read(ROOT/'timings.jsonl')
    receipts=read(ROOT/'receipts.json');summary=read(ROOT/'summary.json')
    require(digest(ROOT/'sealed.json')=='1c06bd8b42f1e7ac20c89155ad5744cbe6a084df98b3f029672e5a7f4425602d'
        and all(digest(ROOT/k)==h for k,h in seal['sha256'].items()) and digest(WS/man['inputs'])==man['input_sha256']
        and man['profile']['sync_nav'] and not man['profile']['sim_prior'] and not man['control']
        and seal['lock_version']==20 and seal['locked_goal']==GOAL and summary['same_stamp_ack']==N,'original seal')
    reports={}
    for msg in read(ROOT/'replay.jsonl'):
        q=msg.get('result',msg)
        if 'stamp_ns' in q:reports.setdefault(q['stamp_ns'],{})[msg['topic']]=q
    callback=read(NAV/'october01.jsonl');report=read(NAV/'october01.json');paired=read(PAIR)
    check=read(REF/'frozen_v2/frames.jsonl')
    require(digest(NAV/'october01.jsonl')==report['source']=='332c33d13bac5546cc05e85ce70070d879d77e41aeb566f9bebb307dc72091bb'
        and callback[-1]==dict(kind='summary',n=N,complete=True) and callback[0]['limit']==0
        and paired[0]['archive']==digest(ROOT/'sealed.json') and paired[0]['index']==digest(ROOT/'frames.jsonl')
        and paired[0]['reference']==digest(REF/'frozen_v2/frames.jsonl')==digest(REF/'engine_v2/frames.jsonl')
        and paired[-1]['checked']==N and len(check)==N,'callback, paired, frozen')
    m=geometry(man);fields=Fields(m);seen=np.zeros_like(fields.direct);drive=seen.copy()
    old=None;prev=None;prior=None;was_full=False;frames=[];audit=[];chunks={};inline={};last_ns=None
    counts=Counter();events=Counter();states=Counter();alt=Counter();distance=0.
    DATA.mkdir(exist_ok=True)
    for v,(idx,clock,head,source,rec,pair,ref) in enumerate(zip(ind,clocks,inp['cloud_headers'],inp['paired'],
            callback[1:-1],paired[1:-1],check,strict=True),1):
        ns=idx['ns'];report0=reports[ns];folder=ROOT/'frames'/f'{v:04}';raw={}
        require(v==idx['frame']==source['index']==clock['frame']==pair['frame']==ref['frame']==rec['frame']
            and ns==source['ns']==head[0]==clock['ns']==pair['ns']==ref['ns']==rec['ns']
            and source['bracket'][0]<=ns<=source['bracket'][1] and (not last_ns or ns>last_ns)
            and rec['source']==idx['sha256'] and sorted(idx['sha256'])==man['raw_topics'],'source identity')
        last_ns=ns
        for k,h in idx['sha256'].items():
            raw[k]=(folder/(k+'.cdr')).read_bytes()
            require(sha256(raw[k]).hexdigest()==h,'original '+k)
        counts['ht_bytes']+=len(raw['ht'])
        ht,c=grid(raw['ht'],ns,report0['ht']);fields.set_grid(ht,c)
        def take(key,kind=None):return read_wire(raw[key],kind or key,ns)[0]
        od=take('odom');pose=[*od['xyz'][:2],od['yaw']];r=take('navigation_status');act=take('actions')
        path,glob=([[x,y,a] for x,y,_,a in take(k,'path')] for k in ('path','global_path'))
        require(r==report0['navigation_status'] and v==r['version'] and ns==r['stamp_ns']==r['plan_ns']==r['map_ns']
            and dist(od['xyz'],source['base_xyz'])<1e-7 and aligned(pose,r['measured_pose']) and aligned(pose,rec['pose'])
            and r['measured_pose']==ref['pose']==rec['pose'] and act=={k:r[k] for k in ('stamp_ns','plan_ns','version','ok','word')}
            and not r['prior_cells'] and not r['prior_checks'] and r['execution']=='idle' and
            r['ok']==bool(path)==bool(glob)==bool(r['word'])==(20<=v<=22) and len(path)==r['path_poses']
            and r['status']==idx['state']==pair['baseline']==ref['recorded']['status']
            and r['target']==pair['baseline_target']==ref['recorded']['target'] and (v<20 or r['target']==GOAL)
            and r['word']==ref['recorded']['word'],'wire')
        ack={}
        for k,h in receipts.items():
            fi=ROOT/k/f'{v:04}.json';item=json.loads(fi.read_bytes())
            require(digest(fi)==h[v-1] and item['frame']==v and item['ns']==ns,'receipt')
            ack[k]=item
        pr=ack['producer'];co=ack['consumer'];ms=clock['ms']
        require(pr['status_sha256']==idx['status_sha256']==sha256(json.dumps(r,sort_keys=True,separators=(',',':')).encode()).hexdigest()
            and pr['input_sha256']==source['payload_sha256'] and co['consumed']==idx['consumed']
            and co['status']==r['status'] and co['word']==r['word'] and co['authorized']==r['ok']
            and pr['release_ns']<co['paired_ns']<=co['decision_ns']<pr['ack_ns']<=idx['archived_ns']<=ack['released']['ready_ns']
            and abs((pr['ack_ns']-pr['release_ns'])/1e6-ms['release_to_ack'])<1e-6,'ack')
        if prev:distance+=dist(prev[:2],pose[:2])
        x,y=fields.pos(c);sl=np.s_[x-120:x+121,y-120:y+121];seen[sl]|=ht['me']
        sweep=m.measured_sweep(prev,pose);ix,iy=zip(*(fields.pos(q) for q in sweep))
        drive[ix,iy]=True;prev=pose
        require(int(seen.sum())==r['measured_cells'] and int(fields.direct.sum())==r['direct']
            and int((fields.direct&~drive).sum())==r['untraversed_cells'] and int(fields.veto.sum())==r['veto'],
            f'v{v} global coverage and observed body')
        data,payload=raw_layers(ht,fields,sl,drive)
        if v in INLINE:inline[v]=payload
        else:
            file=DATA/f'v{v:04}.js'
            atomic(file,f'octoberLayer({v},"{payload}");\n')
            chunks[file.name]=dict(bytes=file.stat().st_size,sha256=digest(file))
        a=rec['arms']['baseline'];p=a['plan'];q=ref['selected'];e=a['event'];event=e['event']
        path1=p['path'] if p else [];hubs=p['hubs'] if p else []
        require(e==pair['event'] and e['enabled'] and prior==e['old_goal']==ref['prior_target']
            and e['new_goal']==a['target']==q['target'] and a['status']==q['status']==pair['state']
            and a['why']==q['why'] and a['ok']==q['ok']==pair['ok']==bool(p)==bool(hubs)==bool(path1)
            and a['word']==q['word']==pair['word'] and path1==q['path'] and len(path1)==pair['poses']
            and a['changes']==pair['changes'] and len(hubs)==q['global_poses'],'installed candidate')
        before=fields.stop(prior);after=fields.stop(a['target'])
        trigger=bool(prior and was_full and not before['full'])
        require(before==ref['prior_target_current_stop'] and trigger==ref['trigger']==(event in ('reselected','released'))
            and (not trigger or (e['missing_cells']==before['missing'] and list(e['first_missing']) in before['missing_cells']
            and e['old_status']==ref['old_plan']['status'])),'real support change')
        previous,_=fields.evaluate(old)
        require(previous==ref['old_geometry_now'],'old local route rechecked on this page')
        if previous:
            counts['old_checked']+=1;counts['old_invalid']+=int(not previous['valid'])
        old=None;gates=[];a0=make_plan(r,path,glob);a1=make_plan(a,path1,hubs)
        if p:
            require(p['word']==a['word'] and p['body']==q['measured_cells'] and p['readers']==q['scored_readers']
                and len(a['word'])+1==len(path1) and aligned(path1[0],pose) and aligned(path1[-1],a['target'])
                and aligned(hubs[-1],a['target']) and after['full'],'valid route')
            old=expand(m,dict(a,swept_support_cells=p['body'],directional_gates=p['readers']),path1)
            current,reads=fields.evaluate(old);gates=[list(g) for g in sorted(old[1])]
            require(current['valid'] and current['required']==p['support'] and
                abs(min(z['score']-z['threshold'] for z in reads)-p['margin'])<1.e-7,'route support')
            a1.update(meters=p['meters'],reverse=p['reverse_m'],methods=p['methods'],sweep=p['body'])
        if path:
            require(len(path1)==len(path) and len(glob)==len(hubs) and r['word']==a['word']
                and all(aligned(t,u) for t,u in zip(path+glob,path1+hubs,strict=True)),'matching locks')
        if v==23:require(r['why']==['obstacle',[27,-73]] and not any(r['stats'].values()) and
            before['supported']==512 and e['new_goal']==[.96,-1.92,1.1071487177940904],'v23 split')
        if v==24:require(previous['missing']==[[9,-52],[11,-68]] and before['full'] and
            a['status']=='hybrid_budget' and event=='held','v24 split')
        a0.update(meters=r['path_m'],stats=r['stats'])
        a1.update(event=e,withdrawn=[z for z in a['feedback'] if z['status']=='withdrawn'],clock=a['clock']['callback_wall'])
        require(len(a1['withdrawn'])==a['changes'].get('withdrawn',0),'edge feedback')
        prior=a['target'];was_full=bool(after and after['full'])
        events[event]+=1;states[r['status']]+=1;alt[a['status']]+=1
        frame=dict(v=v,ns=str(ns),t=(ns-man['first_ns'])/1e9,pose=pose,z=od['xyz'][2],c=c,km=distance,
            original=a0,auto=a1,old=previous,stop=before,reads=gates,ack=ms['release_to_ack'],
            untraversed=r['untraversed_cells'],measured=r['measured_cells'],direct=r['direct'],
            driven=int(drive.sum()),**data)
        frames.append(frame)
        audit.append(dict(v=v,ns=str(ns),center=c,pose=pose,mask_crc=data['mc'],floats_crc=data['dc'],
            valid=data['n'],finite_h=data['nh'],h_extrema=[data['lo'],data['hi']],original=r['status'],
            auto=a['status'],event=event,local=[len(path),len(path1)],hubs=[len(glob),len(hubs)],gates=len(gates),
            old_valid=previous and previous['valid'],driven=frame['driven'],direct=r['direct'],
            undriven=r['untraversed_cells'],measured=r['measured_cells'],cdr=idx['sha256']))
        if v%50==0:print('decoded',v,flush=True)
    ref=report['methods']['baseline']
    require(states==seal['states'] and events==ref['events'] and alt==ref['status'] and
        counts['old_checked']==120 and counts['old_invalid']==69 and len(frames)==358 and
        sum(z['n'] for z in frames)==12515525 and abs(distance-42.56466)<.00001,'all frames')
    header=dict(archive=str(ROOT),installed=str(NAV/'october01.jsonl'),bag=man['bag'],device=device,
        source_sha256=HASHES,original_states=states,auto_states=alt,events=events,counts=counts,
        encoded_scores=sum(z['n'] for z in frames)*8,encoded_h=C*N,recorded_m=distance,raw_cdr=N*6,
        release_ack=seal['timing_ms_min_median_p95_max']['release_to_ack'],callback_wall=ref['timings_ms']['callback_wall'],
        flags='me=ph,v,ob,hard,fresh,hard to date,effective veto,measured swept to date',
        layout='descending Y, increasing X, one uint8 per cell. Float planes LE byte shuffled: h then valid s0..s7. Independent zlib.',
        inline=list(INLINE),chunks=chunks,frames=audit)
    atomic(CACHE,js(dict(F=frames,inline=inline)))
    atomic(AUDIT,json.dumps(header,ensure_ascii=False,indent=1)+'\n')
    print('Packed',len(chunks),sum(z['bytes'] for z in chunks.values()),CACHE.stat().st_size,events,flush=True)
def render():
    doc=(HERE/'oct86_viewer.html').read_text();d=json.loads(AUDIT.read_bytes())
    if CACHE.exists():payload=CACHE.read_text()
    else:payload=HTML.read_text().split('<script id="evidence" type="application/json">')[1].split('</script>')[0]
    require(doc.count('@@DATA@@')==doc.count('@@CODE@@')==1,'markers')
    atomic(HTML,doc.replace('@@DATA@@',payload).replace('@@CODE@@',(HERE/'oct86_viewer.js').read_text()))
    d.update(html_sha256=digest(HTML),html_bytes=HTML.stat().st_size)
    atomic(AUDIT,json.dumps(d,ensure_ascii=False,indent=1)+'\n')
    if CACHE.exists():CACHE.unlink()
    print(HTML,d['html_bytes'],d['html_sha256'])
if __name__=='__main__':
    if '--render' not in sys.argv:main()
    if '--pack' not in sys.argv:render()
