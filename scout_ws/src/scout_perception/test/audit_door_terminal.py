"""Provenance-bound diagnostic of exact Indoor goal readers. No action is sent to a planner."""
from argparse import ArgumentParser
from pathlib import Path
from zipfile import ZipFile
import json
import sys
import numpy as np
from scipy.ndimage import distance_transform_edt

from audit_door_strip import (ROOT,CASES,TICK,template,storage,require,file_hash,
                             ledger,load,masks,runs,support_counts)
from scout_navigation import lattice as T
from scout_navigation.terrain import Mission,Layer
from scout_navigation.motion import yawbin,geometry
sys.path.insert(0,'src/scout_sim/scripts')
from check_sweep import triangle_box

GOAL=(29,409)
MESH=ROOT/'indoor_door_sensor01.runner/feedback/gazebo_mesh.f64'
MESH_SHA='0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
POLICY=Path('src/scout_perception/DOOR_TERMINAL_PROTOCOL.md')
POLICY_SHA='c63f82377335bb1fe2b3a0049565c6e1199a838820248335b2c141d594a00cb0'
FLOOR=-.005843222
NAMES=('current_all_in_view','current_body_me','current_all_me','current_gates_finite',
       'current_gate_pass','current_pass','mission_body_direct','mission_all_direct','mission_gates_finite',
       'mission_instant_gate_pass','mission_low_veto','mission_pass','mission_hard','mission_veto')


def span(mask):
    return dict(n=int(mask.sum()),ranges=runs(mask,1),last=bool(mask[-1]))


def shape_records():
    require(file_hash(MESH)==MESH_SHA and file_hash(POLICY)==POLICY_SHA,'mesh/protocol binding')
    mesh=np.fromfile(MESH,dtype='<f8').reshape(-1,3,3)
    center=np.r_[np.asarray(GOAL)*.04,FLOOR]
    ids=np.flatnonzero(((mesh.min(1)<center+[.8,.8,1.1])&(mesh.max(1)>center+[-.8,-.8,-.01])).all(1))
    subset=mesh[ids]-center
    out=[]
    for h,theta in enumerate(T.TH):
        c,s=np.cos(theta),np.sin(theta)
        local=subset@np.array([[c,-s,0],[s,c,0],[0,0,1.]])
        hit={}
        for key,half in [('nominal',[.465,.35]),('padded',[.485,.37])]:
            conflict=triangle_box(local-[0.,0.,.5025],np.array([*half,.4975]))
            hit[key]=ids[conflict].tolist()
        k=yawbin(theta)
        q=tuple(a+b for a,b in zip(GOAL,T.OFF[k]))+(k,)
        out.append(dict(h=h,yaw=theta,channel=k,gate=q,geometric_overlaps=hit))
    return out


def last_actions(rows):
    out=[]
    for r in rows:
        target=(*GOAL,r['h'])
        for c in 'SFR+-':
            pred=target if c=='S' else T.step(target,c.translate(T.BACK))
            require(c=='S' or T.step(pred,c)==target,'wrong predecessor')
            body,gates,all_cells=template(pred[2],c)
            needed=tuple((*r['gate'],50 if c in 'FR' else 65))
            keys=[(pred[0]+x,pred[1]+y,k,z) for x,y,k,z in gates]
            require((not keys if c=='S' else needed in keys),'absent terminal gate')
            if c!='S':
                _,continuous=geometry((0.,0.),(pred[0]*.04,pred[1]*.04,T.TH[pred[2]],0),
                                      T.signed(pred[2],c))
                require(needed in continuous,'continuous gate differs')
            def shift(cells):
                return [(pred[0]+x,pred[1]+y) for x,y in cells]
            out.append(dict(h=r['h'],action=c,pred=pred,body=shift(body),all=shift(all_cells),gates=keys))
    return out


def refs(rows,field):
    m=max(len(r[field]) for r in rows)
    pad=(29,409,2,0) if field=='gates' else (29,409)
    mask=np.arange(m)[None,:]<np.asarray([len(r[field]) for r in rows])[:,None]
    a=np.array([list(r[field])+[pad]*(m-len(r[field])) for r in rows])
    return a.transpose(2,0,1),mask


def audit(folder):
    run=folder.name.removeprefix('indoor_door_')
    if run not in CASES:
        release=json.loads((folder/'released.json').read_text())
        require(release['GPU_use_released'] and not release['owned_simulations_running'],'unsealed input')
    files=json.loads((folder/'sources.json').read_text())
    pinned={}
    for name in ('lattice','motion','storage','terrain'):
        f=Path('src/scout_navigation/scout_navigation')/(name+'.py')
        require(files[str(f)]==file_hash(f),'different motion or map history')
        pinned[name]=files[str(f)]
    meta,traj,receipts=ledger(folder)
    count=len(receipts)
    require(count==CASES.get(run,count),'unexpected paired stamps')
    headings=shape_records()
    actions=last_actions(headings)
    bodies,bm=refs(actions,'body')
    alls,am=refs(actions,'all')
    gatekeys,gm=refs(actions,'gates')
    gx,gy,k,z=gatekeys
    hx,hy,hk=np.array([r['gate'] for r in headings]).T
    m=Mission('door_terminal',(0,0,0,0),sim_prior=True,start_xy=(0.,0.))
    require(not any((x,y) in m.prior for r in actions for x,y in r['all']),'unexpected prior')
    traces=[]
    metrics=np.zeros((count,len(actions),len(NAMES)),bool)
    gate_history=np.zeros((count,16,14),bool)
    keys=('in_crop','full_context','measured','valid','current_finite','map_finite',
          'low50','low65','meets50','meets65','direct','veto','hard','expired')
    low_set={key[:3] for row in actions for key in row['gates']}
    all_queries=sorted(low_set)
    tx,ty,tk=np.asarray(all_queries).T
    checks=0
    with ZipFile(folder/'rejection_cdr.zip') as zf:
        for t,receipt in enumerate(receipts):
            n=t+1
            p,o,pose=load(zf,meta,n)
            require(receipt==traj[n]['source_status'] and receipt['version']==n and
                traj[t]['stamp_ns']==receipt['stamp_ns']==traj[n]['source_plan_ns']==n*TICK and
                np.allclose(traj[t]['odom_xyyaw'],pose,rtol=0,atol=1.e-8),'pose or status')
            source,valid=masks(p)
            storage.update(m.tiles,*map(int,o),p['me'],p['ob'],p['hard'],p['fresh'],valid,p['s'])
            m.version=n
            for name in ('direct','veto','hard','measured_seen'):
                setattr(m,name,storage.Cells(m.tiles,name))
            m.scores=storage.Values(m.tiles,'scored')
            require(len(m.direct)==receipt['direct'] and len(m.veto)==receipt['veto'],'task ledger mismatch')
            def address(a,b):
                i,j=o[0]-a,o[1]-b
                ok=(i>=0)&(i<241)&(j>=0)&(j<241)
                return i.clip(0,240),j.clip(0,240),ok
            i,j,ok=address(tx,ty)
            values=p['s'][tk,i,j]
            for q in np.flatnonzero(ok&(values<.65)):
                tag=all_queries[q]
                m.low[tag]=min(m.low.get(tag,1.),float(values[q]))
            # The union of all queried cells fits in one native storage tile.
            tile=m.tiles.get((0,3))
            def plane(a,b,name):
                require(((a//128==0)&(b//128==3)).all(),'tile changed')
                return tile[name][b-384,a] if tile is not None else np.zeros(a.shape,bool)
            def score(a,b,c):
                s=plane(a,b,'scored')
                return np.where(s,tile['scores'][b-384,a,c],np.nan) if tile is not None else np.full(a.shape,np.nan)
            i,j,seen=address(hx,hy)
            full=seen&(i>=31)&(i<=209)&(j>=31)&(j<=209)
            present=seen&np.isfinite(p['s'][hk,i,j])
            saved=score(hx,hy,hk)
            risk=np.array([m.low.get(r['gate'],1.) for r in headings])
            gate_history[t]=np.stack([seen,full,seen&p['me'][i,j],seen&p['v'][i,j],present,
                np.isfinite(saved),risk<.50,risk<.65,(risk>=.50)&(saved>=.50),(risk>=.65)&(saved>=.65),
                plane(hx,hy,'direct'),plane(hx,hy,'veto'),plane(hx,hy,'hard'),seen&p['expired'][i,j]],axis=-1)
            q=headings[4]['gate']
            saved_item=m.scores.get(q[:2])
            require((saved_item is None)==(not np.isfinite(saved[4])),'raw map.scores mismatch')
            row=dict(n=n,ht_sha256=meta['frames'][str(n*TICK)]['/scout/ht']['sha256'],
                current=float(p['s'][hk[4],i[4],j[4]]) if present[4] else None,
                stored=None if saved_item is None else float(saved_item[2]),low=m.low.get(q),
                flags=dict(zip(keys,map(bool,gate_history[t,4]))),far=None,window_expired=None)
            if full[4]:
                near=distance_transform_edt(~source)*.04<=.25
                w=np.s_[i[4]-25:i[4]+26,j[4]-25:j[4]+26]
                row.update(far=int((~near[w]).sum()),window_expired=int(p['expired'][w].sum()))
                require((row['far']<=260 and not row['window_expired'])==p['v'][i[4],j[4]],'terminal context')
            traces.append(row)
            bi,bj,bo=address(*bodies)
            ai,aj,ao=address(*alls)
            gi,gj,go=address(gx,gy)
            a_ok=(~am|ao).all(1)
            b_me=(~bm|(bo&p['me'][bi,bj])).all(1)
            a_me=(~am|(ao&p['me'][ai,aj])).all(1)
            b_hist=(~bm|plane(*bodies,'direct')).all(1)
            a_hist=(~am|plane(*alls,'direct')).all(1)
            gv=p['s'][k,gi,gj]
            hist_score=score(gx,gy,k)
            gm_ok=(~gm|(go&np.isfinite(gv))).all(1)
            gm_pass=(~gm|(go&(gv>=z/100))).all(1)
            hist_ok=(~gm|np.isfinite(hist_score)).all(1)
            hist_pass=(~gm|(hist_score>=z/100)).all(1)
            prior_low=np.array([any(m.low.get(key[:3],1.)<key[3]/100 for key in r['gates']) for r in actions])
            verified=a_hist&hist_pass&~prior_low
            metrics[t]=np.stack([a_ok,b_me,a_me,gm_ok,gm_pass,a_me&gm_pass,b_hist,a_hist,
                hist_ok,hist_pass,prior_low,verified,(am&plane(*alls,'hard')).any(1),
                (am&plane(*alls,'veto')).any(1)],axis=-1)
            if n%100==0 or n in (719,721,776,count) or (verified.any() and checks==0):
                m.layer=Layer(m)
                for row,got in zip(actions,verified,strict=True):
                    require(bool(got)==m.layer.ok((*row['pred'],0),row['action']),'disagrees with Layer')
                    checks+=1
    for a,r in enumerate(actions):
        r.update(body_cells=len(r.pop('body')),all_cells=len(r.pop('all')),
                 results={key:span(metrics[:,a,j]) for j,key in enumerate(NAMES)})
    for h,row in enumerate(headings):
        row['reader']={key:span(gate_history[:,h,j]) for j,key in enumerate(keys)}
        row['actions']=actions[5*h:5*h+5]
    return dict(run=run,sha256=meta['sha256'],motion_hashes=pinned,frames=count,mesh_sha256=MESH_SHA,
        protocol_sha256=POLICY_SHA,goal=[1.16,16.36,np.pi/2],goal_key=[29,409,4],
        scope='Each record is a necessary last step checked on the same map. All terminal readers are outside '
        'the prior. Low scores are accumulated from frame 1 for every queried channel. Independent Layer '
        'checks sample the archived timestamps. Other headings do not replace the requested goal. The stop '
        'case has no readers. Static overlap uses the native mesh at the fixed Indoor height.',
        layer_checks=checks,special_risk_keys=len(m.risk_keys),pending=len(m.pending),
        headings=headings,original_reader=traces)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    args=parser.parse_args()
    print(json.dumps(audit(args.folder),allow_nan=False,separators=(',',':')))
