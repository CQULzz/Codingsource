"""Offline T119 window diagnostics. Forecasts are made before opening the next pair."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile
import ast
import json
import math
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt
from nav_msgs.msg import Path as RosPath
from rclpy.serialization import deserialize_message

INSTALL = Path('evidence/navigation/four77/parallel/install')
sys.path.insert(0,str(INSTALL/'scout_navigation/lib/python3.10/site-packages'))
from audit_door_strip import load, masks, require, TICK, file_hash
from door_support_bound import RAYS, TABLE_SHA, LAYOUT, pinned
from scout_navigation import terrain, motion, lattice, storage, messages, prior
from scout_navigation.terrain import Mission

ROOT = Path('/mnt/data/scout_research_20261219/sim77_four')
SEAL = '9c82c02019bfe6523ad79db86a8c74ae61fce9b264161f59742daa6e286ada91'
ARMS = dict(baseline=61, repair=61, full_grid=63)
EVENTS = {54:(75,0,0,50), 55:(76,-1,0,65), 56:(77,-1,0,65)}
AGE = (21,22,23,24,25)


def closest_ground():
    r=np.frombuffer(pinned(RAYS,TABLE_SHA),dtype=LAYOUT)
    r=r[r['d'][:,2]<0]
    o=r['o'][:,:2]-[.1725,0]
    u=r['d'][:,:2]/-r['d'][:,2,None]
    # Closest point of each actual beam over the full +/-4 cm floor slab.
    dz=r['o'][:,2]
    z=np.clip(-(u*o).sum(1)/(u*u).sum(1),dz-.04,dz+.04)
    return dict(flat_min=float(np.linalg.norm(o+u*dz[:,None],axis=1).min()),
                slab_min=float(np.linalg.norm(o+u*z[:,None],axis=1).min()))


def doc(path):
    return json.loads(path.read_text())


def signed(folder, arm):
    require(file_hash(folder/'seal.json')==SEAL,'incorrect experiment seal')
    seal = doc(folder/'seal.json')
    require(seal['assets']['table']==TABLE_SHA, 'beam table')
    protocol = doc(folder/'protocol.json')
    require(protocol['arm']==arm and protocol['case']=='t119' and protocol['seal']==SEAL and
            protocol['goal']==[3.2,0.,0.] and protocol['limit']==16384, 'protocol')
    for module in (terrain, motion, lattice, storage, messages, prior):
        path = Path(module.__file__).absolute()
        key = str(path.relative_to(INSTALL.absolute()))
        require(file_hash(path)==seal['installed'][key],'wrong installed motion module')
    for name in ('gpu.py','fusion121.py','mapper.json','upstream.py','messages.py'):
        path = Path('src/scout_perception/scout_perception')/name
        require(file_hash(path)==seal['source'][str(path)], 'mapper source mismatch')
    controller = INSTALL/'scout_sim/lib/scout_sim/execute_path.py'
    require(file_hash(controller)==seal['installed'][str(controller.relative_to(INSTALL))], 'controller')
    # No node construction, DDS initialization, network, engine, mapping or model invocation.
    tree = ast.parse(controller.read_text())
    code = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ('wrap','planar','next_motion')]
    scope = {'math':math}
    exec(compile(ast.Module(body=code,type_ignores=[]),str(controller),'exec'),scope)
    history = doc(folder/'history.json')
    release = doc(folder/'released.json')
    require(release['GPU_use_released'] and not release['owned_simulations_running'],'unsealed')
    meta = doc(folder/'rejection_cdr.json')
    wire = doc(folder/'wire.json')
    require(history['all_reports_replayable'] and history['reports']==meta['count']==ARMS[arm]
            and not history['missing_observation_for_report_ns'],'non-contiguous observations')
    for name, digest in history['sha256'].items():
        require(file_hash(folder/name)==digest,'history digest')
    require(file_hash(folder/'wire.zip')==wire['sha256'] and
            history['sha256']['rejection_cdr.zip']==meta['sha256'],'archive mismatch')
    traj = list(map(json.loads, (folder/'trajectory.jsonl').read_text().splitlines()))
    reports = [json.loads(x)['result'] for x in (folder/'receipts.jsonl').read_text().splitlines()]
    require(len(traj)==len(reports)+1==ARMS[arm]+1, 'timeline')
    return meta, traj, reports, doc(folder/'wire_index.json'), scope, wire


def plan(wire, item, n, pose, report, ctl):
    b = wire.read(item['name'])
    require(sha256(b).hexdigest()==item['sha256'],'path digest')
    path = deserialize_message(b, RosPath)
    require(path.header.frame_id=='map' and messages.stamp_ns(path.header)==n*TICK, 'path time')
    points = [ctl['planar'](p.pose) for p in path.poses]
    require(bool(points)==report['ok'] and len(points)==report['path_poses'], 'path receipt')
    if not points:
        return []
    require(math.dist(points[0],pose)<1.e-7, 'route origin')
    p = (*pose,0)
    index = 1
    steps = []
    for _ in range(1000):
        index, d, w = ctl['next_motion'](p[:3],points,index,.6,1.2)
        if not (d or w):
            return steps
        body, readers = motion.geometry((0.,0.),p,(d,w))
        body.update(key[:2] for key in readers)
        body.update(motion.centre(key) for key in readers)
        q = motion.advance(p,(d,w))
        steps.append((p[:3], q[:3], (d,w), body, sorted(readers)))
        p = q
    raise ValueError('route does not terminate')


def verdict(m, step):
    a, b, cmd, cells, readers = step
    missing = cells - m.layer.support
    reason, key, _ = m.layer.gates(readers)
    if missing:
        reason, key = 'unsupported', min(missing)
    return dict(start=a, end=b, cmd=cmd, required=len(cells), unsupported=len(missing),
                prior_cells=len(cells-m.direct), hard=len(cells&m.hard), veto=len(cells&m.veto),
                unscored_gates=sum(k[:2] not in m.scores for k in readers),
                prior_gates=sum(k[:2] not in m.scores and k[:2] in m.prior and
                                motion.centre(k) in m.prior for k in readers),
                readers=readers, reason=reason, failure=key)


def local(p,o,age,source,near,m,key,blind):
    x,y,k,z=key
    i,j=o-(x,y)
    require(min(i,j,240-i,240-j)>=31, 'context not completely published')
    w=np.s_[i-25:i+26,j-25:j+26]
    sel=p['me'][w]
    ages=age[w]
    v=np.isfinite(p['s'][k,i,j])
    score=float(p['s'][k,i,j]) if v else None
    saved=m.scores.get((x,y))
    require((saved is None)==(not v) and (not v or float(saved[k])==score),'mission score parity')
    exp=p['expired'][w]
    far=int((~near[w]).sum())
    require(bool(p['v'][i,j])==(far<=260 and not exp.any()), 'eligibility contradiction')
    aging=ages[sel & (ages>=0)]
    result=dict(reader=key,center={q:bool(p[q][i,j]) for q in ('me','fresh','expired','v','hard','ob')},
             score=score, stored=None if saved is None else float(saved[k]),latched=m.low.get(key[:3]),
             prior=(x,y) in m.prior, historical_hard=(x,y) in m.hard, historical_veto=(x,y) in m.veto,
             direct=(x,y) in m.direct, far=far, sources=int(source[w].sum()),
             counts={q:int(p[q][w].sum()) for q in ('me','fresh','hard','ob','expired')},
             invalid_age=int((sel&(ages<0)).sum()),oldest=int(aging.max()) if len(aging) else None,
             age_at_least={a:int((aging>=a).sum()) for a in AGE},
             blind_at_least={a:int((sel & blind[w] & (ages>=a)).sum()) for a in AGE})
    return result


def first_gap(m, steps):
    old=[]
    inverse=[]
    for j, step in enumerate(steps,1):
        row=verdict(m,step)
        if row['reason']!='ok':
            return dict(first_failure=j,first_bad=row,approved_steps=j-1,
                        reverse_all_same_map=all(s['reason']=='ok' for s in inverse),
                        reverse_prior_steps=sum(bool(s['prior_gates'] or s['prior_cells']) for s in inverse),
                        approved_m=sum(abs(q['cmd'][0]) for q in old),
                        approved_rad=sum(abs(q['cmd'][1]) for q in old),
                        prior_dependent_steps=sum(bool(q['prior_gates'] or q['prior_cells']) for q in old),
                        approved_end=old[-1]['end'] if old else row['start'])
        old.append(row)
        inv=tuple(-a for a in step[2])
        body,readers=motion.geometry((0.,0.),(*step[1],0),inv)
        body.update(q[:2] for q in readers)
        body.update(motion.centre(q) for q in readers)
        inverse.append(verdict(m,(step[1],step[0],inv,body,sorted(readers))))
    return dict(first_failure=None,approved_steps=len(old))


def transition(old, now, xy, n):
    a, oa, ages, src = old
    b, ob, _, src2 = now
    def crop(arr,o):
        i,j=o-xy
        return arr[i-25:i+26,j-25:j+26][::-1,::-1]
    x0=xy[0]-25
    y0=xy[1]-25
    def coords(q):
        return (np.argwhere(q)+[x0,y0]).tolist()
    left=crop(src,oa)
    right=crop(src2,ob)
    xage=crop(ages,oa)
    active=crop(a['me'],oa)
    nxt=crop(b['expired'],ob)
    lost=[]
    for x,y in coords(left & ~right):
        i,j=oa-(x,y)
        u,v=ob-(x,y)
        age=int(ages[i,j])
        lost.append(dict(cell=(x,y),old_age_ticks=age,latest_fresh=n-1-age if age>=0 else None,
                         current_expired=bool(b['expired'][u,v]),current_ob=bool(b['ob'][u,v]),
                         heights_m=[float(a['h'][i,j]),float(b['h'][u,v])]))
    return dict(lost=lost, gained=coords(~left&right),previous_age_22=coords(active&(xage==22)),
                same_age_22_expired=coords(active&(xage==22)&nxt),
                old_to_new_fresh=int((active&crop(b['fresh'],ob)).sum()))


def audit(arm):
    folder=ROOT/('t119_'+arm+'_first01')
    meta,traj,reports,wires,ctl,wire=signed(folder,arm)
    # All observed centres x=0..55, y=0. Last fresh stores only an observed
    # age proxy, separate from posterior variance and internal observation stamps.
    last=np.full((301,241),-1,int)
    prev=None
    steps=[]
    old_readers={}
    events=[]
    window_history=[]
    ground=closest_ground()
    gate_prediction=Counter()
    blind_prediction=Counter()
    cell_prediction=Counter()
    route_warnings=[]
    first_expiry=Counter()
    ht_hash=[]
    with ZipFile(folder/'rejection_cdr.zip') as z, ZipFile(folder/'wire.zip') as zw:
        for n,report in enumerate(reports,1):
            p,o,pose=load(z,meta,n)
            ht_hash.append(meta['frames'][str(n*TICK)]['/scout/ht']['sha256'])
            require(report['version']==n and report['stamp_ns']==n*TICK==traj[n-1]['stamp_ns'] and
                    report==traj[n]['source_status'] and np.allclose(pose,traj[n-1]['odom_xyyaw'],atol=1.e-8,rtol=0),
                    'stamp or pose mismatch')
            cx,cy=map(int,o-120)
            require(cy==0 and 0<=cx<=55 and np.allclose(pose,[cx*.04,0.,0.],atol=1.e-7,rtol=0),'non-axial run')
            root=(cx,cy,0,report['measured_pose'][3])
            if n==1:
                m=Mission('t119',root,sim_prior=True,start_xy=(0.,0.))
            m.ingest_ht(p,task=m.task,parent=m.version,root=root)
            require(len(m.direct)==report['direct'], 'direct history mismatch')
            if report['status']!='work_budget':
                require((len(m.veto),len(m.scores))==(report['veto'],report['scored']), 'map mismatch')
            src,_=masks(p)
            near=distance_transform_edt(~src)*.04<=.25
            stamps=last[cx:cx+241,:][::-1,::-1]
            stamps[p['fresh']]=n
            age=np.where(stamps>=0,n-stamps,-1)
            current=(p,o,age,src)
            # For any next commanded 100 ms, a ground hit in this whole cell
            # stays closer to the scanner axis than the closest possible beam.
            x=pose[0]+.1725*math.cos(pose[2])
            y=pose[1]+.1725*math.sin(pose[2])
            dist=np.hypot((o[0]-np.arange(241)[:,None])*.04-x,(o[1]-np.arange(241))*.04-y)
            blind=(dist+.06+.1725*.12+math.sqrt(2)*.02+.001 < ground['slab_min'])
            if prev is not None:
                # Evaluate the previous version's predictions first. No look-ahead is used
                # to choose the monitored readers or calculate their age proxy.
                pp,oo,old_age,_=prev
                def world_crop(t,orig):
                    return t[orig[0]-105:orig[0]-39,orig[1]-25:orig[1]+27]
                measured=world_crop(pp['me'],oo)
                ages=world_crop(old_age,oo)
                expired=world_crop(p['expired'],o)
                for a in AGE:
                    eligible=measured & (ages>=0)
                    flagged=eligible&(ages>=a)
                    cell_prediction[(a,'eligible')]+=int(eligible.sum())
                    cell_prediction[(a,'alert')]+=int(flagged.sum())
                    cell_prediction[(a,'true')]+=int((expired&eligible).sum())
                    cell_prediction[(a,'hit')]+=int((flagged&expired).sum())
                for val,c in zip(*np.unique(ages[measured&expired],return_counts=True)):
                    first_expiry[int(val)+1]+=int(c)
                for key, r in old_readers.items():
                    if r['prior'] or r['score'] is None:
                        continue
                    i,j=o-key[:2]
                    outcome=not np.isfinite(p['s'][key[2],i,j])
                    for a in AGE:
                        for accumulator,field in ((gate_prediction,'age_at_least'),(blind_prediction,'blind_at_least')):
                            flag=bool(r[field][a])
                            for name,test in [('eligible',True),('alert',flag),('true',outcome),('hit',flag and outcome)]:
                                accumulator[(a,name)]+=int(test)
            if n in EVENTS and steps:
                diag=first_gap(m,steps[1:])
                if diag['first_failure'] is not None:
                    q=EVENTS[n]
                    require(list(diag['first_bad']['failure'])==list(q[:3]) and q in old_readers,'different reader')
                    fresh=local(p,o,age,src,near,m,q,blind)
                    events.append(dict(n=n, suffix=diag, before=old_readers[q], after=fresh,
                                  transition=transition(prev,current,q[:2],n)))
            if n>=53:
                window_history.append(dict(n=n, pose=pose,status=report['status'],
                    windows=[local(p,o,age,src,near,m,q,blind) for q in EVENTS.values()]))
            steps=plan(zw,wires[str(n*TICK)]['path'],n,pose,report,ctl)
            if steps:
                require(np.allclose(steps[0][1],traj[n]['odom_xyyaw'],atol=1.e-7,rtol=0),'command discrepancy')
            old_readers={}
            earliest={}
            for index,step in enumerate(steps):
                for q in step[-1]:
                    if q not in old_readers:
                        old_readers[q]=local(p,o,age,src,near,m,q,blind)
                        earliest[q]=index
            if old_readers:
                observations=[]
                for q,r in old_readers.items():
                    if r['prior'] or r['score'] is None:
                        continue
                    observations.append(dict(reader=q,earliest_control_delay=earliest[q],
                          age=r['oldest'],age22=r['age_at_least'][22],blind22=r['blind_at_least'][22],current=r['score'],
                          no_refresh_upper_budget=25-r['oldest'] if r['oldest'] is not None else None))
                route_warnings.append(dict(n=n,n_steps=len(steps),readers=observations))
            prev=current
    require([e['n'] for e in events]==([54,55,56] if arm=='full_grid' else [54]),'event set')
    def counts(counter):
        return {a:{name:counter[(a,name)] for name in ('eligible','alert','true','hit')} for a in AGE}
    return dict(arm=arm,seal=SEAL,archive=meta['sha256'],wire=wire['sha256'],reports=len(reports),
                ht_sha256=ht_hash,events=events,observed_expiry_ages=dict(first_expiry),
                cell_warnings=counts(cell_prediction),gate_warnings=counts(gate_prediction),
                ground=ground,blind_gate_warnings=counts(blind_prediction),
                causal_suffix_features=route_warnings,window_history=window_history)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    results=[audit(arm) for arm in ARMS]
    require(results[0]['ht_sha256']==results[1]['ht_sha256'],'baseline vs repair HT')
    require(results[0]['ht_sha256'][:54]==results[2]['ht_sha256'][:54],'prefix HT')
    with args.out.open('x') as f:
        json.dump(results,f,allow_nan=False,separators=(',',':'))
    for row in results:
        print(row['arm'],row['cell_warnings'],row['gate_warnings'])
        for event in row['events']:
            print(event['n'],event['suffix'],event['transition'])
