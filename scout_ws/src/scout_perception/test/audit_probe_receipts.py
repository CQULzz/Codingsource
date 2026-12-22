"""Offline gate and range audit for a recorded Indoor probe, no replanning."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from zipfile import ZipFile

from grid_map_msgs.msg import GridMap
import numpy as np
from rclpy.serialization import deserialize_message
from scipy.ndimage import distance_transform_edt
from scout_navigation import lattice as T
from scout_navigation.messages import decode_grid
from scout_navigation.motion import template
from audit_door_context import masks, require, file_hash, TICK


def gates(root,word):
    q=tuple(root[:3])
    for index,cmd in enumerate(word):
        x,y,h=q
        for dx,dy,k,z in template(h,cmd)[1]:
            yield (x+dx,y+dy,k,z),index,cmd
        q=T.step(q,cmd)


def sample(p,q,near,source,previous):
    x,y,k=q
    a=120+np.rint(np.array(p['xy'][:2])/.04).astype(int)
    i,j=a-[x,y]
    # All three diagnostics lie within the published support at the first
    # divergence. Away from that pose simply withhold any incomplete window.
    if min(i,j,240-i,240-j)<0:
        return dict(cell=q,in_crop=False,score=None),None
    score=float(p['s'][k,i,j])
    r=dict(cell=q,in_crop=True,score=score if np.isfinite(score) else None,
           approved=bool(p['v'][i,j]),me=bool(p['me'][i,j]),fresh=bool(p['fresh'][i,j]),
           hard=bool(p['hard'][i,j]),obstacle=bool(p['ob'][i,j]))
    if min(i,j,240-i,240-j)<31:
        return r,None
    w=np.s_[i-25:i+26,j-25:j+26]
    part={key:p[key][w].copy() for key in ('h','me','ob','hard')}
    part.update(near=near[w].copy(),source=source[w].copy())
    r.update(expired=int(p['expired'][w].sum()),far=int((~near[w]).sum()),
             window_me=int(p['me'][w].sum()),window_fresh=int(p['fresh'][w].sum()),
             finite_obstacle=int((source[w]&p['ob'][w]).sum()))
    require((r['far']<=260 and not r['expired'])==r['approved'],'wire validity')
    if previous:
        r['changed']={key:int(np.sum(val!=previous[key])) for key,val in part.items() if key!='h'}
        old,new=previous['h'],part['h']
        comparable=np.isfinite(new)&np.isfinite(old)
        dz=abs(new-old)
        for label,group in [('me',part['me']&previous['me']),('ob',part['ob']&previous['ob'])]:
            valid=group&comparable
            r['changed'][label+'_max_dz_m']=float(np.max(dz[valid])) if valid.any() else None
            r['changed'][label+'_over_1mm']=int(np.sum(valid&(dz>.001)))
    return r,part


def audit(folder):
    folder=Path(folder)
    archive=folder/'rejection_cdr.zip'
    meta=json.loads((folder/'rejection_cdr.json').read_text())
    history=json.loads((folder/'history.json').read_text())
    for filename in ('trajectory.jsonl','receipts.jsonl','rejection_cdr.json','rejection_cdr.zip'):
        require(file_hash(folder/filename)==history['sha256'][filename],'archive mismatch')
    require(meta['sha256']==history['sha256'][archive.name],'archive hash binding')
    receipts=[json.loads(r)['result'] for r in (folder/'receipts.jsonl').read_text().splitlines()]
    traj=[json.loads(r) for r in (folder/'trajectory.jsonl').read_text().splitlines()]
    require(len(receipts)==meta['count'] and len(traj)==len(receipts)+1,'pair count')
    probes=[r for r in receipts if r.get('probe_proof')]
    require(len(probes)==1,'expected one original probe')
    first=probes[0]
    proof=first['probe_proof']
    start=first['version']
    required=list(gates(proof['root'],first['word']))
    reverse=list(gates(proof['end'],proof['return_word']))
    signature={q for q,_,_ in required}
    require(signature=={q for q,_,_ in reverse} and T.invert(first['word'])==proof['return_word'],
            'return gates differ')
    missing=tuple(proof['missing_reader'])
    focus=[(32,354,6),(32,355,6),missing,(29,409,2),(29,421,2)]
    mins={}
    outputs=[]
    old={}
    with ZipFile(archive) as f:
        for row in receipts[start-1:]:
            n=row['version']
            before,after=traj[n-1],traj[n]
            require(row['stamp_ns']==n*TICK==before['stamp_ns']==after['nav_ack_ns']==after['source_plan_ns']
                    and after['stamp_ns']==(n+1)*TICK and after['source_status']==row,'executor receipt')
            ht=meta['frames'][str(n*TICK)]['/scout/ht']
            b=f.read(ht['name'])
            require(sha256(b).hexdigest()==ht['sha256'],'HT source')
            p=decode_grid(deserialize_message(b,GridMap))
            require(p['ns']==n*TICK and np.allclose(row['measured_pose'][:3],before['odom_xyyaw'],
                                                    atol=1e-8,rtol=0.),'HT source time or pose')
            source,approved=masks(p)
            near=distance_transform_edt(~source)*.04<=.25
            a=120+np.rint(np.array(p['xy'][:2])/.04).astype(int)
            sampled=[]
            for q in focus:
                item,part=sample(p,q,near,source,old.get(q))
                sampled.append(item)
                old[q]=part
            checks=[]
            for x,y,k,z in sorted(signature):
                i,j=a-[x,y]
                require(0<=i<=240 and 0<=j<=240,'archived gate out of crop')
                val=float(p['s'][k,i,j])
                key=(x,y,k)
                if np.isfinite(val):
                    mins[key]=min(val,mins.get(key,1.))
                checks.append(dict(gate=[x,y,k,z],current=val if np.isfinite(val) else None,
                                   margin=val-z/100 if np.isfinite(val) else None,
                                   observed_min_since_probe=mins.get(key)))
            by_gate={tuple(r['gate']):r for r in checks}
            def failures(sequence):
                return [dict(index=index,cmd=cmd,gate=q) for q,index,cmd in sequence
                        if by_gate[q]['observed_min_since_probe'] is not None and
                           by_gate[q]['observed_min_since_probe']<q[-1]/100.]
            outputs.append(dict(frame=n,ns=n*TICK,pose=before['odom_xyyaw'],cloud_sha256=before['cloud_sha256'],
                ht_sha256=ht['sha256'],source=row['prefix_source'],status=row['status'],ok=row['ok'],
                path_gate_margin=row['gate_margin'],executed_next=[after['signed_m'],after['turn_rad']],
                executed_next_stamp=after['stamp_ns'],forward_failures=failures(required),
                reverse_failures=failures(reverse),gates=checks,focus=sampled))
    reached=next((r for r in outputs if r['focus'][2]['score'] is not None),None)
    bad=next((r for r in outputs if r['forward_failures']),None)
    return dict(run=folder.name,sha256=meta['sha256'],start=start,recorded_pairs=meta['count'],
                last_unpaired_entity_ns=traj[-1]['stamp_ns'],focus_order=focus,word=first['word'],
                proof=proof,forward_gate_count=len(signature),
                scope='Original gate history begins at the verified probe. No replacement scores or path. '
                      'A lost gate on the former route does not indicate an unsafe executed action.',
                first_low_frame=bad['frame'] if bad else None,
                first_new_reader_frame=reached['frame'] if reached else None,
                post_probe_status=dict(Counter(r['status'] for r in outputs)),
                rejected=[r['frame'] for r in outputs if not r['ok']],rows=outputs)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    print(json.dumps(audit(parser.parse_args().directory),allow_nan=False,indent=2))
