"""Validate saved ROS listener products against the preselected input sequence."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from itertools import islice
import json
from pathlib import Path

import numpy as np
from scout_navigation.engine import ingress, quantize
from scout_navigation.motion import geometry
from scout_navigation.terrain import Mission
from scout_perception.bag import frames,time_ns
from audit_sensor_sector import read as sector_check


def ensure(ok,reason):
    if not ok:
        raise ValueError(reason)


def audit(folder):
    pre=json.loads((folder/'preflight.json').read_text())
    db=Path(pre['selected'])
    row=next(r for r in pre['candidates'] if r['folder']==str(db))
    count=pre['prefix']
    status=[e['result'] for r in (folder/'replay.jsonl').read_text().splitlines()
            if (e:=json.loads(r))['topic']=='navigation_status']
    head,*logged=map(json.loads,(folder/'capture.jsonl').read_text().splitlines())
    ensure(head['domain_id']==86 and head['frames']==count==len(logged)==len(status),'listener length')
    chain=None
    categories=Counter()
    stream=[]
    locked=None
    for n,(packet,entry,s) in enumerate(zip(islice(frames(db),count),logged,status,strict=True),1):
        scan,base,_,_,span=packet
        ns=time_ns(scan)
        if n==1:
            ensure(ns==row['first_valid_stamp_ns'] and sha256(scan.data).hexdigest()==row['first_payload_sha256'],
                   'preselected first frame')
        ensure(ns==entry['ns']==s['stamp_ns'] and n==entry['frame']==s['version'] and
               span[0]<=ns<=span[1] and span[1]-span[0]<=250000000,'timestamps and interpolation')
        ensure(s['prior_cells']==0 and s.get('search_profile','baseline')=='baseline','wrong configuration')
        f=folder/'registered'/f'frame_{n:04}.npz'
        ensure(sha256(f.read_bytes()).hexdigest()==entry['npz_sha256'],'changed NPZ')
        with np.load(f) as data:
            p={k:data[k] for k in data.files}
        ensure(int(p['ns'])==ns and np.allclose(base,p['base'],atol=1.e-9,rtol=0.) and
               np.allclose(p['root_m'],s['measured_pose'][:3],atol=1.e-9,rtol=0.),'measured pose')
        anchor=120+np.rint(p['xy'][:2]/.04).astype(int)
        measured=tuple(s['measured_pose'])
        r=(*quantize(measured[:3]),int(measured[3]))
        if chain is None:
            chain=Mission('recording',r,sim_prior=False,start_xy=measured[:2])
        chain.ingest_ht(p,task=chain.task,parent=chain.version,root=r)
        ensure(not chain.prior and not chain.low,'unexpected replay prior or low latch')
        bridge,reason=ingress(chain.layer,measured)
        ensure((not bridge)==(s['status']=='unsafe_ingress'),'ingress outcome')
        if not bridge:
            ensure(json.loads(json.dumps(reason))==s['why'],'ingress reason')
        body=geometry((0.,0.),measured,(0.,0.))[0]
        missing=body-chain.direct
        types=Counter()
        for q in missing:
            i,j=anchor-q
            name=('hard' if q in chain.hard else 'quality' if p['ob'][i,j] else
                  'latched_veto' if q in chain.veto else 'lost' if q in chain.measured_seen else 'never')
            types[name]+=1
        label='+'.join(sorted(types)) if types else 'connector' if not bridge else 'accepted'
        categories[label]+=1
        if s['auto_locked']:
            if locked is None:
                locked=dict(frame=n,target=s['requested_goal'])
            ensure(s['requested_goal']==locked['target'],'changed locked goal')
        stream.append(dict(frame=n,ns=ns,input_sha256=sha256(scan.data).hexdigest(),
            bracket=span,root_m=p['root_m'].tolist(),status=s['status'],why=s['why'],pose_cells=len(body),
            category=label,missing_by_source=dict(types),scored=entry['scored'],measured=entry['measured'],
            path_length=s['path_m'],poses=s['path_poses'],ingress_accepted=bool(bridge)))
    sector=sector_check(db)
    ensure(all(x['input_sha256']==y['sha256'] and x['ns']==y['ns']
               for x,y in zip(stream,sector['rows'],strict=True)),'sensor sector alignment')
    primary=json.loads(Path('evidence/perception/real_sector64.json').read_text())
    ensure(primary['method_sha256']==sector['method_sha256'] and primary['window']==sector['window'],
           'sensor region changed after seeing second run')
    ensure(sector['method_sha256']==json.loads((folder/'sources.json').read_text())[
           'src/scout_perception/test/audit_sensor_sector.py'],'sector method changed during experiment')
    return dict(source=str(db),frames=count,first_auto_lock=locked,
                states=dict(Counter(s['status'] for s in status)),ingress_categories=dict(categories),
                covered_frames=[s['version'] for s in status if s['ok']],
                scope='Fixed trajectory with independent map and state listeners. No vehicle execution.',
                summary_first_sector=primary['summary'],summary_second_sector=sector['summary'],
                sector_method_sha256=sector['method_sha256'],rows=stream)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    print(json.dumps(audit(parser.parse_args().folder),indent=2,allow_nan=False))
