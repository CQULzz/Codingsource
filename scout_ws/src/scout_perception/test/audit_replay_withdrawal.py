"""Read the saved first locked path and its immediately following rejection. No planner execution."""
import gzip
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from math import dist, isclose
from pathlib import Path
import numpy as np
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message
from scout_navigation import lattice as T
from scout_navigation.engine import short_turns, swept_cells, quantize
from scout_navigation.messages import decode_grid
from scout_navigation.motion import advance, name, centre, direct, geometry
from scout_navigation.terrain import world
from audit_replay_timeline import require


def read(folder):
    ledger=json.loads((folder/'completed.json').read_text())
    for key,value in ledger['raw_transcript_sha256'].items():
        require(sha256((folder/key).read_bytes()).hexdigest()==value,key)
    head,*obs=map(json.loads,(folder/'capture.jsonl').read_text().splitlines())
    main=list(map(json.loads,(folder/'replay.jsonl').read_text().splitlines()))
    plans=[r['result'] for r in main if r['topic']=='navigation_status']
    require(len(plans)==len(obs)==head['count'],'incomplete replay')
    for i,(p,r) in enumerate(zip(plans,obs,strict=True),1):
        require(i==r['frame']==p['version'] and p['stamp_ns']==r['ns'] and r['state']==p['status'],'unaligned')
    return main,obs,plans


def packet(folder,r):
    data=gzip.decompress((folder/f"grid_{r['frame']:04}.cdr.gz").read_bytes())
    require(sha256(data).hexdigest()==r['sha256'],'CDR checksum')
    p=decode_grid(deserialize_message(data,GridMap))
    require(p['ns']==r['ns'],'CDR stamp')
    return p


def ix(p,q):
    i,j=np.rint(np.asarray(p['xy'][:2])/.04).astype(int)+120-q[:2]
    require(0<=i<=240 and 0<=j<=240,'outside saved crop')
    return i,j


def describe(p,q):
    ij=ix(p,q)
    h=float(p['h'][ij])
    return dict(cell=q[:2],height=h if np.isfinite(h) else None,
                **{k:bool(p[k][ij]) for k in ('me','v','hard','ob','fresh')})


def inspect_gate(p,g):
    k,z=g[2:]
    s=float(p['s'][(k,*ix(p,g))])
    return dict(**describe(p,g),k=k,threshold=z/100.,score=s if np.isfinite(s) else None,
                margin=s-z/100. if np.isfinite(s) else None)


def reconstruct(p):
    measured=tuple(p['measured_pose'])
    u=tuple(p['grid_root'])
    w=p['word']
    require(w.startswith(p['ingress']) and not p['terminal_word'],'unexpected connectors')
    choices=[tuple(short_turns(line)) for line in direct(measured,(*world(u),None))]
    actions,=[a for a in choices if
              ''.join(name(z) for z in a)==p['ingress']]
    points=[measured[:3]]
    current=measured
    for a in actions:
        current=advance(current,a)
        points.append(current[:3])
    require(dist(points[-1],world(u))<1.e-9,'wrong reconstructed connector')
    for c in w[len(actions):]:
        u=T.next_state(u,c)
        points.append(world(u))
    require(len(points)==p['path_poses'] and dist(points[-1],p['planned_end'])<1.e-9,'wrong endpoint')
    require(abs(sum(dist(a[:2],b[:2]) for a,b in zip(points,points[1:]))-p['path_m'])<=.0000051,
            'length disagreement')
    return points


def evaluate(folder):
    main,obs,plans=read(folder)
    k,=[i for i,p in enumerate(plans) if p['ok']]
    old,new=plans[k:k+2]
    before,after=[packet(folder,r) for r in obs[k:k+2]]
    require(new['target']==old['target'] and new['changes'].get('withdrawn')==1,'wrong transition')
    points=reconstruct(old)
    gates=set()
    body=swept_cells(points,old['word'],gates)
    support=body|{g[:2] for g in gates}|{centre(g) for g in gates}
    require(len(gates)==old['directional_gates'] and len(body)==old['swept_measured_cells'] and
            all(before['me'][ix(before,q)] for q in support),'old route support')
    values={g:inspect_gate(before,g) for g in gates}
    require(all(r['score'] is not None for r in values.values()) and
            isclose(min(r['margin'] for r in values.values()),old['gate_margin'],abs_tol=1e-9),'old margin')
    bad={g:v for g in gates if (v:=inspect_gate(after,g))['score'] is None or v['margin']<0}
    missing={q for q in support if not after['me'][ix(after,q)]}
    actions=[]
    for i,c in enumerate(old['word']):
        readers=set()
        cells=swept_cells(points[i:i+2],c,readers)
        cells|={g[:2] for g in readers}|{centre(g) for g in readers}
        if missing&cells or bad.keys()&readers:
            actions.append(dict(index_1based=i+1,command=c,from_pose=points[i],to_pose=points[i+1],
                segment='ingress' if i<len(old['ingress']) else 'lattice',
                unsupported=sorted(missing&cells),failed_gates=sorted(readers&bad.keys())))
    targets=[p for p in plans if p['status']=='unsupported_pose']
    goal=quantize(old['target'])
    mask=geometry((0.,0.),(*world(goal),0),(0.,0.))[0]
    for p in targets:
        q=tuple(p['why'][1])
        root=geometry((0.,0.),(*world(p['grid_root']),0),(0.,0.))[0]
        require(q in mask and q not in root and p['target']==old['target'],'ambiguous target denial')
    veto=sorted(set(tuple(p['why'][1]) for p in targets))
    markers=[r for r in main if r['topic']=='roadmap']
    require(len(markers)==len(plans),'roadmap count')
    wire={t:[e for e in main if e['topic']==t][k:k+2] for t in ('path','global_path')}
    require(all(r['poses']>0 and z['poses']==0 and r['stamp_ns']==old['stamp_ns'] and
                z['stamp_ns']==new['stamp_ns'] for r,z in wire.values()),'path clear')
    return dict(frames=[old['version'],new['version']],elapsed_ms=(new['stamp_ns']-old['stamp_ns'])/1.e6,
        measured_motion_m=dist(old['measured_pose'][:2],new['measured_pose'][:2]),
        ingress=[old['ingress'],new['ingress']],old_word=old['word'],wire=wire,
        changes=new['changes'],search=new['stats'],after_state=new['status'],goal=old['target'],
        gate_count=len(gates),min_old_margin=min(r['margin'] for r in values.values()),
        old_swept=len(body),old_support_including_readers=len(support),unsupported_cells=len(missing),
        support_losses=[dict(before=describe(before,q),after=describe(after,q)) for q in sorted(missing)],
        failing_gate_count=len(bad),gate_losses=[dict(before=values[g],after=bad[g]) for g in sorted(bad)],
        failed_old_actions=actions,unsupported_goal=dict(count=len(targets),
            frames=[p['version'] for p in targets],denial_histogram=dict(Counter(str(p['why']) for p in targets)),
            support_at_lock=[describe(before,q) for q in veto],support_next_frame=[describe(after,q) for q in veto]),
        scope='Measured roots differ. Old gates and sweep tested on both current crops only. The next '
              'version cannot acquire a new historical veto on an old supported cell without current hard. '
              'Roadmap markers contain counts but no edge endpoints. No assertion about alternate routes.')


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    print(json.dumps(evaluate(parser.parse_args().folder),indent=2,allow_nan=False))
