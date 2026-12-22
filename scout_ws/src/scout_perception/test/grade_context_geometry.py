"""Offline only. Read fixed decision examples, then test their static Garage sweeps."""
import sys
from pathlib import Path
from collections import Counter
from hashlib import sha256
import numpy as np
import json

sys.path.insert(0,'experiments/garage')
from qualify_directions import lane, GARAGE, GARAGE_HASH, load_mesh, HALF_PI
OUT=Path('evidence/perception')
file=OUT/'nav36_grade_directions.json'
source=json.loads(file.read_text())
records=source['asymmetric_examples']
with np.load(Path(source['source'])/f"frame_{source['frame']:04}.npz") as p:
    origin=120+np.rint(p['xy'][:2]/.04).astype(int)
    h=p['h']
    assert int(p['ns'])==source['ns']
feedback=json.loads(Path('evidence/garage/nav36_03/trajectory.jsonl').read_text().splitlines()[0])
translation=np.array([feedback['x']-feedback['map_x'],feedback['y']-feedback['map_y']])
mesh=load_mesh(GARAGE)
centres=translation+.04*np.array([v['cell'] for v in records])
roi=((mesh[:,:,:2].max(1)>=centres.min(0)-1.6)&(mesh[:,:,:2].min(1)<=centres.max(0)+1.6)).all(1)
mesh=mesh[roi]
normals=np.cross(mesh[:,1]-mesh[:,0],mesh[:,2]-mesh[:,0])
normals/=np.maximum(1e-100,np.linalg.norm(normals,axis=1,keepdims=True))
results=[]
counts=Counter()
for row,centre in zip(records,centres):
    i,j=origin-row['cell']
    arms=[]
    for direction in [1,-1]:
        high=int(direction<0)
        spawn=np.r_[centre+[0.,high*.04],h[i,j-high]]
        arm=lane(mesh,normals,spawn,direction*HALF_PI,span=.04)
        # No mission or start-disk test. Check just the native strip,
        # endpoint plane, support and physical prism over opposite forwards.
        reasons=[s for s in arm['flags'] if s!='terminal_envelope_inside_prior']
        arms.append(dict(direction=direction,clear=not reasons,flags=reasons,deck=arm['deck'],
                         strip=arm['sweep'],tyre_miss=arm['failed_tyre_rays']))
    a,b=arms
    mismatch=max(abs(a['deck'][k]-b['deck'][l]) for k,l in (
                ('start_z_m','end_z_m'),('end_z_m','start_z_m')))
    both=a['clear'] and b['clear'] and mismatch<.0005
    group='new_from_history' if row['current']=='both' else 'asymmetric_current'
    counts[group]+=1
    counts[group+'_both_geometry_pass']+=int(both)
    counts[group+'_geometry_disagrees']+=int(a['clear']!=b['clear'])
    results.append(dict(cell=row['cell'],current=row['current'],mission=row['mission'],
        down=a,up=b,endpoint_mismatch_m=mismatch,both_clear=both))
report=dict(scope='Post hoc static physical-geometry checks over selected opposite 4 cm forward motions. No route, dynamics, trajectory generation or navigation input. The short-strip test omits the terminal 3 m prior-distance condition.',
    source_sha256=sha256(file.read_bytes()).hexdigest(),mesh_sha256=GARAGE_HASH,
    map_translation_xy=translation.tolist(),counts=dict(counts),records=results)
print(report['counts'])
(OUT/'grade_context_geometry.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
