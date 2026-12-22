#!/usr/bin/env python3
"""Cross-check *only* the original 12,000-step CPU contact regression, offline."""
from pathlib import Path
from hashlib import sha256
import argparse
import json
import math
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from shape_audit import (np, audit, WHEEL, R, U, BOXES, WORLD_HASH, GARAGE_HASH,
                         GARAGE, load_mesh, rotation, need, KEYS, NAMES)
from audit_pose import triangle_box
from qualify import intersections


def certificate(data, report):
    with np.load(data,allow_pickle=False) as z:
        p,s=z['poses'],z['stamps']
    r=json.loads(report.read_bytes())
    need(len(p)==12001 and p.shape==(12001,6) and np.array_equal(s,np.arange(12001)*1000000),'regression clock')
    need(sha256(p.astype('<f8').tobytes()).hexdigest()==r['input_world_xyz_rpy_sha256'] and
         r['source_sha256']==sha256(Path(__file__).with_name('shape_audit.py').read_bytes()).hexdigest() and
         r['world_sha256']==WORLD_HASH and r['mesh_sha256']==GARAGE_HASH,'provenance')
    need(r['unflagged']==dict(actual_five=True,body=False,pad=False,support=True),'expected split')
    for name in KEYS:
        item=r['shapes'][name]
        for kind in ('poses','intervals') if 'intervals' in item else ('poses',):
            spans=item[kind]['spans']
            need(spans[0][0]==0 and spans[-1][1]==len(p)-(1 if kind=='poses' else 2) and
                 all(a[1]+1==b[0] for a,b in zip(spans,spans[1:])),'run-length gap')
    missing=[]
    for name,sub in [('dropped',np.delete(s,1)),('repeated',np.r_[s[0],s[:-1]]),
                     ('offset',s+1),('reordered',s[::-1])]:
        try:
            audit(p[:len(sub)],sub)
        except ValueError as e:
            need('tick' in str(e),'unexpected rejection')
            missing.append(name)
    need(len(missing)==4,'invalid clock accepted')
    # Independent narrow phase for observed boxes. No envelope expansion or
    # interpolation enters this comparison. Use an independent global crop.
    m=load_mesh(GARAGE)
    keep=((m.max(1)>=p[:,:3].min(0)-1.5)&(m.min(1)<=p[:,:3].max(0)+1.5)).all(1)
    ids=np.flatnonzero(keep)
    geom=m[keep]
    observed=[]
    for name in KEYS[:3]:
        witness=[None]*len(p)
        for a,b,state,faces in r['shapes'][name]['poses']['spans']:
            need(state in ('hit','clear'),'unresolved original sample')
            witness[a:b+1]=[faces]*(b-a+1)
        observed.append(witness)
    width=np.array([[x,y+v,0.] for x,y in WHEEL for v in np.linspace(-U,U,7)])
    peak=0.
    checks=0
    outer=0
    uncert=[]
    refinements=0
    contact_faces=set()
    for first in range(0,len(p),128):
        data_chunk=p[first:first+128]
        mat=np.array([rotation(v) for v in data_chunk])
        a=np.einsum('nfpk,nkj->nfpj',geom[None]-data_chunk[:,None,None,:3],mat)
        for j,(x,y,low,high) in enumerate(BOXES):
            hit=triangle_box(a.reshape(-1,3,3)-[0.,0.,(high+low)/2],np.array([x,y,(high-low)/2]))
            for i,lookup in enumerate(hit.reshape(len(a),-1)):
                need(observed[j][first+i]==ids[lookup].tolist(),'independent 3D SAT disagrees')
                checks+=1
        # Independent vertical rays on 28 tread samples per original pose.
        xyz=np.einsum('ijk,lk->ilj',mat,width)+data_chunk[:,None,:3]
        h=intersections(geom,xyz.reshape(-1,3)[:,:2])
        h[abs(h-xyz[:,:,2].reshape(-1,1))>.15]=-np.inf
        dz=abs(h.max(1)-xyz[:,:,2].ravel())
        need(np.isfinite(dz).all() and dz.max()<.02,'unavailable or uneven native tread')
        contact_faces.update(ids[h.argmax(1)].tolist())
        peak=max(peak,float(dz.max()))

        # A second separation proof for each upper cylinder. Clip its disk
        # to z >= 5 mm. The support function against the triangle normal is
        # exact, including the circular segment's chord. Failures of this
        # sufficient test are unresolved, never labelled as impacts.
        normal=np.cross(a[:,:,1]-a[:,:,0],a[:,:,2]-a[:,:,0])
        normal/=np.maximum(np.linalg.norm(normal,axis=2,keepdims=True),1.e-30)
        nx,ny,nz=normal.transpose(2,0,1)
        plane=np.sum(normal*a[:,:,0],axis=2)
        norm=np.hypot(nx,nz)
        chord=math.sqrt(2*R*.005-.005**2)
        for w,(x,y) in enumerate(WHEEL):
            box=triangle_box(a.reshape(-1,3,3)-[x,y,R+.0025],np.array([R,U,R-.0025])+1.e-8)
            box=box.reshape(len(a),-1)
            blocked=box.copy()
            for sign in (-1,1):
                dzmin=-R*sign*nz/np.maximum(norm,1.e-30)
                section=np.where(dzmin>=.005-R,-R*norm,sign*nz*(.005-R)-abs(nx)*chord)
                min_projection=sign*(nx*x+ny*y+nz*R-plane)-U*abs(ny)+section
                blocked&=min_projection<=1.e-8
            # A plane test may fail on a triangle whose extension crosses
            # the wheel but whose finite face is short. Enclose the circular
            # segment with vertically stacked, closed tangent-width boxes
            # and audit their intersections using the independent 3D SAT.
            if blocked.any():
                remainder=a[blocked]
                refinements+=len(remainder)
                bounds=np.r_[np.arange(.005,.020,.0005),.020,.03,.05,.08,.12,R,2*R]
                overlap=np.zeros(len(remainder),dtype=bool)
                for low,high in zip(bounds,bounds[1:]):
                    offset=max(0.,low-R,R-high)
                    half_width=math.sqrt(max(0.,R*R-offset**2))
                    overlap |= triangle_box(remainder-[x,y,.5*(low+high)],
                                             np.array([half_width,U,.5*(high-low)])+1e-8)
                blocked[blocked]=overlap
            for i,j in np.argwhere(blocked):
                uncert.append([int(first+i),NAMES[w],int(ids[j])])
            outer+=len(a)
    need(r['shapes']['body']['poses']['face_ids']==[45366,45886] and
         r['shapes']['pad']['poses']['face_ids']==[45366,45886],'seam faces')
    return dict(source='cpu_contact_regression',samples=len(p),intervals=len(p)-1,
                data_sha256=sha256(data.read_bytes()).hexdigest(),report_sha256=sha256(report.read_bytes()).hexdigest(),
                box_sample_checks=checks,box_disagreements=0,
                width_samples=len(p)*len(width),max_world_tread_error_m=peak,vertical_faces=sorted(contact_faces),
                upper_wheel_samples=outer,upper_wheel_stacked_bound_checks=refinements,
                upper_wheel_secondary_inconclusive_face_count=len(uncert),
                upper_wheel_unresolved_examples=uncert[:10],
                rejected_bad_clocks=missing,scope='Independent per-pose SAT, finite tread probes and wheel bounds. '
                'No simulator, planner or assessment of a different run. Wheel separation is sufficient only.')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('input',type=Path)
    ap.add_argument('report',type=Path)
    args=ap.parse_args()
    print(json.dumps(certificate(args.input,args.report),ensure_ascii=False,allow_nan=False,indent=2))
