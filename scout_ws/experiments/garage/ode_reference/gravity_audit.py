#!/usr/bin/env python3
"""Read archived HT and same-stamp yaw. No motion, terrain model, risk fitting, ROS or ODE calls."""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','NUMEXPR_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[key]='1'
import argparse
from collections import Counter
import gzip
import hashlib
import json
import math
from pathlib import Path
import struct
import numpy as np
from hold_review import cdr_grid

HERE=Path(__file__).resolve().parent
WS=HERE.parents[2]
E=WS/'evidence/garage'
RUNS=('main_turn_01','main_up_01','main_down_01')
RADIUS=.8  # Prior Garage measured-neighbour convention.
G=9.81
EPS=1.e-10


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def sha(p):
    return digest(p.read_bytes())


def read(p):
    return json.loads(p.read_bytes())


def lines(p):
    return [json.loads(x) for x in p.read_bytes().splitlines()]


def gravity(a,b,h):
    """Yaw is the map bearing of the projected forward axis. Positive lateral points to the left."""
    if not all(map(math.isfinite,(a,b,h))):
        raise ValueError('nonfinite current slope or yaw')
    c,s=math.cos(h),math.sin(h)
    f=a*c+b*s
    l=-a*s+b*c
    D=math.hypot(1.,f)
    M=math.hypot(1.,a,b)
    signed_left=-G*l/(D*M)
    signed_forward=-G*f/D
    normal=G/M
    # Independent vector projection protects sign, yaw alignment and orthogonality.
    up=np.array([-a,-b,1.])/M
    axis=np.array([c,s,f])/D
    left=np.cross(up,axis)
    assert abs(np.linalg.norm(left)-1.)<EPS and abs(np.dot(axis,left))<EPS
    assert abs(signed_left+G*left[2])<EPS and abs(signed_forward+G*axis[2])<EPS
    assert abs(math.hypot(signed_left,signed_forward,normal)-G)<EPS
    return dict(gradient_xy=[a,b],bearing_rad=h,roll_deg=math.degrees(math.atan2(l,D)),
        pitch_deg=-math.degrees(math.atan(f)),lateral_gravity_m_s2=signed_left,
        forward_gravity_m_s2=signed_forward,normal_gravity_m_s2=normal,
        necessary_abs_ratio_left=abs(signed_left)/normal,
        necessary_abs_ratio_forward=abs(signed_forward)/normal,
        necessary_isotropic_ratio=math.hypot(a,b))


def med(g,mask):
    if not np.any(mask):
        return None
    return tuple(float(np.median(g[k][mask])) for k in ('slope_x','slope_y'))


def local(g,centre,xyyaw):
    x,y,h=xyyaw
    dx=.04*(centre[0]+120-np.arange(241))-x
    dy=.04*(centre[1]+120-np.arange(241))-y
    near=dx[:,None]**2+dy[None,:]**2<=RADIUS**2
    direct=(g['me']==1)&(g['plane_valid']==1)&(g['ob']==0)&(g['hard']==0)
    assert np.array_equal(direct,g['me']==1)
    assert all(np.isfinite(g[k][direct]).all() for k in ('slope_x','slope_y','residual','h'))
    mask=direct&near
    fresh=mask&(g['fresh']==1)
    fit=med(g,mask)
    rec=med(g,fresh)
    estimate=gravity(*fit,h) if fit else None
    single=gravity(*rec,h) if rec else None
    diagnostic=dict(cells_in_disk=int(near.sum()),direct_plane_cells=int(mask.sum()),
        fresh_direct_plane_cells=int(fresh.sum()),current_fit=estimate,fresh_subset=single)
    if fit:
        a,b=fit
        c,s=math.cos(h),math.sin(h)
        f=a*c+b*s
        l=-a*s+b*c
        M=math.hypot(1.,a,b)
        D=math.hypot(1.,f)
        # Projection from fitted normal and current yaw only. No stored roll/pitch or mesh here.
        front_xy=np.array([c,s])/D
        left_xy=(D*D*np.array([-s,c])-l*f*np.array([c,s]))/(M*D)
        counts=[]
        for fx in (.249,-.249):
            for ly in (.29153,-.29153):
                centre_xy=fx*front_xy+ly*left_xy
                band=(dx[:,None]-centre_xy[0])**2+(dy[None,:]-centre_xy[1])**2<=(.11653/2)**2
                counts.append([int(band.sum()),int((band&mask).sum()),int((band&fresh).sum())])
        diagnostic['tyre_neighbour_counts']=counts
        aa,bb=g['slope_x'][mask].astype(float),g['slope_y'][mask].astype(float)
        local_signed=-G*(-aa*s+bb*c)/np.hypot(1.,aa*c+bb*s)/np.sqrt(1.+aa*aa+bb*bb)
        diagnostic['pointwise_lateral_p05_p50_p95_m_s2']=np.percentile(local_signed,[5,50,95]).tolist()
    return diagnostic


def checked_cdr(folder,row):
    blob=(folder/row['file']).read_bytes()
    assert sha(folder/row['file'])==row['gzip_sha256']
    data=gzip.decompress(blob)
    assert len(data)==row['cdr_bytes'] and digest(data)==row['cdr_sha256']
    return data


def verify_subscribers(od,nav,ts,raw_od,raw_nav):
    assert len(raw_od)==724 and raw_od[:4]==raw_nav[:4]==b'\0\1\0\0'
    sec,ns=struct.unpack_from('<iI',raw_od,4)
    assert sec*10**9+ns==ts and raw_od[12:39]==b'\x04\x00\x00\x00map\x00\x0f\x00\x00\x00base_footprint\x00'
    assert list(struct.unpack_from('<7d',raw_od,44))==od['xyz']+od['xyzw']
    sz=struct.unpack_from('<I',raw_nav,4)[0]
    assert raw_nav[7+sz]==0 and 0<=len(raw_nav)-8-sz<4
    assert json.loads(raw_nav[8:7+sz])==nav


def load_capture(root,total,files):
    cap=root/'cdr'
    for f in ('summary.json','records.jsonl'):
        files[str(cap/f)]=sha(cap/f)
    s=read(cap/'summary.json')
    assert s['frames']==total and s['ok'] and not s['gaps'] and s['samples']==6*total
    assert s['records_sha256']==sha(cap/'records.jsonl')
    data=lines(cap/'records.jsonl')
    assert len(data)==6*total
    ledger={(r['version'],r['topic']):r for r in data if r['topic'] in ('ht','odom','navigation_status')}
    assert len(ledger)==3*total
    for (v,k),r in ledger.items():
        assert r['stamp_ns']==v*10**8 and r['index']==1 and r['file']==f'v{v:03d}_{k}_01.cdr.gz'
    return ledger


def contrast_down(files):
    peer=E/'grade10_down_ingress_01'
    refs=[peer/'trajectory.jsonl',peer/'navigation.jsonl']
    files.update({str(f):sha(f) for f in refs})
    motion=lines(refs[0])
    snapshots={r['stamp_ns']:r for r in lines(refs[1]) if r['topic']=='ht'}
    paths={v:peer/f'ht_{v*10**8}.cdr.gz' for v in (144,145,146)}
    paths.update({v:E/'ingress_protocol_01/down_capture'/f'v{v:03d}_ht_01.cdr.gz' for v in range(167,174)})
    return motion,snapshots,paths


def ranges(values):
    v=list(values)
    if not v:
        return None
    return dict(n=len(v),minimum=float(min(v)),median=float(np.median(v)),maximum=float(max(v)))


def summary(rows):
    nearby=[r['nearby'] for r in rows if r['nearby'] is not None]
    fits=[v['current_fit'] for v in nearby if v['current_fit']]
    fresh=[v['fresh_subset'] for v in nearby if v['fresh_subset']]
    overall=[v['whole_map'] for v in rows if v['whole_map']]
    subset=lambda fs,k:ranges(x[k] for x in fs)
    return dict(n=len(rows),sources=dict(Counter(r['raw_source'] for r in rows)),
        current_data_states=dict(Counter(r['plan_support'] for r in rows)),
        whole_map_lateral_m_s2=subset(overall,'lateral_gravity_m_s2'),
        nearby_lateral_m_s2=subset(fits,'lateral_gravity_m_s2'),
        nearby_forward_m_s2=subset(fits,'forward_gravity_m_s2'),
        nearby_ratio_left=subset(fits,'necessary_abs_ratio_left'),
        fresh_subset_lateral_m_s2=subset(fresh,'lateral_gravity_m_s2'),
        direct_plane_count=ranges(r['direct_plane_cells'] for r in nearby),
        fresh_plane_count=ranges(r['fresh_direct_plane_cells'] for r in nearby),
        all_tyre_neighbours_nonempty=sum(all(x[1]>0 for x in n['tyre_neighbour_counts']) for n in nearby if n['current_fit']),
        all_tyre_neighbours_fresh_nonempty=sum(all(x[2]>0 for x in n['tyre_neighbour_counts']) for n in nearby if n['current_fit']),
        fresh_vs_current_abs_lateral_m_s2=ranges(abs(n['current_fit']['lateral_gravity_m_s2']-
            n['fresh_subset']['lateral_gravity_m_s2']) for n in nearby if n['current_fit'] and n['fresh_subset']),
        entity_vs_current_abs_lateral_m_s2=ranges(abs(r['entity_lateral_check_m_s2']-
            r['nearby']['current_fit']['lateral_gravity_m_s2']) for r in rows if r['nearby'] and r['nearby']['current_fit']),
        unknown_hold=len(rows))


def audit_run(name,files):
    root=E/name
    run=root/'run'
    inputs=[run/f for f in ('trajectory.jsonl','navigation.jsonl','run.json','finish.log')]
    files.update({str(f):sha(f) for f in inputs})
    m=read(inputs[2])
    assert m['domain_id']==79 and m['localhost_only'] and m['mode']=='navigation'
    for module in ('local_plane.py','gpu.py'):
        k='src/scout_perception/scout_perception/'+module
        assert sha(WS/k)==m['code_sha256'][k]
    tr=lines(inputs[0])
    n=len(tr)
    assert n==(95 if name==RUNS[0] else 251)
    msgs=[x.get('result',x)|{'topic':x['topic']} for x in lines(inputs[1])
        if x['topic'] in ('ht','odom','navigation_status')]
    events={(e['stamp_ns'],e['topic']):e for e in msgs}
    assert len(events)==len(msgs)==3*n
    if name!=RUNS[2]:
        records=load_capture(root,n,files)
    else:
        peer,alternative,other=contrast_down(files)
    rows=[]
    for i,rec in enumerate(tr):
        v=i+1
        t=v*10**8
        ht,od,nav=[events[t,k].copy() for k in ('ht','odom','navigation_status')]
        del nav['topic']
        assert rec['stamp_ns']==nav['stamp_ns']==nav['plan_ns']==nav['map_ns']==t and nav['version']==v
        assert od['frame']==ht['frame']=='map' and od['xyz']==rec['odom_xyz'] and od['xyzw']==rec['odom_xyzw']
        assert rec['odom_xyyaw']==nav['measured_pose'][:3]==[od['xyz'][0],od['xyz'][1],od['yaw']]
        x,y,z,w=od['xyzw']
        assert abs(math.hypot(x,y,z,w)-1.)<EPS
        heading=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        assert abs(math.remainder(heading-od['yaw'],math.tau))<EPS
        xyh=rec['odom_xyyaw']
        # Only HT gradient, current XY and current yaw enter gravity estimates.
        overall=gravity(*ht['slope_median'],xyh[2]) if ht.get('slope_median') else None
        src='no_raw_local_grid'
        location=None
        raw=None
        reader=None
        if name!=RUNS[2]:
            cap=root/'cdr'
            raw,od_raw,status_raw=[checked_cdr(cap,records[v,k]) for k in ('ht','odom','navigation_status')]
            verify_subscribers(od,nav,t,od_raw,status_raw)
            src='main_capture'
            location=str(cap/records[v,'ht']['file'])
        elif v in (17,18) or v in other:
            if v in (17,18):
                source=run/f'ht_{t}.cdr.gz'
                src='main_saved_ht'
            else:
                source=other[v]
                src='other_run_same_stamp_pose_cloud_and_ht_digest'
                assert alternative[t]['ht_sha256']==ht['ht_sha256']
                for k in ('stamp_ns','odom_xyz','odom_xyzw','odom_xyyaw','cloud_sha256','points'):
                    assert peer[i][k]==rec[k],(v,k)
            raw=gzip.decompress(source.read_bytes())
            location=str(source)
            files[location]=sha(source)
        if raw is not None:
            assert digest(raw)==ht['ht_sha256']
            ns,centre,g=cdr_grid(raw)
            assert ns==t and centre==tuple(round(a/.04) for a in ht['center'][:2])
            assert list(g)==ht['layers'] and all(int(np.sum(g[k]))==ht[k] for k in ('me','ob','hard','fresh'))
            assert list(med(g,g['me']==1))==ht['slope_median']
            reader=local(g,centre,xyh)
        # Entity angles enter only this independent numerical cross-check, never 'local' or 'gravity'.
        measured_left=-G*math.cos(rec['pitch'])*math.sin(rec['roll'])
        assert abs(measured_left+G*2*(w*x+y*z))<1.e-7
        assert nav['ok'] and nav['swept_hard_cells']==nav['swept_unsupported_cells']==0
        evidence='terminal_no_motion' if nav['at_final_goal'] else (
            'allowed_with_prior' if nav['prior_gates'] or nav['swept_prior_cells'] else 'allowed_measured')
        rows.append(dict(version=v,stamp_ns=t,raw_source=src,source_path=location,ht_sha256=ht['ht_sha256'],
            map_xy_yaw=xyh,whole_map=overall,nearby=reader,entity_lateral_check_m_s2=measured_left,
            plan_support=evidence,plan_directional_gates=nav['directional_gates'],plan_scored=nav['scored_gates'],
            swept_measured=nav['swept_measured_cells'],swept_prior=nav['swept_prior_cells'],
            physical_hold='not_evaluated',predicted_drift_m=None,friction_estimate=None,slip_estimate=None))
    return dict(name=name,summary=summary(rows),frames=rows)


def check_reference(main,files):
    # Deliberately performed after all projections. Never pass these measurements into gravity().
    ref=E/'turn_protocol_01/independent/raw_scores.json'
    check=E/'ode_hold_02/edge.json'
    original=E/'turn32x24_01/trajectory.jsonl'
    for path in (ref,check,original):
        files[str(path)]=sha(path)
    assert sha(ref)=='225c7c8359758df9e2c93d3bd14427bfb733789b22a6ceeead952a06eb86025a'
    assert sha(check)=='5b4fe4940dc19b973c44de926933ba022c8138a7467d1b9958aab4b19ac05b56'
    prior=read(ref)['result']['frames']
    contrast=read(check)
    frames=[]
    for v in (94,95):
        old=prior[v-1]
        now=main['frames'][v-1]
        pose=lines(original)[v-1]
        assert pose['odom_xyyaw']==now['map_xy_yaw']
        assert now['ht_sha256']==old['transport']['raw_cdr_sha256']==contrast['source_frames'][v-94]['ht_cdr_sha256']
        assert now['nearby']['current_fit']['gradient_xy']==old['nearby_plane']['median_gradient_xy']
        frames.append(dict(v=v,ht_sha256=now['ht_sha256'],identical_to_prior_raw_grid=True,
            raw_front_s0=[c['raw_score'] for c in old['candidate_readers']],
            gate_count=now['plan_directional_gates'],body_measured=now['swept_measured'],
            prior_cells_on_plan=now['swept_prior'],eligible_for_hold_label=False))
    return dict(frames=frames,identifiability='No hold label, velocity parameter, material or drift bound is inferred. '
        'One historical forward edge and a terminal observation with no movement gates. '
        'The archived constant-zero controls are an external counterexample only.')


def run():
    assert os.nice(0)>=10 and len(list(Path('/proc/self/task').iterdir()))==1
    files={str(f):sha(f) for f in (Path(__file__),HERE/'hold_review.py',HERE.parent/'audit_turn_scores.py',
        HERE.parent/'observe.py',WS/'src/scout_perception/scout_perception/local_plane.py',
        WS/'src/scout_perception/scout_perception/gpu.py')}
    runs=[]
    for key in RUNS:
        r=audit_run(key,files)
        print(key,r['summary'],flush=True)
        runs.append(r)
    prior=check_reference(runs[0],files)
    sections=[(1,1),(2,7),(8,56),(57,58),(59,83),(84,86),(87,95)]
    bins=[dict(versions=[i,j],summary=summary(runs[0]['frames'][i-1:j])) for i,j in sections]
    return dict(sources_sha256=files,gravity=G,radius_m=RADIUS,runs=runs,turn_sections=bins,
        archive_check=prior,scope='Offline read-only current HT and odometry projection. Same-time local '
         'direct valid plane cells at most .8m away, componentwise median, with same-frame fresh subset '
         'reported independently. Current map may contain prior observations. Unknown support is never '
         'replaced by the safety disk. Whole-map medians are separately labelled and never fill a '
         'missing local neighborhood. Entity pitch and roll only check consistency after projection. '
         'Tire counts at four fitted contact-centre neighborhoods use half tread width as radius. '
         'No force, friction, contact, brake performance, drift velocity, probability or holding safety '
         'is inferred. Actual motion gates are copied from the same-time original plan receipt. '
         'All signs are vehicle-frame, positive left and forward. No fit from historical scores or ODE.')


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('assertions required')
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    result=run()
    with args.out.open('x') as stream:
        json.dump(result,stream,ensure_ascii=False,separators=(',',':'),allow_nan=False)
        stream.write('\n')
