#!/usr/bin/env python3
"""Standalone CPU tire contact reference. Run stages in order, with a new output directory."""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key]='1'
import argparse
import ctypes as ct
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import runpy
import io
import contextlib
import numpy as np
import geometry

HERE=Path(__file__).resolve().parent
E=HERE.parents[2]/'evidence/garage'
SOURCE=E/'physics_source_01'
LIB=HERE.parent/'.build/ode/libgarage_contact.so'
OLD=Path('/mnt/data/lzz/Scout_project/home/lzz/HT_Explo_physics_20261110/tools/pcd_physics/test_physics.py')
ODE=Path('/mnt/data/lzz/Orin/workspace/sim_arm64/prefix/lib/libgazebo_ode.so.11.10.2')
NAMES=('front_left','front_right','rear_left','rear_right')
BASE='t x y z qw qx qy qz roll pitch yaw foot_x foot_y foot_z vx vy vz wx wy wz cmd_v cmd_w drive crossed'.split()
CONTACT='count normal_N depth_m steep_N'.split()
WHEEL=CONTACT+' target_rad_s prior_rad_s rate_rad_s torque_Nm longitudinal_m_s lateral_m_s cx cy cz ax ay az angle_rad axis_alignment'.split()
FIELDS=BASE+['base_'+k for k in CONTACT]+[w+'_'+k for w in NAMES for k in WHEEL]
assert len(FIELDS)==100
STAGES=('controls','common','near')
GRID={'flat':(0.,0.,2.56),'common':(40.,42.72,45.28),'near':(38.72,44.4,46.52)}
ARMS=(('down_F',1,1),('up_F',-1,1),('up_R',1,-1),('down_R',-1,-1))
HZ=240

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def save(p,obj):
    data=json.dumps(obj,indent=2,allow_nan=False,ensure_ascii=False)+'\n'
    with p.open('x') as out:
        out.write(data)


def checked_source():
    assert sha(SOURCE/'scene.sdf')=='d35f61f5b0ce0ddd2691e54de29412ec09e35cf66801648f070d468030714e8e'
    assert sha(SOURCE/'review.json')=='1b4758a405c3e3a2c8d058b81617bdcdff38a9b67f3f3549c17edd22ce5cd95b'
    with contextlib.redirect_stdout(io.StringIO()) as out:
        runpy.run_path(str(SOURCE/'inspect_source.py'))
    spec=json.loads(out.getvalue())
    assert spec==json.loads((SOURCE/'review.json').read_bytes()) and spec['historical_collision_urdf_matches']
    links=spec['links']
    b=links['base_link']
    wheels=[links[n+'_wheel_link'] for n in NAMES]
    w=wheels[0]
    cfg=[b['mass_kg'],*b['diagonal_inertia_kg_m2'],*b['body_box_m'],w['radius_m']-w['centre_m'][2]]
    for wheel in wheels:
        assert wheel['ode']==w['ode'] and wheel['collision_pose']==w['collision_pose']
        assert math.dist(wheel['axis_base_zero'],[0.,1.,0.])<1e-9
        assert wheel['effort_Nm']==w['effort_Nm'] and wheel['speed_limit_rad_s']==w['speed_limit_rad_s']
        cfg.extend([wheel['mass_kg'],*wheel['diagonal_inertia_kg_m2'],*wheel['centre_m'],
                    wheel['radius_m'],wheel['width_m'],wheel['rpy_rad'][0]])
    cfg.extend([w['collision_pose'][3],w['effort_Nm'],w['speed_limit_rad_s']])
    assert len(cfg)==51 and abs(cfg[7]-.23479)<1.e-12
    f=[w['ode'][k] for k in ('mu','mu2','slip1','slip2')]
    return np.array(cfg,dtype='d'),{'sdf':f,'iso04':[.4,.4,0.,0.],'iso08':[.8,.8,0.,0.]}


def cases():
    def case(section,mode,arm,heading,gear,hold=False):
        x,y0,y1=GRID[section]
        if heading*gear<0:
            y0,y1=y1,y0
        return dict(name=f'{section}_{mode}_{arm}',section=section,mode=mode,x=x,y0=y0,y1=y1,
                    gear=gear,heading=heading,hold=hold)
    result={s:[] for s in STAGES}
    for name,h,g in [ARMS[0],ARMS[2]]:
        result['controls'].append(case('flat','sdf',name,h,g))
    for name,h,g in ARMS[:2]:
        result['controls'].append(case('common','sdf','settle_'+name,h,g,True))
    for section in ('common','near'):
        for mode in ('sdf','iso04','iso08'):
            for arm,h,g in ARMS:
                result[section].append(case(section,mode,arm,h,g))
    return result


def plan(mesh,modes):
    sites={}
    for key in ('common','near'):
        sites[key]=geometry.qualify(mesh,cases()[key][0])
        assert sites[key]['ok']
    control=geometry.qualify(mesh,dict(cases()['near'][0],x=38.68))
    assert not control['ok'] and not control['padded']['clear']
    sources=[HERE/k for k in ('trial.py','geometry.py','dynamics.cpp','build.sh')]+[
        HERE.parent/k for k in ('audit_pose.py','qualify.py','qualify_directions.py')]+[
        SOURCE/k for k in ('scene.sdf','review.json','inspect_source.py')]+[
        LIB,ODE,OLD,geometry.GARAGE,HERE.parents[2]/'src/scout_sim/scripts/check_sweep.py']
    return dict(source_sha256={str(p):sha(p) for p in sources},sites=sites,negative_4cm_west=control,
        order=list(STAGES),cases=cases(),friction=modes,friction_order=['axial_mu','rolling_mu','slip1','slip2'],
        wheel_order=NAMES,fields=FIELDS,hz=HZ,seed=12345,
        solver=dict(quickstep_iterations=120,extra_friction_iterations=0,sor=1.,warm_start=0.,
            inertia_reduction=False,gravity_m_s2=-9.81,ERP=.2,CFM=1.e-7,max_correcting_velocity_per_body=.1,global_row_cap='ODE default infinity',
            max_contacts_per_body=16,island_workers=0,quickstep_workers=0,base_mu=.8,
            material='pyramid, axial fdir1 projected onto contact, per-contact slip. '
                     'ISO controls change both friction and slip. No surface calibration.'),
        protocol=dict(initial_vertical_clearance_m=.015,settle_s=2.,static_hold_s=5.,moving_budget_end_s=16.,
            trial_end_s=18.,speed_m_s=.2,linear_acceleration_m_s2=.5,yaw_acceleration_rad_s2=1.,
            yaw_limit_rad_s=.35,control='heading P 1.5, lateral P -0.8 times gear. Decelerate when '
                 'the actual footprint crosses endpoint or at 16s. Zero-speed motor holds after braking.',
            core_y={'common':[43.94,44.06],'near':[45.40,45.52],'flat':[1.22,1.34]},
            criteria='Last 0.5 s of settling and last 0.5 s of braking: speed <=.01 m/s, angular speed '
                 '<=.03 rad/s, all 4 tyres mean normal load >1 N, settlement drift <=.02 m. '
                 'Entire moving stage: each wheel loaded >1 N on >=95% of ticks, uninterrupted unloaded '
                 'duration <=.10 s, chassis loaded penetration >1mm for <.25s and peak depth <5mm, '
                 'zero side contacts above 1N, |lateral| <=.10m, |heading error| <=15deg, '
                 '|pitch|<=25deg and |roll|<=20deg. Both core entry and exit reached under drive with '
                 'signed 3D speed along heading in [.18,.22] m/s throughout the 12cm core. '
                 'True endpoint crossed by 16s, after braking footprint rests 0 to .15m beyond endpoint, '
                 'no reversal over 1mm. Self-contained static tests use settle + drift and contact checks.'),
        scope='Offline physical model only. Real geometric trials, raw HT and prior cells are never simulator '
              'inputs. The two cores are assessed separately from full traversals. No turns or route injection.')


def initial(case,p):
    if case['section']=='flat':
        z,normal=0.,[0.,0.,1.]
    else:
        site=p['sites'][case['section']]
        e,=[q for q in site['extended_endpoints_and_core'] if q['y']==case['y0']]
        z,normal=e['z'],site['terrain_normal']
    yaw=case['heading']*math.pi/2.
    pitch=math.atan2(case['heading']*normal[1],normal[2])
    roll=math.atan2(-case['heading']*normal[0],math.hypot(normal[1],normal[2]))
    a,b,c=[math.cos(q/2) for q in (yaw,pitch,roll)]
    i,j,k=[math.sin(q/2) for q in (yaw,pitch,roll)]
    return np.array([case['x'],case['y0'],z,a*b*c+i*j*k,a*b*k-i*j*c,a*j*c+i*b*k,i*b*c-a*j*k,
                     case['heading'],case['gear'],abs(case['y1']-case['y0']),float(case['hold'])],dtype='d')


def run_one(lib,mesh,cfg,p,case):
    args=initial(case,p)
    ticks=HZ*(5 if case['hold'] else 18)
    values=np.empty((ticks,len(FIELDS)),dtype='d')
    fr=np.array(p['friction'][case['mode']],dtype='d')
    ok=lib.simulate(mesh,0 if case['section']=='flat' else len(mesh),cfg,args,fr,HZ,ticks,values,len(FIELDS))
    if ok:
        raise RuntimeError('numerical failure at '+case['name'])
    return values


def driver(folder,stage):
    if not __debug__:
        raise ValueError('assertions required')
    cfg,modes=checked_source()
    mesh=np.ascontiguousarray(geometry.load_mesh(geometry.GARAGE),dtype='d')
    if stage=='prepare':
        folder.mkdir(exist_ok=False)
        save(folder/'protocol.json',plan(mesh,modes))
        return
    p=json.loads((folder/'protocol.json').read_bytes())
    assert p==json.loads(json.dumps(plan(mesh,modes),allow_nan=False)), 'protocol drift'
    for earlier in STAGES[:STAGES.index(stage)]:
        old=json.loads((folder/(earlier+'_closed.json')).read_bytes())
        assert all(sha(folder/k)==h for k,h in old['raw_sha256'].items())
        if earlier=='controls':
            assert json.loads((folder/'controls_review.json').read_bytes())['all_passed'], 'control prerequisite'
    lib=ct.CDLL(str(LIB))
    mat=np.ctypeslib.ndpointer(dtype='d',flags='C_CONTIGUOUS')
    lib.simulate.argtypes=[mat,ct.c_int,mat,mat,mat,ct.c_int,ct.c_int,mat,ct.c_int]
    lib.simulate.restype=lib.init_reference.restype=ct.c_int
    lib.close_reference.restype=None
    assert lib.init_reference()
    try:
        raw={}
        for case in p['cases'][stage]:
            file=folder/(case['name']+'.npz')
            assert not file.exists()
            values=run_one(lib,mesh,cfg,p,case)
            with file.open('xb') as out:
                np.savez_compressed(out,readback=values,initial=initial(case,p),fields=FIELDS)
            raw[file.name]=sha(file)
            print(case['name'],values[-1,[11,12,13,9,10]],'threads',len(list(Path('/proc/self/task').iterdir())),flush=True)
        save(folder/(stage+'_closed.json'),dict(utc=datetime.now(timezone.utc).isoformat(),
            protocol_sha256=sha(folder/'protocol.json'),raw_sha256=raw,threads=len(list(Path('/proc/self/task').iterdir()))))
    finally:
        lib.close_reference()


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('stage',choices=['prepare',*STAGES])
    args=cli.parse_args()
    driver(args.folder,args.stage)
