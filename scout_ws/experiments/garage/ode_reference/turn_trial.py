#!/usr/bin/env python3
"""Independent CPU ODE replay of authorized increments. Never starts ROS or reads a live graph."""
from trial import (np,ct,math,json,sha,save,geometry,HERE,E,SOURCE,ODE,FIELDS,HZ,
                   argparse,Path,checked_source,initial,datetime,timezone,os)
from build_turn import LIB,CPP,generate
from turn_control import Controller,Feedback

ORIGINAL=E/'turn32x24_01'
PREVIOUS=E/'ode_02/protocol.json'
RAW={'trajectory.jsonl':'17e40edda713c1d08235527002d996aa63beacead61dc306c61111afff508671',
     'navigation.jsonl':'1922e34b984fabe298dfb0c6009f633ae7f4427743fdd9330792c57b3b7a0ace'}
KEYS=('signed_m','turn_rad','source_version','source_plan_ns','nav_ack_ns')
ORDER=[mode+'_'+policy for mode in ('sdf','iso04','iso08') for policy in ('clock','follow')]
BLOCK=24
SETTLE=20
HOLD=40
BUDGET=1200


def threads():
    return len(list(Path('/proc/self/task').iterdir()))


def derive():
    for name,h in RAW.items():
        assert sha(ORIGINAL/name)==h
    rows=[json.loads(x) for x in (ORIGINAL/'trajectory.jsonl').read_bytes().splitlines()]
    msgs=[json.loads(x) for x in (ORIGINAL/'navigation.jsonl').read_bytes().splitlines()]
    nav=[x['result'] for x in msgs if x['topic']=='navigation_status']
    paths=[x for x in msgs if x['topic']=='path']
    assert len(rows)==len(nav)==len(paths)==95
    assert rows[0]['signed_m']==rows[0]['turn_rad']==0. and nav[-1]['at_final_goal']
    out=[]
    for v,(r,n,p) in enumerate(zip(rows[1:],nav,paths),1):
        ts=v*100000000
        assert ts==p['stamp_ns']==n['stamp_ns']==n['plan_ns']==n['map_ns']==r['source_plan_ns']==r['nav_ack_ns']
        assert n['ok'] and n['version']==r['source_version']==v and p['poses']==n['path_poses']>0
        assert r['stamp_ns']==ts+100000000 and r['state']=='tracking'
        assert r['signed_m']>=0 and ((r['signed_m']==0.)!=(r['turn_rad']==0.))
        out.append({k:r[k] for k in KEYS})
    return out


def spec():
    assert sha(PREVIOUS)=='883087c7bfe6af897a3f9268dcb5344e0fe376711b9c04da3dc5d4acce3966f5'
    p=json.loads(PREVIOUS.read_bytes())
    assert CPP.read_text()==generate()
    files=[HERE/k for k in ('build_turn.py','turn_trial.py','turn_control.py','turn_geometry.py',
        'trial.py','geometry.py','dynamics.cpp')]+[LIB,CPP,ODE,geometry.GARAGE,PREVIOUS,
        SOURCE/'scene.sdf',SOURCE/'review.json',SOURCE/'inspect_source.py']+[
        HERE.parent/k for k in ('qualify_turn.py','qualify.py','qualify_directions.py','audit_pose.py')]
    hashes={str(k):sha(k) for k in files}
    assert all(p['source_sha256'].get(k,h)==h for k,h in hashes.items())
    cfg,fr=checked_source()
    assert p['friction']==fr and p['fields']==FIELDS and p['hz']==HZ
    limits=dict(json.loads((SOURCE/'review.json').read_bytes())['old_controller_fields'])
    for field,val in [('max_linear_velocity',.5),('max_angular_velocity',.5),('min_linear_velocity',-.5),
                     ('min_angular_velocity',-.5),('max_linear_acceleration',.5),('max_angular_acceleration',1.),
                     ('wheel_separation',.58306),('wheel_radius',.16459)]:
        assert float(limits[field])==val
    return cfg,fr,hashes,p


def prepare(folder):
    from qualify_turn import qualify,GOAL,YAW
    commands=derive()
    _,fr,hashes,p=spec()
    mesh=geometry.load_mesh(geometry.GARAGE)
    site=qualify(mesh,GOAL)
    assert site['ok'] and YAW==math.pi/2
    x,y,z=site['start']['native_xyz_m']
    assert [x,y]==[40.,39.]
    start=initial(dict(section='turn',heading=1,gear=1,x=x,y0=y,y1=y,hold=False),
        dict(sites={'turn':dict(terrain_normal=site['deck_normal'],
        extended_endpoints_and_core=[dict(y=y,z=z)])}))[:7]
    folder.mkdir(exist_ok=False)
    save(folder/'commands.json',commands)
    save(folder/'protocol.json',dict(utc=datetime.now(timezone.utc).isoformat(),source_sha256=hashes,
        input_files=RAW,commands_sha256=sha(folder/'commands.json'),initial_xyz_wxyz=start.tolist(),
        initial_yaw=YAW,order=ORDER,friction=fr,solver=p['solver'],fields=FIELDS,hz=HZ,seed=12345,
        previous_protocol_sha256=sha(PREVIOUS),settle_s=2.,drive_budget_s=120.,zero_request_tail_s=4.,
        input='Only the current signed 3D distance or yaw increment is passed at a time. '
              '94 authorized increments from turn32x24_01. Cumulative reference starts at spawn. '
              'No old attitudes, coordinates, future commands, HT, target or terrain in the controller.',
        timestamp='100 ms command periods after 2 s of settling. Each request is held for 24 solved ticks. '
            'Feedback = last solved footprint local XY, yaw and pitch. No odometry noise model. '
            'All three friction choices are frozen, with sdf primary. ISO also changes slip.',
        constraints='Four hinge-only velocity motors. Source limits |v|,|w|<=.5 m/s,rad/s. '
            '|dv/dt|<=.5,|dw/dt|<=1 per second, 30 rad/s, 80 Nm per motor. No chassis commands.',
        policy={'clock':'Use d/.1, angle/.1 at source period, before speed and slew limits. No pose correction.',
            'follow':'Consume one increment when remaining forward projection <=8mm or absolute pivot error '
                '<= .015 rad, at least one block per command. Desired XY integrates d*cos(last pitch) '
                'at cumulative commanded yaw. P gains forward=3, yaw=2.5, left error=2 on translations. '
                'Limit forward to [0,.2] and yaw rate to +/-.35. Pure pivot has zero linear request. '
                'An increment completion does not imply acceptable cross-track or final tracking.'},
        guards='At each 100 ms block, stop requesting motion on any load >1N on steep surfaces, '
          'chassis penetration >=5mm, |roll|>20deg, |pitch|>25deg, range>6m, or follow only '
          'distance to the current cumulative reference >.50m. After stop or exhaustion record 4s.',
        tracking_criteria='No guard or timeout, 94 completed commands. Max XY error <=.10m and '
           'max absolute yaw error <=5deg at matched increment ends vs archived readback. Same XY/yaw '
           'bounds at final stop, plus no more than .02m drift during last 2s. Only clock has matched time. '
           'Report separately the old <1e-5m and <1e-5rad pose comparisons. No navigation verdict.',
        contact_criteria='Final 0.5s of settling and final 0.5s of run speed <=.01m/s, angular speed <=.03rad/s, '
           'all four average loads >1N. Settling XY drift <=.02m. After settling each wheel loaded >1N '
           '>=95% of ticks, uninterrupted <=1N time <=.1s, chassis loaded penetration >1mm for <.25s '
           'and peak depth <5mm. Steep-surface load <=1N. |pitch|<=25deg, |roll|<=20deg.',
        geometry_criteria='Separate native geometry verdict using logged chassis pose, measured wheel centres '
           'and axes, full width and continuous conservative swept envelope via turn_geometry.audit. '
           'Reference feasibility requires tracking AND contact AND geometry. HT is never re-used as a sensor.',
        command_count=len(commands),over_limits_before_slew=dict(
            linear=sum(abs(c['signed_m'])>.05 for c in commands),angular=sum(abs(c['turn_rad'])>.05 for c in commands))))
    print(sha(folder/'protocol.json'))


def feedback(row,start):
    return Feedback(float(row[11]-start[0]),float(row[12]-start[1]),float(row[10]),float(row[9]))


def hazard(block,start):
    wheel=block[:,28:].reshape(-1,4,18)
    if max(block[:,27].max(),wheel[:,:,3].max())>1.:
        return 'steep_load'
    if block[:,26].max()>=.005:
        return 'chassis_depth'
    if (abs(block[:,8]).max()>math.radians(20.) or abs(block[:,9]).max()>math.radians(25.)):
        return 'tilt'
    if np.linalg.norm(block[:,11:13]-start[:2],axis=1).max()>6.:
        return 'radius'
    return None


def one(lib,mesh,cfg,start,fr,heading,commands,mode):
    c=Controller(mode,heading)
    rig=lib.create_turn(mesh,len(mesh),cfg,start)
    if not rig:
        raise RuntimeError('cannot initialize ODE rig')
    log=[]
    samples=[]
    reason=None
    index=0
    try:
        def advance(v,w,stage,version=None):
            block=np.empty((BLOCK,100),dtype='d')
            if lib.advance_turn(rig,cfg,fr,v,w,int(stage=='drive'),int(index==len(commands)),block):
                raise RuntimeError('integration error')
            assert np.isfinite(block[:,:28]).all()
            log.append(dict(block=len(log)+1,stage=stage,version=version,requested_v=v,
                requested_w=w,finished=False,feedback_tick=BLOCK*len(log)))
            samples.append(block)
            return feedback(block[-1],start),hazard(block,start)
        for _ in range(SETTLE):
            obs,alarm=advance(0.,0.,'settle')
            reason=reason or alarm
        for _ in range(BUDGET):
            if reason or index==len(commands):
                break
            if not c.busy:
                current=commands[index]
                c.accept(current['signed_m'],current['turn_rad'],obs)
            v,w=c.command(obs)
            obs,reason=advance(v,w,'drive',index+1)
            err=c.errors(obs)
            if mode=='follow' and math.hypot(*err[:2])>.50:
                reason=reason or 'reference_deviation'
            done=c.completed(obs)
            log[-1].update(finished=done,error_after=list(err),reference_xy_yaw=[c.x,c.y,c.yaw])
            index+=int(done)
        if index<len(commands) and not reason:
            reason='timeout'
        for _ in range(HOLD):
            obs,alarm=advance(0.,0.,'brake')
            reason=reason or alarm
    finally:
        lib.destroy_turn(rig)
    return np.concatenate(samples),dict(command_ends=index,stop_reason=reason or 'all_issued',log=log)


def run(folder):
    assert os.nice(0)>=10 and threads()==1, 'use nice -n 15, single-threaded'
    cfg,fr,hashes,_=spec()
    p=json.loads((folder/'protocol.json').read_bytes())
    assert p['source_sha256']==hashes and p['friction']==fr and p['order']==ORDER
    assert sha(folder/'commands.json')==p['commands_sha256']
    commands=json.loads((folder/'commands.json').read_bytes())
    assert len(commands)==94 and all(tuple(c)==KEYS for c in commands)
    mesh=np.ascontiguousarray(geometry.load_mesh(geometry.GARAGE),dtype='d')
    start=np.array(p['initial_xyz_wxyz'],dtype='d')
    lib=ct.CDLL(str(LIB))
    mat=np.ctypeslib.ndpointer(dtype='d',flags='C_CONTIGUOUS')
    lib.init_reference.restype=ct.c_int
    lib.close_reference.restype=None
    lib.create_turn.argtypes=[mat,ct.c_int,mat,mat]
    lib.create_turn.restype=ct.c_void_p
    lib.destroy_turn.argtypes=[ct.c_void_p]
    lib.destroy_turn.restype=None
    lib.advance_turn.argtypes=[ct.c_void_p,mat,mat,ct.c_double,ct.c_double,ct.c_int,ct.c_int,mat]
    lib.advance_turn.restype=ct.c_int
    assert lib.init_reference()
    try:
        for name in ORDER:
            a=folder/(name+'.npz')
            b=folder/(name+'.json')
            if a.exists() or b.exists():
                old=json.loads(b.read_bytes())
                assert old['raw_sha256']==sha(a) and old['protocol_sha256']==sha(folder/'protocol.json')
                continue
            with (folder/(name+'.started')).open('x') as f:
                f.write(datetime.now(timezone.utc).isoformat()+'\n')
            material,policy=name.split('_')
            raw,log=one(lib,mesh,cfg,start,np.array(fr[material],dtype='d'),p['initial_yaw'],commands,policy)
            with a.open('xb') as f:
                np.savez_compressed(f,readback=raw,fields=FIELDS,initial=start)
            assert threads()==1
            save(b,dict(name=name,protocol_sha256=sha(folder/'protocol.json'),raw_sha256=sha(a),
                utc=datetime.now(timezone.utc).isoformat(),threads=threads(),nice=os.nice(0),**log))
            print(name,log['stop_reason'],log['command_ends'],raw[-1,[0,11,12,13,10]],flush=True)
    finally:
        lib.close_reference()


if __name__=='__main__':
    if not __debug__:
        raise ValueError('assertions required')
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('stage',choices=['prepare','run'])
    args=parser.parse_args()
    (prepare if args.stage=='prepare' else run)(args.folder)
