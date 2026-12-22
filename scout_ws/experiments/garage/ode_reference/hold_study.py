#!/usr/bin/env python3
"""Zero-request only. Fixed 2x2 tyre study on the native deck. No trajectory or HT inputs."""
from trial import np,ct,os,json,math,sha,save,Path,HERE,E,FIELDS,HZ,geometry,argparse,datetime,timezone
from turn_trial import spec,threads,LIB,BLOCK
from qualify_turn import qualify,GOAL,YAW,orientation

BASE=E/'ode_turn_02/protocol.json'
PRE='4d9f33668ad6deba50e7a5abed3b41b8e1fe2f0278da0351d35ca5318829d854'
MATERIALS=['sdf','zero','iso08','slip08']
STATIONS=['along','across','terminal']
CASES=[m+'_'+s for s in STATIONS for m in MATERIALS]


def checked():
    assert sha(BASE)==PRE
    p=json.loads(BASE.read_bytes())
    cfg,fr,hashes,_=spec()
    assert hashes==p['source_sha256'] and p['order'][:8]==CASES[:8]
    fr['zero']=[.1,.8,0.,0.]
    fr['slip08']=[.8,.8,.03,0.]
    assert fr==p['friction']
    return cfg,p,fr


def prepare(folder):
    _,p,fr=checked()
    mesh=geometry.load_mesh(geometry.GARAGE)
    deck=qualify(mesh,GOAL)
    assert deck['ok']
    starts=dict(along=p['initial_along'],across=p['initial_across'],
         terminal=deck['end']['native_xyz_m']+p['initial_across'][3:])
    assert math.dist(starts['terminal'][:2],[43.2,41.4])<1.e-10
    angles=deck['end']['roll_pitch_yaw_deg']
    roll,pitch=orientation(np.array(deck['deck_normal']),0.)
    assert math.dist(angles,[math.degrees(roll),math.degrees(pitch),0.])<1.e-6
    folder.mkdir(exist_ok=False)
    save(folder/'protocol.json',dict(utc=datetime.now(timezone.utc).isoformat(),prior_design_sha256=PRE,
        module_sha256=sha(Path(__file__)),source_sha256=p['source_sha256'],order=CASES,
        friction={k:fr[k] for k in MATERIALS},initial_xyz_wxyz=starts,seed=12345,hz=HZ,fields=FIELDS,
        clearance_m=.015,stationary_duration_s=6.,settle_window_s=[0.,2.],hold_window_s=[2.,6.],
        trajectory_commands=0,wheel_target_rad_s=0.,contact_criteria=p['contact_criteria'],
        drift_criterion='Max XY displacement in last 2s relative to t=4s <=.020 m.',
        static_geometry='Apply swept envelope, full tread and chassis checks to actual trajectory. '
          'For each of three spawns test its own declared initial XY and yaw and a normal offset '
          'less than the same 2 cm tolerance. Report separately the generic +Y start check. '
          'Subsequent departures from the old area are reported and verified against the full DAE.',
        scope='Before execution, retain all eight original zero-request controls and defer all four moving '
          'arms per coordination. Add the original single target in +X as a fixed terminal post-hoc '
          'comparison for the archived last forward edge. For A and terminal only the fixed spawn and '
          'native surface geometry initialize an independent world. No route, command, odometry or HT '
          'is consumed. No inference that a forward gate measures static brake or lateral hold.',
        hypotheses='Within each heading and site compare a single change of slip1 (.03 vs 0) at fixed '
          'axial mu (.1, .8), and of axial mu at fixed slip1. Rolling mu=.8 with slip2=0. Compare +Y vs +X '
          'at A only, and compare the two +X sites to check spatial consistency. All cases reported.'))
    print(sha(folder/'protocol.json'))


def run(folder):
    assert os.nice(0)>=10 and threads()==1
    cfg,p,fr=checked()
    lock=folder/'protocol.json'
    q=json.loads(lock.read_bytes())
    assert q['order']==CASES and q['module_sha256']==sha(Path(__file__))
    assert q['source_sha256']==p['source_sha256'] and all(q['friction'][k]==fr[k] for k in MATERIALS)
    mesh=np.ascontiguousarray(geometry.load_mesh(geometry.GARAGE),dtype='d')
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
        for name in CASES:
            out=folder/(name+'.npz')
            rec=folder/(name+'.json')
            if out.exists() or rec.exists():
                old=json.loads(rec.read_bytes())
                assert old['raw_sha256']==sha(out) and old['protocol_sha256']==sha(lock)
                continue
            with (folder/(name+'.started')).open('x') as f:
                f.write(datetime.now(timezone.utc).isoformat()+'\n')
            material,site=name.split('_')
            start=np.array(q['initial_xyz_wxyz'][site],dtype='d')
            contact=np.array(fr[material],dtype='d')
            a=np.empty((HZ*6,100),dtype='d')
            rig=lib.create_turn(mesh,len(mesh),cfg,start)
            if not rig:
                raise RuntimeError('rig creation failed')
            try:
                for step in range(0,len(a),BLOCK):
                    if lib.advance_turn(rig,cfg,contact,0.,0.,0,0,a[step:step+BLOCK]):
                        raise RuntimeError('zero-request integration failed')
            finally:
                lib.destroy_turn(rig)
            assert np.isfinite(a[:,:28]).all() and not np.any(a[:,20:24])
            assert not np.any(a[:,28:].reshape(-1,4,18)[:,:,4]) and threads()==1
            with out.open('xb') as f:
                np.savez_compressed(f,readback=a,fields=FIELDS,initial=start)
            save(rec,dict(name=name,raw_sha256=sha(out),protocol_sha256=sha(lock),threads=threads(),
                          utc=datetime.now(timezone.utc).isoformat(),nice=os.nice(0)))
            print(name,a[-1,11:13]-a[2*HZ-1,11:13],np.linalg.norm(a[-1,14:17]),flush=True)
    finally:
        lib.close_reference()


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('assertions required')
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('stage',choices=['prepare','run'])
    args=parser.parse_args()
    (prepare if args.stage=='prepare' else run)(args.folder)
