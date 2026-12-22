"""Read and check native 1 ms trace, including any incomplete final command. No ROS."""
from pathlib import Path
import hashlib, json, math, os, subprocess, sys, tempfile
import numpy as np
HERE=Path(__file__).resolve().parent
G=HERE.parent
WS=G.parents[1]
E=WS/'evidence/garage'
P=E/'grade_transition_protocol_01'
NN=1_000_000
STEP=100*NN
WIRE=np.dtype([('code','<i8'),('ns','<i8'),('pose','<f8',6),('move','<f8',2)])
def need(v,s):
    if not v: raise ValueError(s)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def decode(blob,cpu=False):
    """Retain every ordered measured pose. Never substitute a commanded pose on failure."""
    tag=10 if cpu else 0
    n=len(blob)//WIRE.itemsize
    data=np.frombuffer(blob,dtype=WIRE,count=n)
    issues=[]; commands=[]; closed=0; ticks=[]; first_problem=None; offset=0
    def flag(why,row):
        issues.append({'row':row,'reason':why})
    if len(blob)%80:flag('partial_record',n)
    need(len(data) and data[0]['code']==tag and data[0]['ns']==0,'bad, absent or wrong-source initial record')
    need(np.isfinite(data[0]['pose']).all(),'initial pose invalid')
    ticks.append(data[0]['pose'])
    for row,r in enumerate(data[1:],1):
        kind=int(r['code'])-tag
        t=int(r['ns']);p=r['pose'];cmd=r['move']
        if not np.isfinite(p).all() or not np.isfinite(cmd).all():
            flag('nonfinite',row);break
        if kind==1 and offset==0 and t==closed*STEP:
            if np.max(np.abs(p-ticks[-1]))>2e-7:flag('boundary_start_mismatch',row);break
            if (cmd[0]*cmd[1]!=0 or abs(cmd[0])>.10000001 or abs(cmd[1])>math.pi/20+1e-8):
                flag('invalid_command',row);break
            commands.append(cmd);offset=1
        elif kind==2 and 1<=offset<=100 and t==len(ticks)*NN and not cmd.any():
            ticks.append(p);offset+=1
        elif kind==3 and offset==101 and t==(closed+1)*STEP and not cmd.any():
            if np.max(np.abs(p-ticks[-1]))>2e-7:flag('boundary_end_mismatch',row);break
            closed+=1;offset=0
        else:
            flag('unexpected_kind_or_time',row);break
    if offset:flag('unclosed_command',n)
    poses=np.asarray(ticks)
    stamps=np.arange(len(poses),dtype=np.int64)*NN
    commands=np.asarray(commands).reshape(-1,2)
    # Entries have already been checked one-by-one against this time grid.
    result=dict(source='cpu_contact_regression' if cpu else 'gazebo_entity_readback',
        trace_sha256=hashlib.sha256(blob).hexdigest(),bytes=len(blob),records=n,closed_frames=closed,
        command_count=len(commands),last_measured_ns=int(stamps[-1]),measured_steps=len(poses)-1,
        issues=issues,open_command_steps=offset-1 if offset else None)
    if len(poses)>1:
        a,b=poses[:-1],poses[1:]
        c=commands[np.arange(len(a))//100]/100
        # Contact.advance preserves heading increment and horizontal projection.
        # Height and tilt are computed from terrain, never extrapolated from the first normal.
        expected=np.c_[np.cos(a[:,5]),np.sin(a[:,5])]*(c[:,0]*np.cos(a[:,4]))[:,None]
        err=np.linalg.norm((b-a)[:,:2]-expected,axis=1)
        yaw=(b-a)[:,5]-c[:,1];angle=np.abs(np.arctan2(np.sin(yaw),np.cos(yaw)))
        pitchroll=np.max(abs((b-a)[:,3:5]),axis=1);z=abs((b-a)[:,2])
        bad=np.where((err>2e-7)|(angle>1e-7)|(pitchroll>=.01)|(z>=.003)|
             (abs(b[:,3])>math.radians(20))|(abs(b[:,4])>math.radians(25)))[0]
        if len(bad):flag('substep_motion_guard','tick_'+str(int(bad[0])+1))
        result.update(max_xy_error_m=float(err.max()),max_yaw_error_rad=float(angle.max()),
            max_roll_pitch_step_rad=float(pitchroll.max()),max_vertical_step_m=float(z.max()),
            pitch_range_rad=[float(poses[:,4].min()),float(poses[:,4].max())],
            roll_range_rad=[float(poses[:,3].min()),float(poses[:,3].max())])
    result['ok']=bool(not issues and closed>0)
    return result,poses,stamps,commands

def regression(folder):
    sys.path.insert(0,str(G))
    from audit_pose import load_mesh,GARAGE
    binary=HERE/'.build/isolated/contact_test'
    path=folder/'contact_cpu.bin'
    env=dict(os.environ,SCOUT_TRANSITION_TRACE=str(path))
    output=subprocess.run([str(binary)],env=env,input=load_mesh(GARAGE).astype('<f8').tobytes(),
                          capture_output=True,check=True)
    need(json.loads(output.stdout)==json.loads((E/'contact.json').read_bytes()),'regression changed')
    blob=path.read_bytes()
    result,poses,stamps,commands=decode(blob,cpu=True)
    need(result['ok'] and result['closed_frames']==120 and len(poses)==12001,'incomplete CPU control')
    need(np.allclose(commands,np.repeat([[.1,0],[0,-math.pi/20],[0,math.pi/20],[-.1,0]],
         [50,10,10,50],axis=0),atol=1e-15,rtol=0),'control sequence mismatch')
    checks={}
    for key,v in [('truncated',blob[:-1]),('dropped_ms',blob[:240]+blob[320:]),
                  ('repeated_ms',blob[:320]+blob[240:]),('no_commit',blob[:-80])]:
        report=decode(v,cpu=True)[0]
        need(not report['ok'],key);checks[key]=report['issues']
    try: decode(blob)
    except ValueError: checks['cpu_as_gazebo']='refused'
    else: raise AssertionError('wrong source accepted')
    result.update(negative_checks=checks,reference=json.loads(output.stdout),binary_sha256=sha(binary),
                  reference_sha256=sha(E/'contact.json'),byte_identical_summary=output.stdout==(E/'contact.json').read_bytes())
    with (folder/'contact_cpu.npz.tmp').open('xb') as out:
        np.savez(out,poses=poses,stamps=stamps,commands=commands)
    os.link(folder/'contact_cpu.npz.tmp',folder/'contact_cpu.npz')
    (folder/'contact_cpu.npz.tmp').unlink()
    result['arrays_sha256']=sha(folder/'contact_cpu.npz')
    with (folder/'contact_cpu.json').open('x') as out:
        json.dump(result,out,indent=2,allow_nan=False);out.write('\n')
    return result
if __name__=='__main__':
    import argparse
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--cpu-regression',type=Path,required=True)
    folder=cli.parse_args().cpu_regression.resolve()
    print(json.dumps(regression(folder),ensure_ascii=False,indent=2,allow_nan=False))
