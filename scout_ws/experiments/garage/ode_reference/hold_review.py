#!/usr/bin/env python3
"""Independent post-run review of static holds and the original final edge. No ROS, HT replay or ODE."""
import gzip
import hashlib
import struct
from hold_study import (np,math,json,Path,sha,save,geometry,E,HZ,FIELDS,CASES,MATERIALS,STATIONS,
                        BASE,PRE,argparse)
import turn_geometry
from review import longest

RUN=E/'turn32x24_01'
OBS=E/'turn_protocol_01/independent'
CAP=Path('/mnt/data/scout_research_20261219/garage/turn32x24_01')
PROTOCOL='6531edde81c84bf77d6eab9f8bca906d79e49d5dc530af4829894468e36d08b8'


def read(path):
    return json.loads(path.read_bytes())


def cdr_grid(data):
    """Little-endian CDR reader for the exact, unshifted 241 x 241 archive format."""
    assert data[:4]==b'\x00\x01\x00\x00'
    i=4
    def take(fmt):
        nonlocal i
        align=min(8,struct.calcsize('<'+fmt[-1]))
        i+=(-(i-4))%align
        vals=struct.unpack_from('<'+fmt,data,i)
        i+=struct.calcsize('<'+fmt)
        return vals
    def word():
        return take('I')[0]
    def text():
        nonlocal i
        size=word()
        assert 0<size<64 and data[i+size-1]==0
        key=data[i:i+size-1].decode('ascii')
        i+=size
        return key
    sec,ns=take('iI')
    assert text()=='map'
    res,lx,ly,cx,cy,z,qx,qy,qz,qw=take('10d')
    assert res==.04 and lx==ly==9.64 and z==qx==qy==qz==0. and qw==1.
    names=[text() for _ in range(word())]
    assert names==['h','ph','me','v','ob','hard','fresh','expired']+['s'+str(k) for k in range(8)]+[
        'slope_x','slope_y','residual','plane_valid']
    assert [text() for _ in range(word())]==['h'] and word()==len(names)
    layers={}
    for name in names:
        assert word()==2 and text()=='column_index' and take('II')==(241,241**2)
        assert text()=='row_index' and take('II')==(241,241) and word()==0 and word()==241**2
        layers[name]=np.frombuffer(data,dtype='<f4',offset=i,count=241**2).reshape(241,241).T
        i+=241**2*4
    assert take('HH')==(0,0) and i==len(data)
    return sec*10**9+ns,(round(cx/res),round(cy/res)),layers


def original_edge(terminal):
    files=[OBS/k for k in ('raw_scores.json','plan_gates.json','navigation.json','native.json')]+[
       RUN/k for k in ('trajectory.jsonl','navigation.jsonl','beams.json','sweep.json')]+[CAP/'records.jsonl']
    paths={str(f):sha(f) for f in files}
    assert sha(OBS/'raw_scores.json')=='225c7c8359758df9e2c93d3bd14427bfb733789b22a6ceeead952a06eb86025a'
    assert sha(OBS/'plan_gates.json')=='ac832ee14a7eaa222523eacf93b7632fd9f112609c88164a232ebc81f3ac2da2'
    scores=read(OBS/'raw_scores.json')['result']
    receipt=read(OBS/'plan_gates.json')['frames']
    checks=[read(RUN/f) for f in ('beams.json','sweep.json')]
    assert all(c['ok'] and c['mesh_sha256']==geometry.GARAGE_HASH and
        c['trajectory_sha256']==sha(RUN/'trajectory.jsonl') for c in checks)
    assert sha(CAP/'records.jsonl')==scores['input_sha256']['capture/records.jsonl']
    assert sha(RUN/'trajectory.jsonl')==scores['input_sha256']['trajectory.jsonl']
    rows=[json.loads(x) for x in (RUN/'trajectory.jsonl').read_bytes().splitlines()]
    assert len(rows)==95 and math.dist([rows[-1][k] for k in ('x','y','z')],terminal[:3])<1.e-9
    assert abs(rows[-1]['yaw'])<1.e-9 and abs(rows[-1]['roll']-rows[-2]['roll'])<1.e-9
    messages=[json.loads(x) for x in (RUN/'navigation.jsonl').read_bytes().splitlines()]
    journal=[json.loads(x) for x in (CAP/'records.jsonl').read_bytes().splitlines()]
    frames=[]
    for v in (94,95):
        r=rows[v-1]
        gate=receipt[v-1]
        raw=scores['frames'][v-1]
        ts=v*10**8
        j,=[k for k in journal if k['version']==v and k['topic']=='ht']
        expected,=[k for k in messages if k['topic']=='ht' and k['stamp_ns']==ts]
        nav,=[k['result'] for k in messages if k['topic']=='navigation_status' and k['result']['version']==v]
        f=CAP/j['file']
        packed=f.read_bytes()
        cdr=gzip.decompress(packed)
        paths[str(f)]=sha(f)
        assert sha(f)==j['gzip_sha256']==raw['transport']['gzip_sha256']
        assert hashlib.sha256(cdr).hexdigest()==j['cdr_sha256']==expected['ht_sha256']==gate['cdr_sha256']['ht']
        stamp,centre,layers=cdr_grid(cdr)
        assert stamp==ts==r['stamp_ns']==j['stamp_ns']==nav['plan_ns'] and list(centre)==raw['grid_centre_ij']
        assert gate['mismatches']=={} and not gate['gate_errors'] and nav['ok']
        assert nav['prior_gates']==nav['executed_prior_cells']==nav['swept_prior_cells']==0
        assert not nav['swept_hard_cells'] and not nav['swept_unsupported_cells']
        # Independent rectangular footprint at yaw 0, plus 4 cm translation for the swept edge.
        # 0.485 m and 0.37 m half extents intersect +/-12 and +/-9 lattice offsets.
        i0=79 if v==94 else 80
        lo=centre[0]+120-(80+12)
        hi=centre[0]+120-(i0-12)+1
        box=(slice(lo,hi),slice(111,130))
        masks={k:int(np.count_nonzero(layers[k][box]>.5)) for k in ('me','v','ob','hard','ph')}
        assert masks['me']==masks['v']==masks['ph']==raw['raw_body']['cells']==(494 if v==94 else 475)
        assert masks['ob']==masks['hard']==0
        fronts=[]
        for reader in raw['candidate_readers']:
            i,jj=reader['front_ij']
            x,y=centre[0]+120-i,centre[1]+120-jj
            assert reader['channel']=='s0' and reader['threshold']==.5
            score=float(layers['s0'][x,y])
            assert score==reader['raw_score'] and score>=.5 and not reader['both_cells_in_fixed_disk']
            fronts.append(dict(front_ij=[i,jj],centre_ij=reader['centre_ij'],channel='s0',score=score,
                front_h_m=float(layers['h'][x,y]),slope_xy=[float(layers[k][x,y]) for k in ('slope_x','slope_y')]))
        if v==94:
            assert gate['word']=='F' and nav['scored_gates']==len(fronts)==2
            assert [r['front_ij'] for r in fronts]==[[91,60],[92,60]]
            assert abs(min(r['score'] for r in fronts)-.5-nav['gate_margin'])<1.e-10
        else:
            assert gate['word']=='' and nav['at_final_goal'] and not fronts and not nav['scored_gates']
        assert len(r['beams'])==9
        frames.append(dict(v=v,ns=ts,ht_cdr_sha256=expected['ht_sha256'],world_xyz_rpy=[r[k] for k in
            ('x','y','z','roll','pitch','yaw')],points_count=r['points'],cloud_sha256=r['cloud_sha256'],
            samples_in_trajectory=len(r['beams']),body=masks,scored_gates=nav['scored_gates'],
            prior_gates=nav['prior_gates'],swept_prior=nav['swept_prior_cells'],
            word=gate['word'],fronts=fronts,at_final_goal=nav['at_final_goal']))
    return dict(frames=frames,sources_sha256=paths,beam_spot_check=checks[0],
        scope='One archived forward edge. CDR decoding verifies both front scores, raw footprint '
          'masks and previous replayed gate receipts. The terminal observation has zero movement gates. '
          'Full original point clouds were not retained. Beam samples and cloud digests cannot re-run '
          'perception. Independent holds have the same initial terrain and nominal centre as the old '
          'endpoint but no sensor, no old HT, and no pose resets. No static-hold label is in the old HT.')


def inspect(folder,p,mesh,name):
    material,site=name.split('_')
    file=folder/(name+'.npz')
    ledger=folder/(name+'.json')
    m=read(ledger)
    assert m['name']==name and m['protocol_sha256']==PROTOCOL and m['raw_sha256']==sha(file)
    assert m['threads']==1 and m['nice']>=10
    archive=np.load(file,allow_pickle=False)
    a=archive['readback']
    start=np.array(p['initial_xyz_wxyz'][site])
    assert np.array_equal(start,archive['initial']) and archive['fields'].tolist()==FIELDS
    assert a.shape==(HZ*6,100) and np.max(abs(a[:,0]-np.arange(1,len(a)+1)/HZ))<1.e-12
    w=a[:,28:].reshape(-1,4,18)
    assert np.isfinite(a[:,:28]).all() and np.isfinite(w[:,:,:8]).all() and np.isfinite(w[:,:,10:]).all()
    assert np.all(np.isfinite(w[:,:,8:10])==(w[:,:,1:2]>1.))
    assert np.max(abs(np.linalg.norm(a[:,4:8],axis=1)-1.))<1.e-8
    assert not np.any(a[:,20:24]) and not np.any(w[:,:,4])
    pos=a[:,11:14]
    vel=np.linalg.norm(a[:,14:17],axis=1)
    spin=np.linalg.norm(a[:,17:20],axis=1)
    t=a[:,0]
    settled=(t>1.5)&(t<=2.)
    final=t>5.5
    hold=t>2.
    loads=w[:,:,1]
    fraction=(loads[hold]>1.).mean(0)
    low=[longest(col<=1.) for col in loads[hold].T]
    def still(mask):
        return bool(np.max(vel[mask])<=.01 and np.max(spin[mask])<=.03 and np.all(loads[mask].mean(0)>1.))
    initial_drift=float(np.linalg.norm(pos[~hold,:2]-start[:2],axis=1).max())
    last_drift=float(np.linalg.norm(pos[4*HZ-1:,:2]-pos[4*HZ-1,:2],axis=1).max())
    body_s=float(np.count_nonzero((a[:,25]>1.)&(a[:,26]>.001)))/HZ
    checks=dict(settled=still(settled),start_drift=initial_drift<=.020,stopped=still(final),
        loaded=bool(fraction.min()>=.95 and max(low)<=.1),chassis=bool(np.max(a[:,26])<.005 and body_s<.25),
        steep=bool(max(a[:,27].max(),w[:,:,3].max())<=1.),
        tilt=bool(np.max(abs(a[:,8]))<=math.radians(20) and np.max(abs(a[:,9]))<=math.radians(25)),
        last_2s_drift=last_drift<=.020)
    trace=[dict(t=r[0],x=r[1],y=r[2],z=r[3],roll=r[8],pitch=r[9],yaw=r[10],
        wheel_centres=wheel[:,10:13],wheel_axes=wheel[:,13:16]) for r,wheel in zip(a,w)]
    g=turn_geometry.audit(mesh,trace)
    # Preserve the generic first-turn spawn rejection when the registered trial is at a different pose.
    raw=g['checks'].copy()
    generic=raw.pop('original_deck_and_spawn')
    assert generic==(site=='along')
    xerr=math.dist(pos[0,:2],start[:2])
    yerr=math.degrees(abs(math.remainder(a[0,10]-(math.pi/2 if site=='along' else 0.),math.tau)))
    normal=geometry.rotation([*pos[0],*a[0,8:11]])[:,2]
    zerr=abs(float((pos[0]-start[:3])@normal))
    raw['registered_start']=xerr<=.0005 and yerr<=.1 and zerr<=.02
    diff=pos[-1]-pos[2*HZ-1]
    h=math.pi/2 if site=='along' else 0.
    forward,left=diff[0]*math.cos(h)+diff[1]*math.sin(h),diff[1]*math.cos(h)-diff[0]*math.sin(h)
    return dict(name=name,material=material,site=site,friction=p['friction'][material],ticks=len(t),
        raw_sha256=sha(file),ledger_sha256=sha(ledger),zero_motor_targets=True,all_checkpoints=checks,
        unmet=[k for k,v in checks.items() if not v],held=all(checks.values()),
        registered_geometry=raw,geometry_passed=all(raw.values()),original_turn_geometry=g,
        registered_foot_error_xy_yawdeg_normal=[xerr,yerr,zerr],
        initial_drift_m=initial_drift,max_drift_last_2s_m=last_drift,displacement_2_to_6s_xyz_m=diff.tolist(),
        hold_delta_along_left_m=[float(forward),float(left)],
        drift_2_to_6s_m=float(np.linalg.norm(diff[:2])),final_foot_xyz_m=pos[-1].tolist(),
        final_rpy_deg=np.degrees(a[-1,8:11]).tolist(),terminal_max_speed_m_s=float(vel[final].max()),
        terminal_max_spin_rad_s=float(spin[final].max()),terminal_mean_contacts_per_wheel=w[final,:,0].mean(0).tolist(),
        terminal_mean_load_N=loads[final].mean(0).tolist(),terminal_steep_peak_N=float(max(a[final,27].max(),w[final,:,3].max())),
        peak_body_depth_m=float(a[:,26].max()),peak_steep_N=float(max(a[:,27].max(),w[:,:,3].max())),
        min_loaded_fraction=float(fraction.min()),max_low_load_s=max(low),
        hold_abs_rate_peak_rad_s=float(abs(w[hold,:,6]).max()),hold_abs_torque_peak_Nm=float(abs(w[hold,:,7]).max()),
        hold_abs_axial_slip_mean_m_s=float(np.nanmean(abs(w[hold,:,9]))),
        hold_abs_longitudinal_slip_mean_m_s=float(np.nanmean(abs(w[hold,:,8]))))


def audit(folder):
    assert sha(folder/'protocol.json')==PROTOCOL and sha(BASE)==PRE
    p=read(folder/'protocol.json')
    assert p['module_sha256']==sha(Path(__file__).with_name('hold_study.py'))
    assert all(sha(Path(k))==v for k,v in p['source_sha256'].items())
    assert p['order']==CASES
    mesh=geometry.load_mesh(geometry.GARAGE)
    cases=[inspect(folder,p,mesh,n) for n in CASES]
    lookup={r['name']:r for r in cases}
    contrasts=[]
    for site in STATIONS:
        for a,b,changed in [('sdf','zero','slip1'),('slip08','iso08','slip1'),
                            ('sdf','slip08','mu1'),('zero','iso08','mu1')]:
            x,y=lookup[a+'_'+site],lookup[b+'_'+site]
            assert [k for k,(c,d) in enumerate(zip(x['friction'],y['friction'])) if c!=d]==[2 if changed=='slip1' else 0]
            contrasts.append(dict(site=site,first=a,second=b,changed=changed,
                second_minus_first_drift_m=y['drift_2_to_6s_m']-x['drift_2_to_6s_m'],
                held=[x['held'],y['held']]))
    paired={k:lookup[k+'_terminal']['drift_2_to_6s_m']-lookup[k+'_across']['drift_2_to_6s_m'] for k in MATERIALS}
    return dict(protocol_sha256=PROTOCOL,auditor_sha256=sha(Path(__file__)),
        edge=original_edge(p['initial_xyz_wxyz']['terminal']),rows=cases,contrasts=contrasts,
        matched_cross_slope_sites_terminal_minus_A_m=paired,held=sum(r['held'] for r in cases),
        geometry_clear=sum(r['geometry_passed'] for r in cases),observed_ticks=sum(r['ticks'] for r in cases),
        scope='All 12 static worlds use zero requests for 6 seconds. First 2s are retained even if settling '
          'failed. Compare t=2 to t=6 in every arm without resetting position. Measure the last 2s gate '
          'relative to t=4. The site comparison is same source plane, not independent terrain samples. '
          'This model has directional per-contact slip and no measured material or real-vehicle labels.')


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('assertions required')
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    summary=audit(args.folder)
    for r in summary['rows']:
        print(r['name'],r['held'],r['geometry_passed'],r['unmet'],r['drift_2_to_6s_m'])
    save(args.output,summary)
