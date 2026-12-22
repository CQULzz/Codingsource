#!/usr/bin/env python3
"""Single-use offline assessment. This module never publishes or creates a ROS context."""
import itertools
import json
import math
from pathlib import Path
import re
import time
import numpy as np

import capture as c
from substeps import STEP, P, HERE, decode, need, sha
from study import PROTOCOL, TRIAL, RUN, CAP, DATA, load, save, identity, local
from ray_audit import RayAudit, packet
from shape_audit import audit as shape_audit, rotation, BOXES

SHIFT=np.array([40.,41.])
GOAL=[0.,-7.,-math.pi/2]
EDGE=(36.01656,44.06656)
SEAM=35.71813
SLOPE=.07856116473267558
BANDS=('flat','grade')
TOL=2.e-7
def angle(a):
    return math.remainder(a,math.tau)

def pose_delta(p,q):
    delta=np.asarray(p)-q
    delta[5]=angle(delta[5])
    return float(abs(delta).max())

def spans(mask):
    starts,=np.where(np.diff(np.r_[False,mask,False].astype(int))!=0)
    return [[int(i),int(j)-1] for i,j in starts.reshape(-1,2)]

def section(world,origin):
    """Classify measured 1 ms poses. Prove finite edge containment between sampled poses."""
    a,b,lo,hi=BOXES[2]
    corner=np.array(list(itertools.product((-a,a),(-b,b),(lo,hi))))
    q=np.array([rotation(p) for p in world])
    xy=world[:,None,:2]+np.einsum('nij,kj->nki',q[:,:2,:],corner)
    x,y=xy.transpose(2,0,1)
    d=world[:,:2]-origin
    r=np.linalg.norm(d,axis=1)
    axis=d/np.maximum(r,1e-12)[:,None]
    radial=np.einsum('nkj,nj->nk',xy-origin,axis).min(1)
    grade=y.min(1)>SEAM+TOL
    flat=y.max(1)<SEAM-TOL
    overlap=~(grade|flat)
    gap=np.minimum(x.min(1)-EDGE[0],EDGE[1]-x.max(1))
    delta=np.diff(world,axis=0)
    delta[:,5]=np.arctan2(np.sin(delta[:,5]),np.cos(delta[:,5]))
    radius=np.linalg.norm(corner,axis=1).max()
    motion=np.linalg.norm(delta[:,:3],axis=1)+radius*abs(delta[:,3:]).sum(1)
    pad=np.maximum(np.r_[motion,0.],np.r_[0.,motion])+TOL
    events=[]
    for i,j in spans(overlap):
        before='initial_overlap' if i==0 else ('grade' if grade[i-1] else 'flat')
        after='unfinished' if j+1==len(world) else ('grade' if grade[j+1] else 'flat')
        sl=slice(max(i-1,0),min(j+2,len(world)))
        finite=float((gap[sl]-pad[sl]).min())
        cross=before in BANDS and after in BANDS and before!=after
        events.append(dict(from_side=before,to_side=after,first_overlap_ms=i,last_overlap_ms=j,
            clear_ms=j+1 if after in BANDS else None,finite_edge_margin_lower_m=finite,
            certified_finite_crossing=bool(cross and finite>0),
            classification=('unproven_edge_extent' if finite<=0 else 'full_crossing' if cross
                            else 'returned' if before==after else 'incomplete'),
            radial_lower_m=float((radial[sl]-pad[sl]).min())))
    outside=radial-pad>3.
    return dict(poses=len(world),overlap_events=events,
                grade_to_flat_verified=any(e['certified_finite_crossing'] and e['from_side']=='grade' for e in events),
                outside_conservative_ms=spans(outside),origin_xy_m=list(map(float,origin)),
                x_extent_m=[float(x.min()),float(x.max())],y_extent_m=[float(y.min()),float(y.max())],
                finite_edge_x_m=list(EDGE),edge_y_m=SEAM,
                scope='Padded 5–1000 mm box. 1 ms sampled side labels. Adjacent step motion bounds on x and radial projections. Nonpositive margin is inconclusive.')

def strip_hits(xyz,origin):
    """Original ±1 m strips. Count only outside the conservative 3.06 m longitudinal cut."""
    x,y,z=np.asarray(xyz,dtype=float).T
    x=x+origin[0];y=y+origin[1]
    e=y-SEAM
    ground=3.427025-SLOPE*np.maximum(e,0.)
    good=(abs(x-40.)<=.37)&(abs(e)<=1.)&(abs(y-origin[1])>3.06)&(abs(z-ground)<=.0005)
    return {name:int((good&side).sum()) for name,side in zip(BANDS,(e<0.,e>0.))}

class Grids:
    def __init__(self,origin):
        self.origin=origin
        self.seen=set()
        self.band={key:set() for key in BANDS}
        self.complete=True
    def add(self,ht):
        from scout_navigation.messages import decode_grid
        data=decode_grid(ht)
        x,y,res=data['xy']
        need(abs(res-.04)<1.e-7,'HT resolution')
        me,fresh=data['me'],data['fresh']
        def layer(k):
            return np.asarray(ht.data[ht.layers.index(k)].data).reshape(241,241).T
        valid=layer('plane_valid')
        need(not ((fresh&~me)|(me&((valid!=1)|data['ob']))).any(),'invalid local plane support')
        i,j=np.where(me)
        gx,gy=round(x/.04)+120-i,round(y/.04)+120-j
        self.seen.update(zip(gx.tolist(),gy.tolist()))
        h=gy*.04+self.origin[1]-SEAM
        select=(abs(gx*.04+self.origin[0]-40.)<=.37)&(abs(h)<=1.)&(abs(gy*.04)>3.06)
        out=dict(xy=[x,y],me=int(me.sum()),fresh=int(fresh.sum()),me_union=len(self.seen),
                 me_union_complete=self.complete)
        slope=layer('slope_y')[i,j]
        for key,side in zip(BANDS,(h<0,h>0)):
            use=select&side
            self.band[key].update(zip(gx[use].tolist(),gy[use].tolist()))
            med=slope[use & (abs(h)>.02)]
            need(np.isfinite(med).all(),'invalid measured slope')
            out[key]=dict(me=int(use.sum()),fresh=int(fresh[i,j][use].sum()),
                 me_union=len(self.band[key]),straddling_seam=int((use & (abs(h)<=.02)).sum()),
                 slope_y_median_excluding_straddlers=float(np.median(med)) if len(med) else None)
        return out

FIELDS=('status','ok','why','version','word','path_poses','requested_goal','final_goal',
        'intermediate','prefix_source','terminal_reason','at_final_goal','prior_cells',
        'remaining_goal_m','remaining_goal_yaw','measured_cells','direct','prior_gates','scored_gates',
        'directional_gates','gate_margin','search_profile','prefix_profile','measured_pose',
        'stamp_ns','map_ns','plan_ns')+tuple(k+'_'+n+'_cells' for k in ('swept','executed')
                                  for n in ('support','measured','prior','unsupported','hard','expired_prior'))

def nav_check(v,nav,grid,p):
    need(nav['version']==v and all(nav.get(k)==v*STEP for k in ('map_ns','stamp_ns','plan_ns')),
         'navigation version/clock missing or inconsistent')
    need(nav['requested_goal']==nav['final_goal']==GOAL and nav['prior_cells']==17393 and
         nav['search_profile']=='baseline' and nav['prefix_profile']=='progress','goal or profile changed')
    if grid and grid['me_union_complete']:
        need(grid['me_union']==nav['measured_cells'],'historical measured count mismatch')
    if p is not None:
        pose=nav['measured_pose']
        need(math.dist(p[:2],pose[:2])<=TOL and abs(angle(p[5]-pose[2]))<=TOL,'navigation root mismatch')
    for kind in ('swept','executed'):
        values=[nav.get(kind+'_'+key+'_cells') for key in ('support','measured','prior','unsupported')]
        if any(x is None for x in values):continue
        need(values[0]==sum(values[1:]),kind+' support partition')
    need(nav['directional_gates']==nav['scored_gates']+nav['prior_gates'],'directional gate partition')

def finish_check(f,nav,p,n):
    need(1<=n<=320 and f['frames']==n and f['nav_ack_ns']==f['stamp_ns']==n*STEP
         and not f['hold'] and f['sample_frames']==0,'finish clock or bounds')
    need(pose_delta(p,f['map_xyz']+f['rpy'])<=TOL,'finish entity mismatch')
    dist=math.dist(p[:2],GOAL[:2]);yaw=abs(angle(p[5]-GOAL[2]))
    need(nav and nav['version']==n and nav['stamp_ns']==n*STEP and nav['requested_goal']==GOAL
         and nav['final_goal']==GOAL and abs(dist-nav['remaining_goal_m'])<=TOL
         and abs(yaw-nav['remaining_goal_yaw'])<=TOL,'terminal status or pose')
    reached=bool(nav['ok'] and nav['intermediate'] is False and nav['word']=='' and dist<1e-5 and yaw<1e-5)
    need(f['at_final_goal'] is nav['at_final_goal'] is reached and
         ((reached and f['reason']=='at_final_goal') or (not reached and n==320 and f['reason']=='frame_limit')),
         'terminal condition mismatch')
    return dict(reason=f['reason'],at_final_goal=reached,xy_error_m=dist,yaw_error_rad=yaw,
                frame=n,entity_map_xyz_rpy=p.tolist())

def boundary():
    plan=load(PROTOCOL)
    release=load(TRIAL/'released.json')
    before=load(TRIAL/'before.json')
    need(release['GPU_use_released'] and release['domain']==79 and release['lock_available']
         and sha(PROTOCOL)==release['plan_sha256']==before['plan_sha256']
         and sha(TRIAL/'before.json')==release['before_sha256'] and before['command']==plan['command']
         and release['driver']==load(TRIAL/'driver.json'),'release/plan provenance')
    need(identity()==plan['identity'],'offline code or original inputs differ')
    return plan,release,before

def salvage(folder,issues):
    """Index surviving journal rows only. Never certify a recovered raw archive as complete."""
    from collections import defaultdict
    out=defaultdict(list)
    with (folder/'records.jsonl').open('rb') as ledger:
        for j,line in enumerate(ledger,1):
            try:
                row=json.loads(line)
                v,t=row['version'],row['topic']
                need(row['seq']==j and t in c.TOPICS and type(v) is int and 1<=v<=320 and
                     row['file']==f'{j:06d}_{t}.cdr' and not row['error'] and row['stamp_ns']==v*STEP,
                     'unverified ledger row')
                out[v,t].append(row)
            except Exception as exc:issues.append([None,'ledger row '+str(j),str(exc)])
    return out

def as_error(exc):
    return type(exc).__name__+': '+str(exc)

def assess():
    local()
    started=time.process_time()
    plan,release,before=boundary()
    issues=[]
    def attempt(v,key,fn):
        try:return fn()
        except Exception as exc:
            issues.append([v,key,as_error(exc)])
            return None
    def check(v,key,value):
        if not value:issues.append([v,key,'failed'])
    report=dict(plan_sha256=sha(PROTOCOL),release_sha256=sha(TRIAL/'released.json'),
        launch_state=release['launch_state'],chain_complete=False,terminal=None,
        geometry_precheck_pass=False,issues=issues,
        scope='Offline diagnostic. Link integrity, native geometry, and arrival have independent outcomes. No dynamics inference.')
    if release['launch_state']!='started':
        need(not RUN.exists(),'unexpected run directory after non-launch')
        return report
    def launch():
        log=(TRIAL/'launch.log').read_text(errors='replace')
        need(release['launch_sha256']==sha(TRIAL/'launch.log'),'changed launch log')
        report['plugin_faults']=[s for s in log.splitlines() if 'SCOUT_TRANSITION_FAULT' in s or 'SCOUT_SETUP_ERROR' in s]
        mesh=re.findall(r'SCOUT_MESH (.+?) 84313 -40 -41 0 1 1 1(?:\s|$)',log)
        need(mesh==[load(DATA/'section.json')['dae']] and log.count('SCOUT_READY garage 48845 5')==1,
             'mesh, translation, calibration or part count')
        need(release['identified_run'] and load(RUN/'run.json')==plan['runtime'],'run identity')
        ready=load(CAP/'ready.json')
        need(ready['session']==before['session'] and ready['pid']==release['exited_groups']['capture']
             and release['capture_summary']==sha(CAP/'summary.json'),'capture identity')
        need(release['finish']==(RUN/'finish.log').read_text(),'changed finish marker')
        return True
    report['launch_verified']=attempt(None,'launch',launch)
    report['cdr']=attempt(None,'CDR audit',lambda:c.verify(RUN,CAP))
    indexed=attempt(None,'CDR index',lambda:c.index(CAP,RUN,partial=True))
    if indexed:
        summary,records=indexed
    else:
        summary={}
        records=attempt(None,'partial CDR journal',lambda:salvage(CAP,issues)) or {}
    report['latest_contiguous_topic_set']=summary.get('last_complete')
    receipt,dupes={},[]
    def trajectory():
        path=RUN/'trajectory.jsonl'
        report['trajectory_sha256']=sha(path)
        for j,line in enumerate(path.read_bytes().splitlines(),1):
            tr=attempt(j,'trajectory JSON',lambda:json.loads(line))
            if not tr:continue
            if tr.get('stamp_ns')!=j*STEP or j>320:dupes.append(j)
            else:receipt[j]=tr
    attempt(None,'trajectory',trajectory)
    check(None,'receipt clock',not dupes)
    decoded=attempt(None,'entity trace',lambda:decode((RUN/'entity_ms.bin').read_bytes()))
    p=world=cmd=None
    n=0
    if decoded:
        trace,p,t,cmd=decoded
        report['entity']=trace
        n=trace['closed_frames']
        check(None,'trace chronology and frame cap',trace['ok'] and 1<=n<=320 and len(cmd)<=320)
        check(0,'settled spawn',np.max(abs(p[0,:2]))<=TOL and abs(p[0,2]-3.012074813035552)<.00001
              and abs(p[0,3])<.00001 and abs(p[0,4]+math.atan(SLOPE))<.00001 and abs(angle(p[0,5]-GOAL[2]))<=TOL)
        world=p.copy()
        world[:,:2]+=SHIFT
        report['padded_section']=attempt(None,'finite seam',lambda:section(world,SHIFT))
        report['geometry']=attempt(None,'shape verification',lambda:shape_audit(world,t))
        report['horizontal_travel_m']=float(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).sum())
        report['signed_height_change_m']=float(p[-1,2]-p[0,2])
    versions={v for v,key in records if type(v) is int and 1<=v<=320}
    commands,errors=c.published(RUN)
    for error in errors:issues.append([None,'published command',error])
    extent=max([0,n,len(cmd) if cmd is not None else 0,*receipt,*versions,*commands])
    report['extent']=extent
    check(None,'same terminal frame',0<n==extent==len(receipt)==len(commands)==summary.get('frames'))
    ray=attempt(None,'native CPU rays',lambda:RayAudit(SHIFT)) if versions and decoded else None
    grids=Grids(SHIFT)
    schema=c.types()
    frames=report['frames']=[]
    first_reject=None
    last_nav=None
    def raw(v,key):
        found=records.get((v,key),[])
        need(len(found)==1,'missing or nonunique '+key)
        return c.read_row(CAP,found[0])
    try:
        for v in range(1,min(extent,320)+1):
            ts=v*STEP
            end=p[100*v] if p is not None and len(p)>100*v else None
            tr=receipt.get(v)
            row=dict(v=v,stamp_ns=ts,receipt_present=tr is not None,emissions=[],ht=None,nav=None)
            frames.append(row)
            def motion():
                need(v in commands,'no published command CDR')
                data=(RUN/'commands'/commands[v]['file']).read_bytes()
                need(c.digest(data)==commands[v]['cdr_sha256'],'command digest mismatch')
                d,a=c.check_command(c.check_payload(c.CMD,data,ts,schema),ts)
                row['published']=[d,a]
                need(abs(d)<=.06+1e-9 and abs(a)<=.12+1e-9,'registered speed or turn limit')
                need(cmd is not None and len(cmd)>=v and [d,a]==cmd[v-1].tolist(),'plugin order mismatch or absent')
                row['plugin_matched']=True
                need(tr and [d,a]==[tr['signed_m'],tr['turn_rad']],'command/receipt')
                need(end is not None and pose_delta(end,[tr[k] for k in ('map_x','map_y','z','roll','pitch','yaw')])<=TOL
                     and math.dist([tr['x'],tr['y']],end[:2]+SHIFT)<=TOL,'1 ms endpoint vs Gazebo service')
                row['command_cdr_sha256']=commands[v]['cdr_sha256']
                row['end_map_xyz_rpy']=end.tolist()
                return True
            row['motion_verified']=attempt(v,'command and entity',motion)
            def odometry():
                import scipy.spatial.transform as st
                od=c.check_payload('odom',raw(v,'odom'),ts,schema)
                xyz,q,_=c.pose_values(od.pose.pose)
                need(end is not None and math.dist(xyz,end[:3])<=TOL and
                     (st.Rotation.from_quat(q).inv()*st.Rotation.from_euler('xyz',end[3:])).magnitude()<=TOL,
                     'raw odometry vs endpoint')
                return True
            row['odom_verified']=attempt(v,'raw odometry',odometry)
            clouds=records.get((v,'points'),[])
            check(v,'one cloud',len(clouds)==1)
            for entry in clouds:
                beam=dict(seq=entry['seq'])
                row['emissions'].append(beam)
                def lidar():
                    blob=c.read_row(CAP,entry)
                    hits,digest=packet(blob,ts)
                    beam['strip_outside_3p06']=strip_hits(hits['xyz'],SHIFT)
                    beam['matches_receipt']=digest==tr['cloud_sha256'] if tr else None
                    need(ray and end is not None,'no full measured 101-pose window')
                    beam['rays']=ray.frame(ts,world[(v-1)*100:v*100+1],blob)
                    need(beam['rays']['ok'] and beam['matches_receipt'],'ray or receipt failure')
                    return True
                beam['verified']=attempt(v,'beam '+str(entry['seq']),lidar)
            def ht_check():
                ht=c.check_payload('ht',raw(v,'ht'),ts,schema)
                g=grids.add(ht)
                if end is not None:need(np.max(abs(g['xy']-end[:2]))<=.02001,'HT centre mismatch')
                return g
            row['ht']=attempt(v,'HT',ht_check)
            if row['ht'] is None:grids.complete=False
            def read_nav():
                from rclpy.serialization import deserialize_message
                blob=raw(v,c.NAV)
                # A true input_rejected may have no new map version. Keep its reason even
                # when the strict transport checker rejects that version.
                message=json.loads(deserialize_message(blob,schema[c.NAV]).data)
                need(message['stamp_ns']==ts,'navigation status clock')
                return message
            last_nav=attempt(v,'navigation status',read_nav)
            if last_nav:
                row['nav']={k:last_nav.get(k) for k in FIELDS}
                if first_reject is None and last_nav.get('ok') is False:
                    first_reject=dict(v=v,status=last_nav.get('status'),why=last_nav.get('why'))
                attempt(v,'navigation binding',lambda:nav_check(v,last_nav,row['ht'],end))
    finally:
        if ray:ray.close()
    report['first_navigation_rejection']=first_reject
    report['first_issue_version']=min((v for v,_,_ in issues if isinstance(v,int)),default=None)
    valid_clouds=[r['emissions'][0] for r in frames if len(r['emissions'])==1 and
                  'strip_outside_3p06' in r['emissions'][0]]
    observed=sum(row['ht'] is not None for row in frames)
    report['ht_me_union_complete']=grids.complete and extent>0 and n==extent==summary.get('frames')
    report['strip_frames']=dict(indexed_unique_clouds=len(valid_clouds),ht=observed,
        verified_clouds=sum(bool(beam.get('verified')) for beam in valid_clouds))
    report['strip']={key:dict(me_union=len(grids.band[key]) if observed else None,
        raw_hits=sum(beam['strip_outside_3p06'][key] for beam in valid_clouds) if valid_clouds else None)
        for key in BANDS}
    report['support_diagnostics']={}
    for group in ('executed','swept'):
        def support(r,k):
            return (r['nav'] or {}).get(group+'_'+k+'_cells')
        report['support_diagnostics'][group]=dict(
            unknown_versions=[r['v'] for r in frames if any(support(r,k) is None
                              for k in ('support','hard','measured','prior','unsupported'))],
            first_all_measured=next((r['v'] for r in frames if support(r,'support') and
                                     support(r,'support')==support(r,'measured')),None),
            hard_versions=[r['v'] for r in frames if support(r,'hard')],
            unsupported_versions=[r['v'] for r in frames if support(r,'unsupported')])
    report['first_both_sides']={
        'verified_ground_returns':next((r['v'] for r in frames if len(r['emissions'])==1 and
            r['emissions'][0].get('verified') and all(r['emissions'][0]['strip_outside_3p06'].values())),None),
        **{k:next((r['v'] for r in frames if r['ht'] and all(r['ht'][s][k] for s in BANDS)),None)
           for k in ('me','fresh','me_union')}}
    def finish():
        prefix='GARAGE_DONE '
        text=(RUN/'finish.log').read_text()
        need(text.startswith(prefix) and n==extent and n>0,'missing or incomplete terminal receipt')
        return finish_check(json.loads(text[len(prefix):]),last_nav,p[100*n],n)
    report['terminal']=attempt(None,'terminal',finish)
    report['chain_complete']=bool(not issues and report['cdr'] and report['cdr']['ok'] and report['terminal']
        and not report.get('plugin_faults') and not release['driver']['signals'] and not release['driver']['failure']
        and all(r['exit']==0 for r in release['driver']['children'].values()))
    report['cpu_s']=time.process_time()-started
    return report

if __name__=='__main__':
    dest=TRIAL/'assessment.json'
    need((TRIAL/'released.json').is_file() and not dest.exists(),'require release and unused assessment path')
    result=assess()
    save(dest,result)
    print(json.dumps({k:result.get(k) for k in ('chain_complete','terminal','first_navigation_rejection',
        'first_issue_version','first_both_sides','strip','cpu_s')},indent=2,allow_nan=False))
    if not result['chain_complete']:raise SystemExit(2)
