"""Compare the two signed Indoor30 archives without new planning/simulation.
The last CDR in either archive has no outgoing plan. Read the measured
trajectory and match all causal plan -> command -> readback relationships.
"""
from pathlib import Path
from collections import defaultdict
from math import dist,fsum,isfinite
import json,sys
from plot_common import E,HERE,need,close,digest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from return_indoor30 import (ROOT,TICK,aligned,command,validate_motion,wire_pose,
                             ingest_packets,path,read_wire,grid)
A,B,C=(94,-19),(94,-18),(94,-12)
def rd(p):return json.loads(p.read_bytes())
def page(v,a,cen,q):
    i,j=(120+x-o for x,o in zip(q,cen))
    if not (0<=i<=240 and 0<=j<=240):return None
    bits=''.join(str(int(a[k][i,j])) for k in ('ph','me','v','ob','hard','fresh','expired'))
    def fl(x):return float(x) if isfinite(x) else None
    return dict(xy=q,version=v,bits=bits,h=fl(a['h'][i,j]),
            scores=[fl(a[f's{k}'][i,j]) for k in range(8)])
NEW=ROOT.parent/'detour01_return_indoor_30_01'
REVIEW=E/'replay/return_detour_01'
OLD_REVIEW=E/'replay/return30_01'
D,E2=(95,-2),(96,1)
CELLS={'A':A,'B':B,'K':C,'D':D,'E':E2}
MIN=E/'garage/return_minimum_01'
FILES={REVIEW/'ORIGINALS.sha256':'3594194cb94cfd964a76e581e05487c51ef1bbead9d7a105f5ecc309fd4e28f6',
    REVIEW/'RESULTS.sha256':'b99e2256b1a8f43a5a9d14e4cac3d4729f675fb313f0bd4b1eb8ef5532793f80',
    REVIEW/('audit_'+NEW.name+'.json'):'66a7947ef14507cc41fa006198b97c6fb86d05cc9fe69ddfdceeebde9d49fcb1',
    REVIEW/('after_'+NEW.name+'.json'):'9a847ac4e62ef469d6bc73b772d21b300fe7eb08d36ccc6572ba2aad50ffd0ce',
    REVIEW/('sweep_'+NEW.name+'.json'):'c1954ab383ef45fa9b0db4c4ebb977229e5c4789e7f39a3e2f1ed6e091902ad2',
    REVIEW/('pair_'+NEW.name+'.json'):'4ed60db09ecf97c015520b1ac2d126b418cdcf3419221325221df3f18ee17c52',
    MIN/'SHA256SUMS':'69bb11be04bc952072a792cdc410ee93f4a2c113b05381d73867204b1348a473'}
def minimum():
    for ln in (MIN/'SHA256SUMS').read_text().splitlines():
        s,k=ln.split();need(digest(MIN/k)==s,'minimum input')
    f,g=rd(MIN/'cpu01/summary.json'),rd(MIN/'check01/reverse.json')
    target=[['S:94,-18','S:94,-19'],['S:95,-2','S:96,1']]
    need(g['minimum']==2 and g['solutions']==target and g['signed_source']==digest(MIN/'cpu01/summary.json')
         and g['all_support'] and g['same_at_all_granularities'] and g['remaining']==0 and
         all(not f['singles'][name]['connectors'] and row['labels_found']==target and row['complete']
             and not row['remaining'] for name,row in f['pairs'].items()) and len(f['pairs'])==3,
         'already certified two distinct minima')
    return dict(source=str(MIN),stored_minimum=2,solutions=target,all_three_encoded_granularities=True,
        original_checks_unchanged=True,logical_diagnostic_only=True)
def runs(path_,tag,audit):
    trace=list(map(json.loads,(path_/'sim/trajectory.jsonl').open()))
    N=len(trace);need(N==(441 if tag=='old' else 747),'identity')
    a=rd(audit);release=rd(path_/'release.json');after=rd(audit.parent/('after_'+path_.name+'.json'))
    need(a['trigger_version']==301 and a['executed_intervals']==N-1 and a['sweep_ok'] and
         a['stop']==release['stop']==('rejected_stall' if tag=='old' else 'confirmed_terminal') and
         a['returned_and_still']==(tag=='new') and
         after['free'] and after['lock_released'] and not after['active'] and not after['ports'] and
         after['release']==digest(path_/'release.json') and not release['remaining'] and not release['errors'] and
         len(release['events']['codes'])==6 and not any(release['events']['codes'].values()),'retired run')
    for k in ['arrival.jsonl','sim/trajectory.jsonl','release.json']:
        need(a['sha256'][str(path_/k)]==digest(path_/k),'signed source '+k)
    by=defaultdict(lambda:defaultdict(list))
    for r in map(json.loads,(path_/'arrival.jsonl').open()):
        v=r['version'];need(r['stamp_ns']==v*TICK and Path(r['file']).name==r['file'],'packet')
        by[v][r['topic']].append(r)
    if tag=='new':
        sealed={z:h for h,z in (ln.split(None,1) for ln in (REVIEW/'ORIGINALS.sha256').read_text().splitlines())}
        files={str(NEW/'wire'/z['file']):z['sha256'] for stream in by.values() for rows in stream.values() for z in rows}
        need({z:h for z,h in sealed.items() if z.endswith('.cdr')}==files and len(files)==11947,'final CDR index')
        pics={z:h for z,h in sealed.items() if z.endswith('.png')}
        need(len(pics)==6 and all(digest(Path(z))==h for z,h in pics.items()),'six source pictures')
    out=[];clips={};controls=[];poses=[];paths={}
    for v,t in enumerate(trace,1):
        ns=v*TICK
        keys=['odom','execution_status']
        if v<N:keys+=['navigation_status','actions','path','global_path']
        if v<=min(482,N-1):keys+=['ht']
        buf,fb,ids=ingest_packets({k:by[v][k] for k in keys},ns,ROOT=path_)
        pos=wire_pose(buf,v,t,fb)
        if v>1:
            check,=[q for q in fb if q.get('source_version')==v-1]
            need(check['reason']==t['reason'] and check['state']==t['state'] and check['stamp_ns']==ns,'actual receipt')
            validate_motion(poses[-1],pos,t['signed_m'],t['turn_rad'])
        poses.append(pos)
        q=dict(v=v,pose=pos,xyz_yaw=[t[k] for k in ('x','y','z','yaw')],cloud=[t['points'],t['cloud_sha256']],
            odom=ids['odom'][0],state=t['state'],incoming=[t['signed_m'],t['turn_rad']] if v>1 else None)
        if v==N:
            need('path' not in by[v] and 'navigation_status' not in by[v],'terminal readback only')
            out.append(q);continue
        n=read_wire(buf['navigation_status'],'navigation_status',ns)[0]
        act=read_wire(buf['actions'],'actions',ns)[0]
        loc,glob=[path(buf[k],ns) for k in ['path','global_path']]
        nxt=trace[v];cmd=[nxt['signed_m'],nxt['turn_rad']];controls.append(cmd)
        r=a['intervals'][v-1]
        need(r['v']==v and r['phase']==('return_home' if v>=301 else 'exploration') and
             r['distance_m']==cmd[0] and r['turn_rad']==cmd[1] and n==nxt['source_status'] and
             nxt['source_version']==n['version']==v and ns==nxt['nav_ack_ns']==nxt['source_plan_ns']==n['map_ns']==n['plan_ns'] and
             act=={k:n[k] for k in act} and bool(loc)==bool(glob)==n['ok'] and len(loc)==n['path_poses']
             and n['measured_cells']==r['measured_cells'] and aligned(pos,n['measured_pose']),'plan and control '+str(v))
        if v>=301:
            need(aligned(n['target'],poses[0]) and aligned(n['requested_goal'],poses[0]) and
                 n['handoff']['switch_version']==301 and n['handoff']['return_trigger_ns']==301*TICK and
                 not n['executed_prior_cells'] and not (r['safety'] or {}).get('prior_gates') and
                 not (r['safety'] or {}).get('prior_body'),'home and issued checks')
            if loc:
                need(aligned(pos,loc[0]) and aligned(loc[-1],n['intermediate_target'] if n['intermediate'] else poses[0]),
                     'source pose and target')
                if len(loc)>1:
                    _,ds,dw=command(pos,loc,1)
                    need(dist((ds,dw),cmd)<1e-7,'tracker first action')
                else:need(cmd==[0,0],'single node')
            else:need(cmd==[0,0] and n['status']=='no_candidate' and not n['word'],'reject')
        if v in (379,380,410,482) and loc:paths[v]=loc
        q.update(command=cmd,measured=n['measured_cells'],plan={k:n.get(k) for k in ('ok','status','word','path_poses',
            'target','requested_goal','intermediate','intermediate_target','prefix_source','at_final_goal')},
            prior_body=n['swept_prior_cells'],prior_gates=n['prior_gates'],local_path=ids['path'][0],
            global_path=ids['global_path'][0],global_count=len(glob),path_m=n['path_m'])
        if 'ht' in buf:q['ht']=ids['ht'][0]
        if 379<=v<=482:
            ht,c=grid(buf['ht'],ns,pos)
            cells={k:page(v,ht,c,xy) for k,xy in CELLS.items()}
            q.update(cells=cells,anchor=c)
            if v in (379,380,381,383,406,407,408,410,440,445,482):
                # Fixed world crop, columns x=91...102 rows y=+3...−23.
                def code(x,y):
                    rec=page(v,ht,c,(x,y))
                    if rec is None:return '.'
                    f=rec['bits']
                    if f[3:5]!='00':return 'X'
                    if f[1]=='0':return '?'
                    if f[5]=='1':return 'N'
                    return 'M' if rec['scores'][2] is None else 'S'
                clips[v]=[''.join(code(x,y) for x in range(91,103)) for y in range(3,-24,-1)]
        out.append(q)
    travel=fsum(abs(x[0]) for x in controls[300:]);reverse=fsum(-min(0,x[0]) for x in controls[300:])
    pb=sum(bool(q['prior_body']) for q in out[300:-1]);pg=sum(bool(q['prior_gates']) for q in out[300:-1])
    ag=sum(bool((b['safety'] or {}).get('prior_gates')) for b in a['intervals'][300:])
    need(pb==a.get('return_prior_body_plans',pb) and pg==a.get('return_prior_gate_plans',pg) and ag==0,'prior details')
    need(close(travel,a['return_distance_m']) and close(reverse,a['reverse_return_m']) and
         close(travel,fsum(dist(p[:2],r[:2]) for p,r in zip(poses[300:],poses[301:]))) and
         a['return_prior_steps']==a.get('return_prior_gate_steps',ag)==0,'actual lengths and prior')
    return out,clips,paths,dict(observations=N,return_intervals=N-301,return_m=travel,reverse_m=reverse,
           prior_body_plans=pb,prior_gate_plans=pg,
           prior_body_steps=a['return_prior_steps'],prior_gate_steps=ag,
           release_sha=digest(path_/'release.json'),arrival_sha=digest(path_/'arrival.jsonl'),
           trajectory_sha=digest(path_/'sim/trajectory.jsonl'))
def run():
    need(all(digest(p)==s for p,s in FILES.items()),'review identities')
    minima=minimum()
    signed=rd(REVIEW/('pair_'+NEW.name+'.json'))
    need(all(digest(Path(k))==v for k,v in signed['baseline'].items()),'old identity')
    a,ca,pa,sa=runs(ROOT,'old',OLD_REVIEW/('audit_'+ROOT.name+'.json'))
    b,cb,pb,sb=runs(NEW,'new',REVIEW/('audit_'+NEW.name+'.json'))
    diff={}
    for j,k in [('world','xyz_yaw'),('cloud','cloud'),('ht','ht'),('odom','odom'),('local_path','local_path'),
                ('global_path','global_path'),('command','command'),('plan','plan')]:
        at=next(v for v,(x,y) in enumerate(zip(a[:440],b[:440]),1) if x[k]!=y[k])
        need(at==signed['first_difference'][j]['v']==(381 if j in ('world','cloud','ht','odom') else 380),j)
        diff[j]=at
    need(all(z['command']==[0,0] and z['plan']['status']=='no_candidate' and not z['plan']['path_poses']
             for z in a[379:440]) and all(aligned(z['pose'],a[379]['pose']) for z in a[379:]) and
         all(q['cells'][k]['bits']=='0000000' for q in a[379:440] for k in ('A','B')) and
         all(q['cells']['K']['bits']=='1100000' for q in a[379:440]),'old stalled')
    need(b[379]['command']==[.06,0.] and b[379]['plan']['status']=='verified_prefix' and
         b[379]['global_count']==2 and len(pb[380])==15 and len(pb[410])==39 and len(pb[482])==196 and
         b[481]['plan']['status']=='verified' and not b[481]['plan']['intermediate'] and
         [z['v'] for z in b[379:-1] if z['plan']['prefix_source']=='measured_hub']==list(range(380,482)) and
         all(z['plan']['ok'] for z in b[300:-1]),'two actual prefixes')
    need(all(aligned(q,p) for q,p in zip(pa[379][1:16],pb[380],strict=True)),'v380 actual plan vs prior')
    segments=[]
    for start,end in ((301,380),(380,410),(410,482),(482,744),(744,747)):
        interval=b[start-1:end-1]
        L=fsum(abs(x['command'][0]) for x in interval)
        if start in (380,410,482):
            need(aligned(pb[start][-1],b[end-1]['pose']) and
                 close(L,fsum(dist(x[:2],y[:2]) for x,y in zip(pb[start],pb[start][1:]))),'segment end and length')
            need(all(aligned(z['plan']['intermediate_target'],pb[start][-1]) for z in interval) if start!=482
                 else all(not z['plan']['intermediate'] for z in interval),'no premature replacement')
            # Every realized control must follow the actual path published at the segment start.
            idx=1
            for row in interval:
                idx,d,w=command(row['pose'],pb[start],idx)
                need(dist((d,w),row['command'])<1e-7,'same-plan realized step')
        segments.append(dict(start_v=start,end_v=end,intervals=len(interval),travel_m=L,
            reverse_m=fsum(-min(0,z['command'][0]) for z in interval),
            measured_gain=b[end-1]['measured']-b[start-1]['measured'] if end<747 else None,
            pose=b[end-1]['pose']))
    need(next(q['v'] for q in b[300:] if dist(q['pose'][:2],(0,0))<1.e-7)==737 and
         next(q['v'] for q in b[300:] if aligned(q['pose'],b[0]['pose']))==744 and
         all(row['command']==[0,0] for row in b[743:746]) and all(row['state']=='reached' for row in b[744:]),
         'goal and stationary receipts')
    interesting={}
    for k in CELLS:
        r=b[379:482]
        measured=next(z['v'] for z in r if z['cells'][k]['bits'][1]=='1')
        scored=next(z['v'] for z in r if z['cells'][k]['scores'][2] is not None)
        fresh=[z['v'] for z in r if z['cells'][k]['bits'][5]=='1']
        interesting[k]=dict(xy=CELLS[k],me=measured,first_score=scored,first_s2=b[scored-1]['cells'][k]['scores'][2],fresh=fresh)
    need([interesting[k]['me'] for k in CELLS]==[407,407,380,445,445] and
         [interesting[k]['first_score'] for k in CELLS]==[407,407,383,445,445] and
         all(interesting[k]['fresh'][:2]==[407,408] for k in ['A','B']) and
         interesting['K']['fresh'][0]==444 and
         all(z['cells']['K']['scores'][2]>=.65 for z in b[382:482]),'actual recovery')
    need(sb['prior_body_plans']==80 and sb['prior_gate_plans']==88,'plans vs execution')
    def lite(rows):
        return [dict(v=r['v'],pose=r['pose'],command=r.get('command'),status=r.get('plan',{}).get('status'),
            measured=r.get('measured'),prior_body_plan=r.get('prior_body'),prior_gate_plan=r.get('prior_gates')) for r in rows[300:]]
    def detail(rows):return [{k:r[k] for k in ('v','anchor','cells','ht')} for r in rows if 'anchor' in r]
    out=dict(scope='Only two released Indoor30 runs. No predictions, simulated replacement or prior assumption.',
       audit_hashes={str(p):h for p,h in FILES.items()},minimum_diagnostic=minima,source_diff=diff,old=sa,new=sb,
       sealed_new_cdr_count=11947,sealed_new_png_count=6,shared_decisions=440,strict_common_input_through=380,segments=segments,restored=interesting,
       first_plan_old=a[379]['plan'],first_plan_new=b[379]['plan'],first_readback_old=a[380]['pose'],
       first_readback_new=b[380]['pose'],actual_paths={n:pb[n] for n in (380,410,482)},
       old_frames=lite(a),new_frames=lite(b),old_window=detail(a),new_window=detail(b),
       crop_legend='x=91..102 y=3..-23. . off HT; ? unmeasured; M measured no s2; S measured finite s2; N fresh measured; X veto',
       old_crops=ca,new_crops=cb,first_home_xy=737,first_home_pose=744,confirmed=746,extra_readback=747)
    (HERE/'detour_data.json').write_text(json.dumps(out,separators=(',',':'),ensure_ascii=False,allow_nan=False)+'\n')
    print(diff,sa,sb,segments,interesting)
if __name__=='__main__':run()
