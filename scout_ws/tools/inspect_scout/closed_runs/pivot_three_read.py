"""Indoor return30. Verify the sealed pivot run and reuse the two verified return traces."""
from pathlib import Path
import sys,json,math,hashlib,shutil
from math import dist,fsum,hypot
from collections import Counter,defaultdict
from plot_common import E,HERE as OLD,need,close,digest
from detour_read import rd,ROOT,NEW,TICK,aligned,validate_motion,wire_pose,ingest_packets,path,read_wire,command,grid,page
OUT=E/'visual/pivot391_prep';OUT.mkdir(exist_ok=True)
H=E/'replay/pivot02_handoff_01'; P=E/'replay/return_pivot_build_01'; V=E/'navigation/return_pivot_actual02'
U=ROOT.parent/'pivot01_return_indoor_30_01'
def lines(p):return list(map(json.loads,p.read_bytes().splitlines()))
def seal():
    assert digest(H/'handoff02.json')=='a884d95e45bba9e1c00abf9f9e2fc9469365023e254030a2cdc1fb1361d82869'
    top=rd(H/'handoff02.json');assert top['archive']==U.name and len(top['reports'])==7
    assert all(digest(P/k)==v for k,v in top['reports'].items())
    assert digest(V/'result01.json')=='8f6cdfd6e0ffaa18ff91accea272c63f5056e301c5cbc3d2e0067a6dc7f2d1dc'
    assert digest(H/'ORIGINALS.sha256')=='e2056188fd5468e1a7d1b1a98fedd278817d9dd11057c236bac3d2a58988c064'
    seal={k:h for h,k in (ln.split(None,1) for ln in (H/'ORIGINALS.sha256').read_text().splitlines())}
    assert len(seal)==8336 and set(seal)=={str(k.relative_to(U)) for k in U.rglob('*') if k.is_file()}
    for k,h in seal.items():
        if not k.endswith('.cdr'):assert digest(U/k)==h
    r,a,s,comp=(rd(P/(k+'_'+U.name+'.json')) for k in ('after','audit','sweep','pair'))
    rel=rd(U/'release.json')
    assert r['free'] and r['lock_released'] and len(set(r['owned_pids']))==8 and not(r['ports'] or r['active'])
    assert rel['clean_shutdown'] and not rel['remaining'] and rel['stop']==a['stop']=='rejected_stall'
    assert a['executed_intervals']==515 and not a['returned_and_still'] and a['sweep_ok'] and s['ok']
    assert a['trigger_version']==301 and s['trajectory_sha256']==comp['trajectory']==digest(U/'sim/trajectory.jsonl')
    assert comp['arrival']==digest(U/'arrival.jsonl') and comp['observations']==s['poses']==516
    idx=lines(U/'arrival.jsonl');by=defaultdict(lambda:defaultdict(list))
    assert {k:h for k,h in seal.items() if k.endswith('.cdr')}=={'wire/'+r['file']:r['sha256'] for r in idx}
    assert len(idx)==8307 and Counter(r['topic'] for r in idx)==a['observed_messages']
    for r in idx:
        assert r['stamp_ns']==r['version']*TICK
        by[r['version']][r['topic']].append(r)
    assert sorted(by)==list(range(1,517))
    return a,by,comp,rd(V/'result01.json')
def photos():
    panels=lines(U/'panels.jsonl'); pics=rd(U/'milestones.json')['photos'];proof=[]
    assert [x['trigger'] for x in pics]==[2,103,301,380,455,515]
    for x in pics:
        v=x['trigger'];src=U/x['file'];assert rd(src.with_suffix('.json'))==x
        assert digest(src)==x['sha256'] and x['last_panel']==v and x['overlay']==panels[v-1]['text']
        assert f'v{v} ' in x['overlay'] and f'{(v-1)/10:.1f} s' in x['overlay']
        q=dict(x,task_s=(v-1)/10,observation_ns=v*TICK,visible_ros_time_s={380:38.1,455:45.6,515:51.6}.get(v))
        if v in (380,455,515):
            dst=OUT/f'rviz_pivot_v{v}.png'
            if not dst.exists():shutil.copyfile(src,dst)
            assert digest(dst)==x['sha256'];q['local']=dst.name
        proof.append(q)
    return proof
def run():
    assert __debug__
    audit,by,pair,nav=seal();pics=photos()
    oldfile=OLD/'detour_data.json'
    assert digest(oldfile)=='910765d5e916cfb0da82e0069a415278470e11c2090a71305476d2fa1f981d2d'
    old=rd(oldfile);others={};refs={}
    for arm,src,tag in [('progress',ROOT,'old'),('detour',NEW,'new')]:
        sm=old[tag];st=lines(src/'sim/trajectory.jsonl');sn=lines(src/'arrival.jsonl')
        for k,key in [('sim/trajectory.jsonl','trajectory_sha'),('arrival.jsonl','arrival_sha'),('release.json','release_sha')]:
            assert digest(src/k)==sm[key]
        oi={(z['version'],z['topic']):z['sha256'] for z in sn if z['topic'] in ('ht','odom','path','global_path')}
        refs[arm]=(st,oi)
        fr=old[tag+'_frames']
        for rec,t in zip(fr,st[300:],strict=True):
            v=rec['v']
            assert t['stamp_ns']==v*TICK and aligned(rec['pose'],[t['x'],t['y'],t['yaw']])
            if v<len(st):assert rec['command']==[st[v]['signed_m'],st[v]['turn_rad']] and st[v]['source_status']['status']==rec['status']
        others[arm]=dict(summary=sm,frames=fr)
    tr=lines(U/'sim/trajectory.jsonl'); assert len(tr)==516
    pivot=[];paths={};poses=[];comparisons={k:{} for k in refs}
    original=nav['attempts'][0];assert original['expected_ticks']==14 and original['takeover_before_endpoint']
    assert original['stationary_receipt'] is None and len(original['motion_scans'])==11 and not original['reached_endpoint']
    for v,z in enumerate(tr,1):
        ns=v*TICK
        buf,fb,ids=ingest_packets(by[v],ns,ROOT=U)
        xy=wire_pose(buf,v,z,fb);poses.append(xy)
        if v>1:validate_motion(poses[-2],xy,z['signed_m'],z['turn_rad'])
        if v<=381:
            for key,(st,oi) in refs.items():
                first=comparisons[key]
                for n in ('ht','odom','path','global_path'):
                    if ids[n][0]!=oi[v,n]:first.setdefault(n,v)
                if z['cloud_sha256']!=st[v-1]['cloud_sha256']:first.setdefault('cloud',v)
                if any(z[q]!=st[v-1][q] for q in ('x','y','z','yaw')):first.setdefault('pose',v)
                if any(tr[v][q]!=st[v][q] for q in ('signed_m','turn_rad')):first.setdefault('command',v)
        if v==516:
            assert 'navigation_status' not in buf and 'path' not in buf and 'actions' not in buf
            pivot.append(dict(v=v,pose=xy,status=None,command=None,state=z['state']));break
        nxt=tr[v]; n=read_wire(buf['navigation_status'],'navigation_status',ns)[0]
        act=read_wire(buf['actions'],'actions',ns)[0]
        route,g,hist=[path(buf[k],ns) for k in ('path','global_path','trajectory')]
        x=audit['intervals'][v-1];cmd=[nxt['signed_m'],nxt['turn_rad']]
        assert len(hist)==v and aligned(hist[-1],xy)
        assert n==nxt['source_status'] and act=={k:n[k] for k in act} and n['version']==v==nxt['source_version']==x['v']
        assert ns==nxt['nav_ack_ns']==nxt['source_plan_ns']==n['map_ns']==n['plan_ns']
        assert n['ok']==bool(route)==bool(g) and len(route)==n['path_poses'] and n['status']==x['status']
        assert aligned(xy,n['measured_pose']) and cmd==[x['distance_m'],x['turn_rad']]
        if route:
            assert aligned(xy,route[0])
            _,l,w=command(xy,route,int(len(route)>1))
            assert dist((l,w),cmd)<1e-7
        else:assert not n['word'] and cmd==[0.,0.] and nxt['state']=='stopped'
        if v<301:continue
        assert n['handoff']['switch_version']==301 and n['handoff']['return_trigger_ns']==301*TICK
        assert aligned(n['target'],poses[0]) and not n['executed_prior_cells'] and not n['swept_prior_cells'] and not n['prior_gates']
        ind=nav['intervals'][v-301]
        assert ind['v']==v and ind['status']==n['status'] and ind['step']==cmd and not ind['actual_prior_body'] and not ind['actual_prior_gates']
        assert aligned(ind['pose'],xy) and aligned(ind['observed'],nxt['odom_xyyaw'])
        t=dict(v=v,pose=xy,command=cmd,status=n['status'],mode=ind['mode'],measured=n['measured_cells'],
                path_poses=len(route),path_m=n['path_m'],global_poses=len(g),prefix=n['prefix_source'],state=z['state'],
                hashes={k:ids[k][0] for k in ('ht','odom','path','global_path','actions','navigation_status')})
        if v in (301,379,380,391,392,452,453,454,455,515):paths[v]=dict(local=route,global_path=g)
        if 380<=v<=515:
            orig=original['rechecks'][v-380];assert orig['v']==v
            ht,cen=grid(buf['ht'],ns,xy);cells=[page(v,ht,cen,q) for q in [(94,-19),(94,-18),(94,-12)]]
            for cell,origcell in zip(cells[:2],orig['cells']):
                assert bool(cell)==origcell['visible']
                if cell:assert list(cell['xy'])==origcell['cell'] and (cell['bits'][1]=='1')==origcell['observed']['me']
            assert (not cells[2] or cells[2]['scores'][2] is None) and orig['all_failed_gates']==[[94,-12,2,65]]
            t['old_readers']=dict(raw_cells=cells,both_direct=orig['group_direct'],old_failures=len(orig['failed']),
                  k2=orig['original_direction'][0]['reason'],all_old_pass=not orig['failed'])
        pivot.append(t)
    for dd in comparisons.values():
        assert dd==dict(ht=381,odom=381,path=380,global_path=380,pose=381,cloud=381,command=380),dd
    at=lambda v:pivot[v-301]
    assert at(380)['command']==[0,-.12] and all(at(i)['mode']=='pivot' and at(i)['command'][0]==0 and at(i)['command'][1]<0 for i in range(380,391))
    assert at(391)['command']==[0,.12] and at(391)['path_poses']==256 and at(391)['mode']=='full'
    assert at(391)['old_readers']['old_failures']==34 and not at(391)['old_readers']['both_direct']
    assert abs(at(392)['command'][0]-.04)<1e-7 and [i for i in range(391,455) if at(i)['status']=='verified']==[391,452,453]
    assert next(i for i in range(380,516) if at(i)['old_readers']['both_direct'])==424
    assert not any(at(i)['old_readers']['all_old_pass'] for i in range(380,516))
    assert at(455)['status']=='hybrid_budget' and all(at(i)['status']=='edge_budget' for i in range(456,516))
    assert all(at(i)['command']==[0,0] and aligned(at(i)['pose'],at(516)['pose']) for i in range(455,516))
    assert close(hypot(*at(516)['pose'][:2]),8.36)
    segments=[]
    for start,stop in [(301,380),(380,391),(391,455),(455,516)]:
        u=[at(q)['command'] for q in range(start,stop)]
        segments.append(dict(first=start,end_readback=stop,ticks=stop-start,travel_m=fsum(abs(x) for x,w in u),
            reverse_m=fsum(max(0,-x) for x,w in u),turn_rad=fsum(w for x,w in u),turn_abs_rad=fsum(abs(w) for x,w in u)))
    assert close(sum(g['travel_m'] for g in segments),audit['return_distance_m']) and close(sum(g['reverse_m'] for g in segments),audit['reverse_return_m'])
    assert close(segments[2]['travel_m'],1.6588854381999845)
    out=dict(schema='pivot_indoor30_visual_01',sources=dict(pivot=str(U),progress=str(ROOT),detour=str(NEW),handoff=digest(H/'handoff02.json'),
      prior_pair=digest(oldfile),navigation=digest(V/'result01.json'),originals=digest(H/'ORIGINALS.sha256')),
      counts=dict(files=8336,cdr=8307,photos=6,decisions=515,readbacks=516),first_differences_vs_pivot=comparisons,
      pivot=dict(frames=pivot,segments=segments,selected_paths=paths,photos=pics,expected_ticks=original['expected_ticks'],
          summary=dict(return_m=audit['return_distance_m'],reverse_m=audit['reverse_return_m'],stop=audit['stop'],returned=False)),
      caveats=['Realized simulation only. v is a source, next receipt v+1. No Path issued at v516.',
      'Visible ROS screen clock manually checked for pivot v380/455/515 only. No screenshot at v391.',
      'Old edge and gate replay from signed navigation reader, compared to original raw HT. No alternate motion.',
      'Bits per cell in order ph,me,v,ob,hard,fresh,expired. Absent s2 is not a low score.'],**others)
    outpath=OUT/'pivot_three.json';outpath.write_text(json.dumps(out,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')
    print(segments,digest(outpath))
if __name__=='__main__':run()
