"""Independent NumPy check of saved perception masks, planner state and locked-goal logs.
No inference and no action selection. Replay the evidence one archived scan at a time.
"""
from collections import Counter
from math import dist
from pathlib import Path
import json
import numpy as np
from draw import WS, DATA, OUT, S, sha, sample, require

def check():
    file=OUT/'registered.jsonl'
    other=WS/'evidence/navigation/registered_locked.jsonl'
    compare=other.exists()
    rows=[]
    origin=None
    state=None
    first=None
    target=None
    fields=None
    changes=[]
    prev=-1
    mismatches=[]
    sources={}
    # Ascending world order (+x,+y) for all six accumulated rasters.
    # Older evidence outside the moving window remains in the mission.
    with file.open() as own:
        for line in own:
            r=json.loads(line)
            frame=len(rows)+1
            require(frame==r['frame']==r['version'] and r['mode']=='registered','frame order')
            a,h,meta=sample(frame,folder=DATA/'registered',log=DATA/'registered.jsonl')
            last=h[-1]
            require(r['stamp_ns']==int(a['ns'])>prev and r['file_sha256']==a['sha256'] and
                    r['archive']==f'registered/frame_{frame:04}.npz' and r['bag']==meta['bag'] and
                    r['measured_pose'][:3]==last['root_m'], 'map/pose cross-check')
            require(r['prior_cells']==r['prior_checks']==0,'simulation prior')
            prev=r['stamp_ns']
            x,y=np.rint(a['xy'][:2]/S).astype(int)
            require(np.allclose(a['xy'][:2],np.array([x,y])*S,rtol=0,atol=1e-7),'off-grid map')
            corner=np.array([x-120,y-120])
            if state is None:
                origin=corner
                state=np.zeros((6,241,241),bool)
                sources=r['code_sha256']
            require(sources==r['code_sha256'],'code changed between rows')
            front=np.maximum(origin-corner,0)
            back=np.maximum(corner+241-origin-state.shape[1:],0)
            if (front|back).any():
                state=np.pad(state,((0,0),(front[0],back[0]),(front[1],back[1])))
                origin=origin-front
            i,j=corner-origin
            direct,veto,hard,measured,scored,seen=state[:,i:i+241,j:j+241]
            m,o,b,f,v,ph=[a[k][::-1,::-1] for k in ('me','ob','hard','fresh','v','ph')]
            require(not (b&~o).any() and not (f&~m).any() and np.array_equal(ph,m),'mask subsets')
            require(int(b.sum())==r['hard']==last['hard'] and int(f.sum())==r['fresh']==last['fresh'],'mask counts')
            hard |= b
            veto[:] = (veto & ~f) | o | hard
            direct[:] = m & ~veto
            measured |= m
            seen |= m | b
            scored[:] = ph & v & ~o
            require((np.argwhere(m&veto)+corner).tolist()==r['veto_on_me'],'historical veto cells')
            for k,z in zip(('direct','veto',None,'measured_cells','scored','observed_cells'),state):
                if k:
                    require(int(z.sum())==r[k], f'{frame} {k} disagrees')
            if r['ok']:
                if first is None:
                    first=frame
                    target=r['target']
                    require(r['requested_goal']=='auto' and
                            [round(x/S) for x in target[:2]] in r['unvisited'], 'not an automatic unvisited hub')
                require(r['path'] and r['path'][0]==r['measured_pose'][:3] and
                        np.allclose(r['path'][-1],target) and r['route_audit']['ok'] and
                        len(r['word'])+1==r['path_poses']==len(r['path']) and
                        abs(sum(dist(p[:2],q[:2]) for p,q in zip(r['path'],r['path'][1:]))-r['path_m'])<5.1e-6,
                        'bad path')
            else:
                require(not (r['path'] or r['waypoints'] or r['word'] or r['path_m'] or r['path_poses']),'stale path')
            require(r['target']==target and r['locked_at']==first,'goal drift')
            if first is not None and frame>first:
                require(r['requested_goal']==target,'goal request changed')
            if frame in (35,36,37):
                ii,jj=(np.array([x,y])+120-[-4,29]).tolist()
                changes.append(dict(frame=frame,ij=[ii,jj],h_m=float(a['h'][ii,jj]),
                    **{k:bool(a[k][ii,jj]) for k in ['me','ob','hard','fresh','v']}))
            rows.append(dict(frame=frame,ns=prev,status=r['status'],path_m=r['path_m'],
                poses=r['path_poses'],path_edges=len(r['connectors']),hubs=r['site_count'],
                unvisited=r['unvisited_sites'],hard=r['hard'],fresh=r['fresh'],direct=int(m.sum()),
                scored_direct=int((m&v).sum()),veto_on_me=len(r['veto_on_me']),
                observed_m2=r['observed_m2'],changes=r['changes'],why=r['why'],
                pose_bracket_ns=a['pose_ns'].tolist(),max_axis_error_m=last['max_axis_error_m']))
    require(len(rows)==64,'missing archived frames')
    if compare:
        # External results are consulted only after completion. Timing is not a deterministic output.
        with file.open() as f, other.open() as g:
            for number,(a,b) in enumerate(zip(map(json.loads,f),map(json.loads,g)),1):
                fields=sorted((a.keys()&b.keys())-{'map_ms','planner_ms','sites'})
                for k in fields:
                    if a[k]!=b[k]:
                        mismatches.append([number,k])
                if a['site_count']!=b['sites'] or a['sites']!=b['site_data']:
                    mismatches.append([number,'sites'])
            require(number==64 and not g.readline(),'different comparison length')
    report=dict(dataset='registered',source_log_sha256=sha(DATA/'registered.jsonl'),
          navigation_sha256=sha(file),run_code_sha256=sources,
          origin='map is translated to the first base_footprint, ENU axes retained',
          ingestion='1..64, no prior, first verified auto goal locked, no motion execution',
          independent_raster_checks=['world registration','measured','seen','veto','direct','scored',
                 'fresh subset of me','hard subset of ob','veto on measured cells'],
          odometry='Each archived base pose was interpolated with bracketing odometry upstream.',
          status_counts=dict(Counter(r['status'] for r in rows)),verified_frames=[r['frame'] for r in rows if r['status']=='verified'],
          projection_error_from_perception_log_m=max(r['max_axis_error_m'] for r in rows),
          locked_at=first,goal_m_rad=target,withdrawal_cell_m=[-.16,1.16],withdrawal_evidence=changes,
          comparison=dict(path=str(other.relative_to(WS)),available=compare,sha256=sha(other) if compare else None,
                          fields=fields,sites_checked_separately=compare,differences=mismatches),
          frames=rows)
    (OUT/'registered_check.json').write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(report['status_counts'],report['verified_frames'],report['comparison'])
    require(not mismatches,'external log differs, see registered_check.json')
    return report

if __name__=='__main__':
    check()
