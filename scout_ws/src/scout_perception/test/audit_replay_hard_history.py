"""Read-only evidence for real-bag historical hard vetoes underneath the later body.

Uses only original returns, bracketed poses and previously published GPU maps.
A sensor-frame mean is counted once per timestamp. Those timestamps are not
independent trials. No alternate pose, score, map or motion is produced.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from itertools import islice
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from scout_perception.bag import frames, time_ns
from audit_real_ingress import raw_positions, EPS
from check_second_recording import ensure


def stats(values):
    if len(values)==0:
        return None
    a=np.asarray(values)
    return dict(min=float(a.min()),mean=float(a.mean()),median=float(np.median(a)),
                max=float(a.max()),n=len(a))


def summarize(rows):
    raw=[r for r in rows if r['hits']]
    direct=[r for r in rows if r['fresh']]
    def avg(rs,k):
        return float(np.mean([r[k] for r in rs])) if rs else None
    return dict(scans=len(raw),returns=sum(r['hits'] for r in raw),
                from_ns=raw[0]['ns'] if raw else None,to_ns=raw[-1]['ns'] if raw else None,
                raw_mean_world_z=avg(raw,'world_z'),raw_mean_body_z=avg(raw,'body_z'),
                rotation_mean_z=avg(raw,'rotation_z'),base_mean_z=avg(raw,'base_z'),
                fresh_scans=len(direct),mean_fresh_h=avg(direct,'h'),
                fresh_h=stats([r['h'] for r in direct]))


def audit(folder):
    manifest=json.loads((folder/'dual_audit.json').read_text())
    control=json.loads((folder/'independent.json').read_text())
    observed=list(map(json.loads,(folder/'capture.jsonl').read_text().splitlines()[1:]))
    candidates={tuple(q['cell']):q for q in manifest['first_hits']}
    history={q:[] for q in candidates}
    raw_scans=[]
    focus=set(candidates)
    header=[]
    # Include the entire 5x5 neighbourhood of every disputed cell. This is
    # also the extent used by the live mapper's relative-height step test.
    for x,y in candidates:
        focus.update((x+i,y+j) for i in range(-2,3) for j in range(-2,3))
    low_x,low_y=np.min(list(focus),axis=0)
    high_x,high_y=np.max(list(focus),axis=0)
    for n,((scan,base,lidar,_,span),check,wire) in enumerate(zip(
            islice(frames(manifest['source']),len(observed)),control['rows'],observed,strict=True),1):
        ns=time_ns(scan)
        ensure(ns==check['ns']==wire['ns'] and sha256(scan.data).hexdigest()==check['input_sha256'],
               'raw input changed')
        packet=folder/'registered'/f'frame_{n:04}.npz'
        ensure(sha256(packet.read_bytes()).hexdigest()==wire['npz_sha256'],'GPU map changed')
        with np.load(packet) as data:
            p={k:data[k] for k in ('xy','h','fresh','me','hard','ob','base')}
        ensure(np.max(abs(base-p['base']))<1e-9,'pose mismatch')
        a=120+np.rint(p['xy'][:2]/.04).astype(int)
        _,body,hits,cells,gap,mask=raw_positions(scan,dict(base=base,lidar=lidar))
        x,y=cells.T
        inside=(x>=low_x)&(x<=high_x)&(y>=low_y)&(y<=high_y)
        indices=np.where(inside&~mask&(gap.min(axis=1)>EPS))[0]
        # Omit ambiguous FP32 boundary ties from both new and old means.
        by_cell={}
        for ii in indices:
            by_cell.setdefault(tuple(cells[ii]),[]).append(ii)
        raw_scans.append({q:dict(mean=float(hits[idx,2].mean()),lo=float(hits[idx,2].min()),
                                hi=float(hits[idx,2].max()),count=len(idx),
                                mean_body=body[idx].mean(0).tolist())
                          for q,idx in by_cell.items() if q in focus})
        roll,pitch,yaw=Rotation.from_matrix(base[:3,:3]).as_euler('xyz',degrees=True)
        header.append(dict(frame=n,ns=ns,pose=base[:3,3].tolist(),rpy_deg=[roll,pitch,yaw],
                           bracket_ns=span,ambiguous_xy=int((inside&~mask&(gap.min(axis=1)<=EPS)).sum()),
                           raw_fields=[f.name for f in scan.fields]))
        for q in candidates:
            i,j=a-q
            ensure(2<=i<=238 and 2<=j<=238,'cell or patch outside map')
            ix=by_cell.get(q,[])
            r=dict(frame=n,ns=ns,base_z=base[2,3],pitch_deg=pitch,hits=len(ix),
                   h=float(p['h'][i,j]) if np.isfinite(p['h'][i,j]) else None,
                   fresh=bool(p['fresh'][i,j]),me=bool(p['me'][i,j]),hard=bool(p['hard'][i,j]),
                   ob=bool(p['ob'][i,j]))
            if ix:
                b=body[ix].mean(0)
                z=float(hits[ix,2].mean())
                rotation=float(base[2,:3]@b-b[2])
                ensure(abs(z-(b[2]+rotation+base[2,3]))<1e-9,'height accounting')
                r.update(world_z=z,body_z=b[2],body_xy=b[:2].tolist(),rotation_z=rotation,
                         roll_pitch_z=[base[2,1]*b[1],base[2,0]*b[0]],
                         raw_range_z=[float(hits[ix,2].min()),float(hits[ix,2].max())])
            if r['hard']:
                s=np.s_[i-2:i+3,j-2:j+3]
                window=p['me'][s]|p['hard'][s]
                h=np.where(window,p['h'][s],np.inf)
                u,v=np.unravel_index(h.argmin(),h.shape)
                low=(int(q[0]+2-u),int(q[1]+2-v))
                sidx=by_cell.get(low,[])
                r.update(neighbour_cell=low,neighbour_h=float(h[u,v]),raw_h_diff=r['h']-float(h[u,v]),
                         low_hits=len(sidx),low_mean_world_z=float(hits[sidx,2].mean()) if sidx else None)
            history[q].append(r)

    records=[]
    for q,r in history.items():
        old=candidates[q]
        n=old['first_hard']
        last=max(t['frame'] for t in r if t['hard'])
        first_under=old['body_overlap'][0]['frame']
        ensure(next(i['frame'] for i in r if i['hard'])==n,'hard first occurrence mismatch')
        # For the comparison at first body overlap, never include later data.
        early=summarize(r[:n-1])
        hard=summarize([t for t in r if t['hard'] and t['frame']<first_under])
        later=summarize([t for t in r if n<t['frame']<=first_under and not t['hard']])
        late=summarize(r[last:first_under])
        fresh=[t for t in r if n<t['frame']<=first_under and t['fresh']]
        fn=r[n-1]
        comparison=tuple(fn['neighbour_cell'])
        paired=[dict(frame=frame,delta_m=returns[q]['mean']-returns[comparison]['mean'],
                     high_m=returns[q]['mean'],low_m=returns[comparison]['mean'])
                for frame,returns in enumerate(raw_scans[:first_under],1)
                if q in returns and comparison in returns]
        after=[z['delta_m'] for z in paired if z['frame']>last]
        # Use the fixed low reference selected when this hard veto appeared.
        # A single unobserved endpoint prevents a current comparison. Never
        # let a newer frame influence its predecessors' evidence labels.
        states=[]
        last_pair=None
        last_fresh=None
        for t,returns in zip(r,raw_scans,strict=True):
            if t['frame']<n:
                continue
            if t['hard']:
                last_pair=None
                last_fresh=None
            if t['fresh']:
                last_fresh=t['frame']
            high=returns.get(q)
            low=returns.get(comparison)
            state='unobserved'
            dz=None
            if high and low:
                dz=[high['lo']-low['hi'],high['hi']-low['lo']]
                state=('confirmed' if dz[0]>.18 else 'inconsistent' if dz[1]<=.18 else 'mixed')
                if not t['hard']:
                    last_pair=dict(frame=t['frame'],ns=t['ns'],state=state)
            states.append(dict(frame=t['frame'],ns=t['ns'],classification=state,
                               high=high,low=low,range_m=dz,hard=t['hard'],me=t['me'],fresh=t['fresh'],
                               quality=t['ob'] and not t['hard'],last_fresh_after_hard=last_fresh,
                               latest_pair_after_hard=last_pair))
        rec=dict(cell=q,first_hard=n,last_hard=last,first_overlap=first_under,
                 seconds_to_overlap=(r[first_under-1]['ns']-fn['ns'])/1e9,
                 first_hard_details=fn,before=early,during_hard=hard,after_to_first_overlap=later,
                 after_last_hard=late,paired_raw=paired,paired_after_last_hard=stats(after),states=states,
                 first_new_fresh=fresh[0]['frame'] if fresh else None,
                 last_new_fresh=fresh[-1]['frame'] if fresh else None,
                 observed_while_hard=sum(t['hits']>0 and t['hard'] for t in r),
                 log=[t for t in r if t['hits'] or t['fresh'] or t['frame'] in (n,first_under)])
        if fresh:
            rec['first_hard_minus_later_mean_h']=fn['h']-later['mean_fresh_h']
        if fn['hits'] and later['scans']:
            for src,dst in [('world_z','raw_mean_world_z'),('body_z','raw_mean_body_z'),
                            ('base_z','base_mean_z'),('rotation_z','rotation_mean_z')]:
                rec['first_minus_later_'+src]=fn[src]-later[dst]
        records.append(rec)
    def dist(k):
        return stats([z[k] for z in records if k in z])
    def near_body(row):
        return any(t['hits'] and max(abs(t['body_xy'][0]),abs(t['body_xy'][1]))<.7 and
                   t['frame']<=row['first_hard'] for t in row['log'])
    first_pairs=[abs(t['delta_m']) for z in records for t in z['paired_raw'] if t['frame']==z['first_hard']]
    later_pairs=[(t,z['cell']) for z in records for t in z['paired_raw'] if t['frame']>z['last_hard']]
    paired_cells=[z for z in records if z['paired_after_last_hard']]
    overlaps=[]
    timeline=[]
    for row in control['rows']:
        n=row['frame']
        state_count=Counter()
        latest_count=Counter()
        eligible=0
        for z in records:
            q=tuple(z['cell'])
            if not any(t['frame']==n for t in candidates[q]['body_overlap']):
                continue
            t=z['states'][n-z['first_hard']]
            latest=t['latest_pair_after_hard']
            ensure(t['frame']==n and (not latest or latest['ns']<=row['ns']),'causal label')
            state_count[t['classification']]+=1
            label=latest['state'] if latest else 'unobserved'
            latest_count[label]+=1
            # This is a necessary-condition count only. No mask is modified
            # and no alternative controller is instantiated.
            eligible+=int(label=='inconsistent' and t['me'] and bool(t['last_fresh_after_hard']))
            overlaps.append(dict(cell=q,frame=n,latest=label,
                                 latest_age_s=(row['ns']-latest['ns'])/1e9 if latest else None,**{
                                     k:t[k] for k in ('classification','me','quality','hard','fresh')}))
        categories=row['missing_by_source']
        total=sum(categories.values())
        veto=categories.get('hard',0)
        ensure(veto==sum(state_count.values()),'mismatched hard overlap')
        timeline.append(dict(frame=n,pose_cells=row['pose_cells'],missing=categories,
            missing_count=total,current_pairs=dict(state_count),latest_pairs_after_hard=dict(latest_count),
            inconsistent_measured_and_updated=eligible,
            minimum_unresolved_after_marking_inconsistent=total-eligible,
            minimum_unresolved_ignoring_all_historical_hard=total-veto))
    groups=[]
    for n in sorted({z['first_hard'] for z in records}):
        g=[z for z in records if z['first_hard']==n]
        f=[z['first_hard_details'] for z in g]
        groups.append(dict(frame=n,cells=len(g),pitch_pre_deg=header[n-2]['rpy_deg'][1],
            pitch_deg=header[n-1]['rpy_deg'][1],pitch_next_deg=header[n]['rpy_deg'][1],
            raw_current=sum(t['hits']>0 for t in f),raw_lower=sum(t['low_hits']>0 for t in f),
            raw_both=sum(t['hits']>0 and t['low_hits']>0 for t in f),
            first_hard_h=stats([t['h'] for t in f]),first_hard_h_low=stats([t['neighbour_h'] for t in f]),
            first_raw_z=stats([t['world_z'] for t in f if t['hits']]),
            first_hard_minus_later_mean_h=stats([z['first_hard_minus_later_mean_h'] for z in g
                                               if 'first_hard_minus_later_mean_h' in z]),
            later_mean_h=stats([z['after_last_hard']['mean_fresh_h'] for z in g
                                if z['after_last_hard']['fresh_scans']])))
    return dict(source=manifest['source'],cells=len(records),body_overlap_frames=manifest['hard_body_frames'],
                method='Equal weight per scan with non-body returns. XY edge ties within 20 micrometres omitted. '
                       'Later means stop at the first body overlap. A fresh height is a published posterior, '
                       'not an independent raw return. Filtered step-test heights are not transmitted.',
                scope='No per-beam timestamps or independent terrain truth. Correlation cannot identify motion '
                      'distortion, localization error, dynamic obstacles, or certify a release from the safety veto.',
                first_hard_frames=dict(Counter(z['first_hard'] for z in records)),
                first_hard_groups=groups,
                contamination=dict(
                    definition='Fixed first low-neighbour reference. Require both cells hit in the same scan. '
                               'Worst-case raw dz across the two sets >0.18 m confirms. Best-case <=0.18 m '
                               'is inconsistent with that positive step. Others mixed or unobserved. '
                               'A hard reappearance resets historical pair and fresh timestamps.',
                    states_all=dict(Counter(t['classification'] for z in records for t in z['states'])),
                    states_at_overlap=dict(Counter(t['classification'] for t in overlaps)),
                    latest_at_overlap=dict(Counter(t['latest'] for t in overlaps)),
                    latest_age_at_overlap=stats([r['latest_age_s'] for r in overlaps if r['latest_age_s']!=None]),
                    overlap_status=dict(Counter('me' if t['me'] else 'quality' if t['quality'] else 'other'
                                               for t in overlaps)),
                    eligible_observations=sum(r['inconsistent_measured_and_updated'] for r in timeline),
                    remaining_independent_quality=stats([r['missing'].get('quality',0) for r in timeline
                                                       if r['missing'].get('hard',0)]),
                    upper_bound_complete_body_frames_after_inconsistency_tag=sum(
                        r['minimum_unresolved_after_marking_inconsistent']==0 for r in timeline),
                    upper_bound_complete_body_frames_ignoring_all_historical_hard=sum(
                        r['minimum_unresolved_ignoring_all_historical_hard']==0 for r in timeline),
                    timeline=timeline,overlaps=overlaps),
                raw_comparison=dict(
                    reference='The minimum published me or hard height in the same 5x5 window at first veto. '
                              'This is the unfiltered observed height, not the private bilateral-filter result.',
                    lower_cells=len({tuple(z['first_hard_details']['neighbour_cell']) for z in records}),
                    first_same_scan_abs_dz=stats(first_pairs),later_same_scan_cells=len(paired_cells),
                    later_same_scan_timestamps=len({t['frame'] for t,q in later_pairs}),
                    later_same_scan_abs_dz=stats([abs(t['delta_m']) for t,q in later_pairs]),
                    later_cells_ever_gt_18cm=sum(z['paired_after_last_hard']['max']>.18 for z in paired_cells),
                    later_cells_median_gt_18cm=sum(z['paired_after_last_hard']['median']>.18 for z in paired_cells)),
                old_timestamps=len({t['ns'] for z in records for t in z['log'] if t['hits'] and t['hard']}),
                later_timestamps=len({t['ns'] for z in records for t in z['log'] if t['hits'] and
                    z['first_hard']<t['frame']<=z['first_overlap'] and not t['hard']}),
                with_raw_on_first_hard=sum(bool(z['first_hard_details']['hits']) for z in records),
                with_close_returns_before_or_at_first_hard=sum(near_body(z) for z in records),
                with_low_neighbour_raw_same_stamp=sum(bool(z['first_hard_details']['low_hits']) for z in records),
                with_fresh_before_or_at_first_overlap=sum(z['first_new_fresh'] is not None for z in records),
                after_raw_scan_counts=stats([z['after_to_first_overlap']['scans'] for z in records]),
                after_fresh_scan_counts=stats([z['after_to_first_overlap']['fresh_scans'] for z in records]),
                clean_later_raw_scans=stats([z['after_last_hard']['scans'] for z in records]),
                clean_later_fresh_scans=stats([z['after_last_hard']['fresh_scans'] for z in records]),
                before_overlap_seconds=dist('seconds_to_overlap'),
                first_hard_minus_later_mean_h=dist('first_hard_minus_later_mean_h'),
                first_minus_later={k:dist('first_minus_later_'+k) for k in ('world_z','rotation_z','base_z','body_z')},
                frames=header,records=records)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    print(json.dumps(audit(parser.parse_args().folder),indent=2,allow_nan=False))
