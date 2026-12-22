"""Trace historical-only parking cohorts and seek contradictory evidence in the same recording."""
from argparse import ArgumentParser
from collections import Counter,defaultdict
from itertools import combinations
from math import dist
from pathlib import Path
import json
import numpy as np

from archive_second import read_frame, digest, require, N, RAW, FROZEN, PINS
from audit_archive_history import GOAL, DIAMETER, raw_ranges
from audit_replay_footprint import zones
from scout_navigation.messages import decode_grid


def runs(values):
    out=[]
    for t in sorted(values):
        if not out or t>out[-1][1]+1:
            out.append([t,t])
        else:
            out[-1][1]=t
    return out


def related(rows,cells):
    """Merge timestamps sharing original anchors, joint scans or overlapping 5x5 neighborhoods."""
    owner={}
    parents={n:n for n in rows}
    def find(t):
        while parents[t]!=t:
            parents[t]=parents[parents[t]]
            t=parents[t]
        return t
    for n,qs in rows.items():
        for x,y in qs:
            rec=cells[x,y]
            keys=[('xy',x+i,y+j) for i in range(-2,3) for j in range(-2,3)]
            keys.extend(('scan',t) for t in [rec['anchor'],*rec['joint']])
            for k in keys:
                p=owner.setdefault(k,n)
                parents[find(n)]=find(p)
    out=defaultdict(list)
    for n in rows:
        out[find(n)].append(n)
    return [runs(v) for v in out.values()]


def origin(q,o,ground,lo,hi):
    a,b=o-q+25
    window=ground[a-2:a+3,b-2:b+3]
    i,j=map(int,np.unravel_index(np.nanargmin(window),window.shape))
    c,d=a+i-2,b+j-2
    delta=float(ground[a,b]-ground[c,d])
    require(delta>float(np.float32(.18)),'unexpected original step')
    rh,rl=np.isfinite(lo[a,b]),np.isfinite(lo[c,d])
    key=('high_only' if rh and not rl else 'low_only' if rl and not rh else 'neither'
         if not rh and not rl else 'confirmed' if lo[a,b]-hi[c,d]>.18 else 'mixed'
         if max(abs(lo[a,b]-hi[c,d]),abs(hi[a,b]-lo[c,d]))>.18 else 'below')
    return dict(pair=[q[0]+2-i,q[1]+2-j],delta_m=delta,source=key,
        raw_high_m=[float(lo[a,b]),float(hi[a,b])] if rh else None,
        raw_low_m=[float(lo[c,d]),float(hi[c,d])] if rl else None)


def audit(folder,history_file,sensitivity_file,rig):
    manifest=json.loads((folder/'manifest.json').read_text())
    for path,sign in PINS.items():
        require(digest(RAW/path)==sign==manifest['mapper_sources'][path],'pinned upstream drift')
    config=Path('src/scout_perception/scout_perception/mapper.json')
    require(digest(FROZEN/config)==manifest['source_sha256'][str(config)],'mapper drift')
    cfg=json.loads((FROZEN/config).read_text())['config']
    require(cfg['resolution']==.04 and cfg['time_variance']==.01 and cfg['max_ray_length']==2. and
        cfg['enable_deterministic_fusion'] and not cfg['enable_drift_compensation'],'mapper mode')
    h=json.loads(history_file.read_text())
    s=json.loads(sensitivity_file.read_text())
    ledger=list(map(json.loads,(folder/'frames.jsonl').read_text().splitlines()))
    require(len(ledger)==N and s['history_sha256']==digest(history_file) and
            s['index_sha256']==digest(folder/'frames.jsonl')==h['index_sha256'],'wrong archive')
    cases={tuple(r['q']):r for r in h['first_contacts']}
    cells={tuple(r['cell']):r for r in s['episodes']}
    old=json.loads(Path('evidence/perception/real_second_full.vX2DyW3E/footprint.json').read_text())
    require(digest(rig)==old['model_sha256'],'rig drift')
    model=json.loads(rig.read_text())['collisions']
    anchors=defaultdict(list)
    joints=defaultdict(list)
    contacts=defaultdict(list)
    for q,rec in cells.items():
        anchors[rec['anchor']].append(q)
        for t in rec['joint']:
            joints[t].append(q)
        contacts[rec['first_contact']].append(q)
    # Select relevant cells by actual parking events, then trace earlier and later scans.
    rows={}
    candidate={}
    cohort=set()
    from audit_archive_history import load_status
    for n,row in enumerate(h['rows'],1):
        if row['category']!='historical_hard':
            continue
        x=json.loads(load_status(folder,ledger[n-1]).data)
        body=set().union(*zones(tuple(x['measured_pose']),model).values())
        members={q for q in body&cells.keys() if cells[q]['first_contact']<=n}
        require(len(members)==row['missing'],'exclusive membership drift')
        rows[n]=members
        cohort.update(members)
        if row['candidate_visits'].get('diameter')==row['missing']:
            candidate[n]=members
    possible=set().union(*candidate.values())
    last_candidate={q:max(n for n,members in candidate.items() if q in members) for q in possible}
    intervening=[]
    traces={q:dict(cell=q,pair=cases[q]['low'],anchor=cells[q]['anchor'],contact=cells[q]['first_contact'],
        first_hard=None,hard_frames=0,post_contact=Counter(),first_after={},views={}) for q in cohort}
    distances=[]
    sensor={}
    active=set()
    for n,record in enumerate(ledger,1):
        msgs=read_frame(folder,record)
        p=decode_grid(msgs['ht'])
        file=folder/'detail'/f'{n:04}.npz'
        require(digest(file)==record['sha256']['detail'],'native data changed')
        with np.load(file,allow_pickle=False) as data:
            lo,hi,_=raw_ranges(data)
            ground=data['ground']
            anchor=data['anchor']
            o=120+anchor
            sensor[n]=data['lidar'][:2,3].tolist()
            if 210<=n<=246:
                gap=np.maximum(abs(np.asarray(sensor[n])-np.array(GOAL)*.04)-.02,0.)
                distances.append(float(np.linalg.norm(gap)))
            use=data['bins'][:,2]==1
            xy=data['world'][use,:2]
            ids=data['bins'][use,0].astype(int)
            ij=np.stack((291-ids//293,291-ids%293),axis=1)
            margins=.02-abs(xy-.04*(anchor+145-ij)).max(axis=1)
            buffer=np.full(lo.shape,np.inf)
            np.minimum.at(buffer,tuple(ij.T),margins)
        for q in set(map(tuple,(o-np.argwhere(p['hard'])).tolist()))&cohort:
            rec=traces[q]
            rec['hard_frames']+=1
            if rec['first_hard'] is None:
                rec['first_hard']=n
                rec['original']=origin(q,o,ground,lo,hi)
            if n>rec['contact'] and 'recurrence' not in rec:
                rec['recurrence']=dict(frame=n,**origin(q,o,ground,lo,hi))
        for q in set(anchors[n])&cohort:
            rec=traces[q]
            i,j=o-q
            event=origin(q,o,ground,lo,hi)
            require(p['hard'][i,j] and event['pair']==rec['pair'],'wrong anchor')
            rec.update(event)
        for q in set(joints[n])&cohort:
            rec=traces[q]
            a,b=o-q+25
            c,d=o-rec['pair']+25
            edge=float(min(buffer[a,b],buffer[c,d]))
            require(np.isfinite(edge),'missing joint endpoint')
            rec['views'][n]=edge
        # Later data can contradict a release hypothesis; never count it as support at first contact.
        hits=set(map(tuple,(anchor+145-np.argwhere(np.isfinite(lo))).tolist()))
        for q in (active&hits)|set(map(tuple,(o-np.argwhere(p['hard'])).tolist()))&active:
            rec=traces[q]
            i,j=o-q
            a,b=i+25,j+25
            c,d=o-rec['pair']+25
            flags=[]
            if 0<=i<241 and 0<=j<241 and p['hard'][i,j]:
                flags.append('hard_again')
            if np.isfinite(lo[a,b]) and 2<=a<289 and 2<=b<289:
                flags.append('new_native_high')
                window=lo[a-2:a+3,b-2:b+3].copy()
                window[2,2]=np.inf
                if hi[a,b]-window.min()>.18:
                    flags.append('possible_any_step')
                if lo[a,b]-window.min()>.18:
                    flags.append('high_above_neighbor')
                if np.isfinite(lo[c,d]):
                    flags.append('new_pair')
                    if (n<=last_candidate.get(q,0) and 25<=c<266 and 25<=d<266 and
                        0<=i<241 and 0<=j<241 and p['fresh'][i,j] and p['fresh'][c-25,d-25]):
                        intervening.append(dict(cell=q,frame=n))
                    if lo[a,b]-hi[c,d]>.18:
                        flags.append('confirmed_pair')
                    if max(abs(lo[a,b]-hi[c,d]),abs(hi[a,b]-lo[c,d]))>.18:
                        flags.append('inconsistent_pair')
            rec['post_contact'].update(flags)
            for key in flags:
                rec['first_after'].setdefault(key,n)
        active.update(set(contacts[n])&cohort)
    require(min(distances)>cfg['max_ray_length']+.0001,'cannot exclude visibility cleanup')
    for q,rec in traces.items():
        width=max((min(rec['views'][a],rec['views'][b]) for a,b in combinations(rec['views'],2)
                  if dist(sensor[a],sensor[b])>=DIAMETER),default=None)
        rec['paired_bin_margin_m']=width
        rec['eligible']=cells[q]['eligible']
        rec['single_scan_dependent']=bool(cells[q]['critical_joint'])
        require(rec['first_hard'] and (not rec['eligible'] or width is not None),'missing evidence')
    def describe(group):
        records=[traces[q] for q in group]
        return dict(cells=len(records),first_hard_support=dict(Counter(r['original']['source'] for r in records)),
            first_hard_timestamps=len({r['first_hard'] for r in records}),
            changed_pair=sum(r['original']['pair']!=r['pair'] for r in records),
            anchor_support=dict(Counter(r['source'] for r in records)),
            anchor_timestamps=len({r['anchor'] for r in records}),eligible=sum(r['eligible'] for r in records),
            earlier_hard_seen=sum(r['first_hard']<r['anchor'] for r in records),
            post_contact_cell_counts=dict(sum((Counter(r['first_after'].keys()) for r in records),Counter())),
            count_dependent_on_a_single_scan=sum(r['single_scan_dependent'] for r in records))
    return dict(archive=folder.name,history_sha256=digest(history_file),sensitivity_sha256=digest(sensitivity_file),
        scope='One real trajectory, one recording, no independently registered field replicate. Event components '
            'merge common 5x5 areas or common support/anchor timestamps. These are not independent trials. '
            'Bin margin protects only the XY of observed endpoints under a uniform bounded per-axis error, '
            'not calibration, missing returns, correspondence or ground identity. Later observations are diagnostic only.',
        goal_bounds=dict(last_fresh=210,through=246,min_horizontal_distance_to_whole_cell_m=min(distances),
            minimum_since_211_m=min(distances[1:]),max_ray_length_m=cfg['max_ray_length'],
            native_hits_211_to_246=sum(len(r['native_z_m']) for r in s['goal']['rows'] if r['frame']>210),
            per_record_variance_increment=cfg['time_variance'],increments_until_last_supported=22,
            increments_until_rejection=23,variance_at_210_open_lower_approx=.02,variance_at_210_closed_upper_approx=.03,
            interpretation='No new endpoint and no reachable cleanup ray after the last measured update. Without '
              'new hits only the age term can cross the gate. This interval follows from two adjacent gate states '
              'and float32 rounding, not a saved posterior or physical safety information.'),
        exclusive=dict(frames=len(rows),ranges=runs(rows),components=related(rows,cells),**describe(cohort)),
        all_diameter_cells=describe({q for q in cohort if cells[q]['eligible']}),
        full_static_candidates=dict(frames=len(candidate),ranges=runs(candidate),components=related(candidate,cells),
            **describe(possible),members={n:sorted(qs) for n,qs in candidate.items()},
            later_joint_before_final_overlap=intervening,
            whole_frame_min_xy_margin_mm={str(mm):[n for n,qs in candidate.items()
                if all(traces[q]['paired_bin_margin_m']>=mm/1000 for q in qs)] for mm in (.02,1,2,5,10)},
            leave_any_one_support=[n for n,qs in candidate.items() if not any(cells[q]['critical_joint'] for q in qs)]),
        traces=[traces[q] for q in sorted(traces)])


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    for key in ('folder','history_file','sensitivity_file'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--rig',type=Path,default=Path('evidence/perception/rig_geometry.json'))
    a=parser.parse_args()
    print(json.dumps(audit(a.folder,a.history_file,a.sensitivity_file,a.rig),allow_nan=False,separators=(',',':')))
