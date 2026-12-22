"""Reconcile archived, fixed-trajectory parking refusals and test documented re-observation criteria.

Nothing is sent to the planner. Missing evidence and all hard flags remain untouched.
"""
from argparse import ArgumentParser
from collections import Counter,defaultdict
from math import dist
from pathlib import Path
import json
import numpy as np

from archive_second import read_frame,digest,require,reference,N,REF
from audit_replay_footprint import zones,region
from scout_navigation.messages import decode_grid
from scout_navigation import storage

WIDTH=.11653
DIAMETER=.32918
GOAL=(-273,-175)
KINDS=('two','width','diameter','clean','window','all_fresh','current','measured_now')


def raw_ranges(data):
    bins=data['bins']
    active=bins[:,2]==1
    xyz=data['world'][active]
    require(np.all(bins[active,1]==1),'in-map beam was not valid')
    ids=bins[active,0].astype(int)
    i,j=291-ids//293,291-ids%293
    require(((i>=0)&(j>=0)&(i<291)&(j<291)).all(),'native bin outside inner map')
    lo=np.full((291,291),np.inf)
    hi=-lo
    np.minimum.at(lo,(i,j),xyz[:,2])
    np.maximum.at(hi,(i,j),xyz[:,2])
    delta=abs(xyz[:,:2]-.04*(data['anchor']+145-np.stack((i,j),axis=1)))
    require(np.max(delta)<.0201,'native geometry mismatch')
    edge=np.zeros_like(lo,dtype=bool)
    edge[i[np.any(delta>=.02-.00002,axis=1)],j[np.any(delta>=.02-.00002,axis=1)]]=True
    return lo,hi,edge


class Evidence:
    def __init__(self,n,q,pair,delta):
        self.n=n
        self.q=q
        self.pair=pair
        self.delta=delta
        self.mixed=self.confirmed=0
        self.records=[]
        self.span=self.clean_span=self.window_span=self.complete_span=0.
        self.first_overlap=None

    def update(self,n,origin,sensor,p,limits):
        i,j=origin[0]-self.q[0],origin[1]-self.q[1]
        a,b=origin[0]-self.pair[0],origin[1]-self.pair[1]
        if min(i,j,a,b)<0 or max(i,j,a,b)>=241:
            return
        lo,hi,edge=limits
        h=i+25,j+25
        l=a+25,b+25
        if not (np.isfinite(lo[h]) and np.isfinite(lo[l])):
            return
        lower=lo[h]-hi[l]
        upper=hi[h]-lo[l]
        if lower>.18:
            self.confirmed+=1
            return
        if max(abs(lower),abs(upper))>.18:
            self.mixed+=1
            return
        if not (p['fresh'][i,j] and p['fresh'][a,b] and p['me'][i,j] and p['me'][a,b]):
            return
        clean=not (edge[h] or edge[l])
        whole=2<=i<=238 and 2<=j<=238
        sl=np.s_[i-2:i+3,j-2:j+3]
        window=bool(whole and p['me'][sl].all())
        fresh=bool(whole and p['fresh'][sl].all())
        for rec in self.records:
            d=dist(sensor,rec['sensor'])
            self.span=max(self.span,d)
            if clean and rec['clean']:
                self.clean_span=max(self.clean_span,d)
            if window and rec['window']:
                self.window_span=max(self.window_span,d)
            if fresh and rec['fresh']:
                self.complete_span=max(self.complete_span,d)
        self.records.append(dict(n=n,sensor=sensor,clean=clean,window=window,fresh=fresh,
                                 lower_m=float(lower),upper_m=float(upper)))

    def flags(self,n,me):
        if self.confirmed or self.mixed:
            return {'measured_now'} if me else set()
        tests=dict(two=len(self.records)>=2,width=self.span>=WIDTH,diameter=self.span>=DIAMETER,
                   clean=self.clean_span>=DIAMETER,window=self.window_span>=DIAMETER,
                   all_fresh=self.complete_span>=DIAMETER,
                   current=self.span>=DIAMETER and self.records[-1]['n']==n,measured_now=me)
        return {k for k,v in tests.items() if v}


def classify(x,p,tiles):
    o=120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)
    storage.update(tiles,int(o[0]),int(o[1]),p['me'],p['ob'],p['hard'],p['fresh'],
                   p['me']&p['v']&~p['ob'],p['s'])
    layers={k:storage.Cells(tiles,k) for k in ('direct','veto','hard','measured_seen')}
    require(len(layers['direct'])==x['direct'],'direct evidence count')
    return tuple(map(int,o)),layers


def audit(folder,rig_path):
    manifest=json.loads((folder/'manifest.json').read_text())
    old=reference()
    bounds=json.loads((REF/'footprint.json').read_text())['history_only']
    previous={r['frame']:r for r in bounds['rows']}
    require(digest(rig_path)==json.loads((REF/'footprint.json').read_text())['model_sha256'],'geometry changed')
    discrepancies=[]
    paired_now=Counter()
    overlap_quality=Counter()
    rg=json.loads(rig_path.read_text())['collisions']
    # Only select the cohort offline. No later mask or pose changes the evidence
    # available to any earlier timestamp.
    ledger=list(map(json.loads,(folder/'frames.jsonl').read_text().splitlines()))
    require(len(ledger)==N==manifest['frames'],'wrong sample size')
    poses=[json.loads(load_status(folder,v).data)['measured_pose'] for v in ledger]
    areas=[zones(tuple(q),rg) for q in poses]
    track={GOAL}
    for z in areas:
        track.update(*z.values())
    visits=defaultdict(Counter)
    frames=defaultdict(Counter)
    eligible=Counter()
    total_episodes=Counter()
    strata=Counter()
    summary=[]
    details=[]
    active={}
    tiles={}
    goal=[]
    goal_visible=[]
    goal_refusals=[]
    hard_first={}
    mismatch=[]
    for n,(record,prior,z) in enumerate(zip(ledger,old,areas,strict=True),1):
        msgs=read_frame(folder,record)
        x=json.loads(msgs['navigation_status'].data)
        require(n==x['version']==record['frame'] and x['stamp_ns']==prior['ns']==record['ns'],'clock')
        p=decode_grid(msgs['ht'])
        o,layers=classify(x,p,tiles)
        file=folder/'detail'/f'{n:04}.npz'
        require(digest(file)==record['sha256']['detail'],'internal data changed')
        with np.load(file,allow_pickle=False) as data:
            require(data['ns']==record['ns'],'detail timestamp')
            limits=raw_ranges(data)
            ground=data['ground']
            sensor=data['lidar'][:2,3].tolist()
        current=set(map(tuple,(np.asarray(o)-np.argwhere(p['hard'])).tolist()))
        for q in current&track:
            i,j=o[0]-q[0]+25,o[1]-q[1]+25
            w=ground[i-2:i+3,j-2:j+3]
            di,dj=map(int,np.unravel_index(np.nanargmin(w),w.shape))
            low=(q[0]+2-di,q[1]+2-dj)
            delta=float(ground[i,j]-w[di,dj])
            require(delta>float(np.float32(.18)),'recorded hard reference mismatch')
            hard_first.setdefault(q,n)
            active[q]=Evidence(n,q,low,delta)
        for q,r in active.items():
            if r.n<n:
                r.update(n,o,sensor,p,limits)
        if 0<=o[0]-GOAL[0]<241 and 0<=o[1]-GOAL[1]<241:
            goal_visible.append(n)
            ij=o[0]-GOAL[0],o[1]-GOAL[1]
            key=tuple(bool(p[k][ij]) for k in ('me','ob','hard','fresh'))+(GOAL in layers['veto'],)
            if not goal or key!=goal[-1]['key']:
                h=p['h'][ij]
                goal.append(dict(frame=n,key=key,height_m=float(h) if np.isfinite(h) else None))
        if x['status']=='unsupported_pose' and x['why']==['obstacle',list(GOAL)]:
            goal_refusals.append(dict(frame=n,in_window=bool(goal_visible and n==goal_visible[-1]),
                direct=GOAL in layers['direct'],hard=GOAL in layers['hard'],veto=GOAL in layers['veto']))
        body=set().union(*z.values())
        missing=body-layers['direct']
        label=Counter()
        cover=Counter()
        eligible_measured=Counter()
        strictest=Counter()
        exact_regions=Counter()
        quality_with_old=0
        here=defaultdict(set)
        reasons=Counter()
        for q in sorted(missing):
            i,j=o[0]-q[0],o[1]-q[1]
            kind=('current_hard' if p['hard'][i,j] else 'quality' if p['ob'][i,j] else
                  'historical_hard' if q in layers['hard'] else 'latched_quality' if q in layers['veto']
                  else 'lost' if q in layers['measured_seen'] else 'never')
            label[kind]+=1
            name=region(q,z)
            visits[kind][name]+=1
            here[kind].add(name)
            if q in layers['hard']:
                require(q in active,'missing historical episode')
            if kind=='quality' and q in layers['hard']:
                quality_with_old+=1
                overlap_quality[name]+=1
            if kind!='historical_hard':
                continue
            exact_regions[name]+=1
            r=active[q]
            marks=r.flags(n,bool(p['me'][i,j]))
            why=('confirmed' if r.confirmed else 'mixed' if r.mixed else
                 'no_joint' if not r.records else 'one' if len(r.records)<2 else
                 'short' if r.span<DIAMETER else 'separated')
            reasons[why]+=1
            if r.first_overlap is None:
                r.first_overlap=n
                total_episodes[why]+=1
                details.append(dict(q=q,low=r.pair,anchor_frame=r.n,anchor_difference_m=r.delta,
                    first_overlap=n,region=name,why=why,baseline_m=r.span,records=len(r.records),
                    measured=bool(p['me'][i,j]),repeated=r.confirmed,mixed=r.mixed,
                    first_joint=r.records[0]['n'] if r.records else None,
                    last_joint=r.records[-1]['n'] if r.records else None))
            for k in marks:
                cover[k]+=1
                if p['me'][i,j]:
                    eligible_measured[k]+=1
            if r.records and r.records[-1]['n']==n:
                paired_now[why]+=1
            if 'diameter' in marks and p['me'][i,j]:
                if 'clean' in marks and 'window' in marks:
                    # These are separate pair-existence tests, not necessarily
                    # the same two timestamps. Never infer a usable observation.
                    strictest['separate_clean_and_window']+=1
                if 'all_fresh' in marks:
                    strictest['fresh_window']+=1
        if label!=Counter(prior['failure_categories']) or len(missing)!=prior['missing']:
            mismatch.append(n)
        key='+'.join(sorted(label)) or 'complete'
        if key=='historical_hard':
            exact_regions['all_wheels']=exact_regions['tangent']+exact_regions['wheel_shadow']
            if n not in previous or any(not a<=exact_regions[k]<=b for k,(a,b) in previous[n]['limits'].items()):
                discrepancies.append(n)
            here['only_historical_hard']=here['historical_hard']
            for name in here['only_historical_hard']:
                visits['only_historical_hard'][name]+=len(z[name]&missing)
        strata[key]+=1
        for k in here:
            frames[k].update(here[k])
            if here[k]&{'wheel_shadow','tangent'}:
                frames[k]['any_wheel']+=1
        for k in KINDS:
            if missing and cover[k]==len(missing):
                eligible[k]+=1
        summary.append(dict(frame=n,missing=len(missing),category=key,totals=dict(label),
            historical_zone_count=dict(exact_regions),quality_also_hard=quality_with_old,
            measured_candidates=dict(eligible_measured),combined_candidates=dict(strictest),
            historical_disposition=dict(reasons),candidate_visits=dict(cover)))
    return dict(run=folder.name,index_sha256=digest(folder/'frames.jsonl'),
        scope='Diagnostic only. Geometry and incoming native beam evidence, never an authorisation to drive. '
            'Classes prioritise current flags over old flags. Uncertainty intervals do not include calibration. '
            'Only the last hard in a world cell starts each exposure period. Future poses select the cohort only.',
        same_input_timeline_differences=mismatch,category_frames=dict(strata),zone_visits=visits,
        prior_bounds_violations=discrepancies,earlier_exclusive_frames_missing=sorted(set(previous)-{
            t['frame'] for t in summary if t['category']=='historical_hard'}),
        quality_and_old_hard_visits_by_region=overlap_quality,current_paired_raw_and_fresh=paired_now,
        static_upper_bounds_measured_now={k:sum(bool(r['missing']) and
            r['measured_candidates'].get(k,0)==r['missing'] for r in summary) for k in KINDS},
        frames_intersecting_zone=frames,episodes=dict(total_episodes),
        goal_cell=dict(cell=GOAL,first_hard=hard_first.get(GOAL),fields=['me','ob','hard','fresh','latched_veto'],
                       visible_frames=goal_visible,transitions=goal,refusals=goal_refusals),
        static_upper_bounds={k:eligible[k] for k in KINDS},
        historical_visits_by_result=dict(sum((Counter(r['historical_disposition']) for r in summary),Counter())),
        candidate_visits=dict(sum((Counter(r['candidate_visits']) for r in summary),Counter())),
        rows=summary,first_contacts=details)


def load_status(folder,row):
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    f=folder/'frames'/f"{row['frame']:04}"/'navigation_status.cdr'
    require(digest(f)==row['sha256']['navigation_status'],'status checksum')
    return deserialize_message(f.read_bytes(),String)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--rig',type=Path,default=Path('evidence/perception/rig_geometry.json'))
    args=parser.parse_args()
    print(json.dumps(audit(args.folder,args.rig),indent=2,allow_nan=False))
