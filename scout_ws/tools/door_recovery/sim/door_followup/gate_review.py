"""Post-shutdown evidence only. Strict historical passage and finite-section checks stay separate."""
from argparse import ArgumentParser
from hashlib import sha256
from math import ceil,cos,hypot,remainder,sin,tau
from pathlib import Path
import json
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'door_preflight'))
from check_passage import half_extents
from continuous_overlap import polygon,center_segment_hits
from overlap import clip

EPS=1.e-9
TICK=100_000_000


def width_bound(rows,a,b,xs,ys):
    """Return a certified lower bound on side clearance over this complete attempt.

    Do not clip to the x interval. Every point of the transported envelope in
    the y band counts, including a path that went around the side.
    """
    radius=hypot(a,b)
    bound=None
    pieces=0
    for p,q in zip(rows,rows[1:]):
        dx,dy=q['x']-p['x'],q['y']-p['y']
        w=remainder(q['yaw']-p['yaw'],tau)
        n=max(1,ceil(abs(w)*radius/0.0001))
        extra=2*radius*sin(abs(w)/(4*n))+1.e-12
        for j in range(n):
            t=(j+.5)/n
            yaw=p['yaw']+w*t
            x,y=p['x']+dx*t,p['y']+dy*t
            aa=a+extra+abs(dx*cos(yaw)+dy*sin(yaw))/(2*n)
            bb=b+extra+abs(dy*cos(yaw)-dx*sin(yaw))/(2*n)
            band=clip(clip(polygon(x,y,yaw,aa,bb),1,ys[0],1),1,ys[1],-1)
            if not band:
                continue
            margin=min(min(u-xs[0],xs[1]-u) for u,v in band)
            bound=margin if bound is None else min(bound,margin)
            pieces+=1
    return bound,pieces


def assess(folder):
    def read(name):
        return json.loads((folder/(name+'.json')).read_text())
    old,fin,con,ver,control,history=(read(k) for k in
        ['passage','finite_overlap','continuous_overlap','verdict','controller','history'])
    raw=(folder/'trajectory.jsonl').read_bytes()
    rows=list(map(json.loads,raw.splitlines()))
    fixture=json.loads((HERE.parent/'door_preflight/geometry.json').read_text())
    assert sha256(raw).hexdigest()==old['trajectory_sha256']==fin['trajectory_sha256']==con['trajectory_sha256']==history['sha256']['trajectory.jsonl']
    assert old['trajectory_issues']==[] and old['scene_sweep']['bound_to_run'] and old['poses']==len(rows)==fin['records']
    assert fixture['mesh_sha256']==con['mesh_sha256'] and fixture['opening']==con['opening']
    assert all(q['stamp_ns']==i*TICK for i,q in enumerate(rows,1))
    assert all(not (abs(q['turn_rad'])>EPS and abs(q['signed_m'])>EPS) for q in rows)
    xs,ys=(con['opening'][k] for k in ('x_m','y_m'))
    nav={q['source_status']['stamp_ns']//TICK:q['source_status'] for q in rows[1:] if q.get('source_status')}
    def supports(first,last):
        seq=[nav.get(i) for i in range(first,last+1)]
        missing=[i for i,r in enumerate(seq,first) if not r or r['stamp_ns']!=r['map_ns'] or r['stamp_ns']!=r['plan_ns'] or r['version']!=i]
        counts=[r['executed_support_cells'] for r in seq if r]
        bad=[i for i,r in enumerate(seq,first) if r and
             (r['executed_support_cells']<=0 or r['executed_measured_cells']!=r['executed_support_cells']
              or any(r['executed_'+k+'_cells'] for k in ['prior','unsupported','hard','expired_prior']))]
        return dict(first=first,last=last,missing=missing,not_entirely_measured=bad,fully_measured=not (missing or bad),
                    cell_range=[min(counts),max(counts)] if counts else None)
    def inside(r):
        return xs[0]+EPS<r['x']<xs[1]-EPS and ys[0]+EPS<r['y']<ys[1]-EPS
    centres=[i for i,q in enumerate(rows,1) if inside(q)]
    segments=[i for i,(p,q) in enumerate(zip(rows,rows[1:]),1) if center_segment_hits(p,q,xs,ys)]
    assert segments==con['centre_inside_segment_starts']
    first_y=next(((i,[q['x'],q['y']]) for i,q in enumerate(rows,1) if q['y']>=ys[0]),None)
    over_y=[q['x'] for q in rows if ys[0]<=q['y']<=ys[1]]
    verdicts={}
    for kind,dims in fixture['envelopes'].items():
        a,b=dims['length_m']*.5,dims['width_m']*.5
        prior=centre=None
        attempts=[]
        for i,q in enumerate(rows,1):
            _,hy=half_extents(q['yaw'],a,b)
            below=q['y']+hy<ys[0]-EPS
            above=q['y']-hy>ys[1]+EPS
            if prior is not None and centre is None and inside(q):
                centre=i
            if (below or above) and centre is not None:
                bound,pieces=width_bound(rows[prior-1:i],a,b,xs,ys)
                support=supports(prior,i)
                attempts.append(dict(approach=prior,first_centre=centre,terminal=i,
                    terminal_side='far' if above else 'approach',support=support,
                    min_side_lower_m=bound,pieces=pieces,
                    positive_bound=bool(bound is not None and bound>EPS)))
            if below or above:
                prior=i if below else None
                centre=None
        if centre is not None:
            attempts.append(dict(approach=prior,first_centre=centre,terminal=None,terminal_side='unfinished'))
        whole=[s for s in attempts if s['terminal_side']=='far']
        positive=[s for s in whole if s['positive_bound']]
        finite=True if positive else (None if whole else False)
        events=fin['events'][kind]
        r=con['envelopes'][kind]
        coverage=[]
        for event in events:
            low,high=event['first']['frame'],event['last']['frame']
            coverage.append(dict(first=low,last=high,end=event['end'],max_sampled_depth_m=event['max_depth']['depth_m'],
                support_including_bracketing_readbacks=supports(max(1,low-1),min(len(rows),high+1))))
        ready=(ver['run_evidence_complete_for_motion'] and ver['continuous_sweep_and_wheel_probes']
               and control['raw_and_controller_prefix']==len(rows)-1 and not control['observer_conflicting'])
        verdicts[kind]=dict(registered_entry=old['passage'][kind]['entered'],
            registered_passage=old['passage'][kind]['passed'],positive_area_events=coverage,
            deepest_m=r.get('greatest_depth_interval_m'),minimum_lateral_m=r.get('minimum_lateral_clearance_interval_m'),
            centre_attempts=attempts,finite_section_passage=finite,
            independently_verified_finite_passage=(bool(ready and any(x['support']['fully_measured'] for x in positive))
                                                   if finite is not None else None))
    return dict(run=folder.name,trajectory_sha256=con['trajectory_sha256'],mesh_sha256=con['mesh_sha256'],
                first_strict_centre=centres[0] if centres else None,centre_frames=len(centres),
                segments_touching_closed_aperture=len(segments),first_centre_at_or_beyond_entry_y=first_y,
                x_span_at_aperture_y_m=[min(over_y),max(over_y)] if over_y else None,
                min_recorded_centre_to_entry_m=old['minimum_recorded_centre_to_entry_m'],
                aperture=verdicts,arrival=ver['arrival']['confirmed'],end_pose=ver['arrival']['last_xyyaw'],
                scope='Additional geometry evidence. No changes to the registered criterion. Null means inconclusive. '
                      'Positive-area overlap, centre inside, complete passage and final arrival are separate outcomes.')


if __name__=='__main__':
    p=ArgumentParser()
    p.add_argument('folder',type=Path)
    print(json.dumps(assess(p.parse_args().folder),indent=2,allow_nan=False))
