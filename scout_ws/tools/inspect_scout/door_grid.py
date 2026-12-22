"""Derive the two Indoor maps from each observed HT frame. Offline reads only."""
from hashlib import sha256
import json
from math import hypot
from zipfile import ZipFile

import numpy as np
from door_hubs import grid
from draw import OUT, S, WS, require, sha
from long_cross import compute, rectangle, PHYSICAL, NAV, point

SIM = WS/'evidence/sim'
ROOT = SIM/'indoor_door_detour01'
# World [y, x] storage with increasing metric coordinates.
X0, X1, Y0, Y1 = -125, 200, -125, 450
NS = 100_000_000
EXTENT = X0, X1, Y0, Y1


def read():
    source = json.loads((OUT/'door_runs.json').read_text())['detour']
    legs = json.loads((OUT/'door_hubs.json').read_text())['detour']['legs']
    traj = source['frames']
    end = source['checks']['complete_prefix_frames']
    require(end==469 and all(t['complete_tick'] for t in traj[:end]),'synchronous cutoff')
    meta = json.loads((ROOT/'rejection_cdr.json').read_text())
    msgs = [json.loads(l) for l in (ROOT/'audit.jsonl').read_text().splitlines()]
    ht = {q['stamp_ns']:q for q in msgs if q['topic']=='ht'}
    nav = {q['result']['stamp_ns']:q['result'] for q in msgs if q['topic']=='navigation_status'}
    states = {s:np.zeros((Y1-Y0+1,X1-X0+1),bool)
              for s in ('direct','ever','hard','veto','scored','driven','seen')}
    cy,cx=np.mgrid[Y0:Y1+1,X0:X1+1]
    prior=(4*abs(cy)+2)**2+(4*abs(cx)+2)**2<=300**2
    require(prior.sum()==17393,'prior size')
    first, the_maps, frames, hubs = {}, {}, [], {}
    with ZipFile(ROOT/'rejection_cdr.zip') as archive:
        for n,t in enumerate(traj[:end],1):
            ns=t['stamp_ns']
            r,q=nav[ns],ht[ns]
            require(r['map_ns']==r['plan_ns']==ns==n*NS,'wrong timestep')
            a,valid,flags,rec=grid(archive,meta,q)
            require(rec['sha256']==t['ht_sha256'],'archive SHA')
            x,y=[round(t/S) for t in q['center'][:2]]
            ix=np.s_[y-120-Y0:y+121-Y0,x-120-X0:x+121-X0]
            require(states['direct'][ix].shape==(241,241),'world bounds')
            # Wire index runs along -x first and -y second, convert to [y,x].
            data={k:a[k][::-1,::-1].T.astype(bool) for k in flags}
            me,ob,hard,fresh=[data[k] for k in ('me','ob','hard','fresh')]
            require(not ((hard&~ob)|(fresh&~me)|(me&ob)).any(),'inconsistent masks')
            states['hard'][ix] |= hard
            states['veto'][ix] &= ~fresh
            states['veto'][ix] |= ob | states['hard'][ix]
            states['direct'][ix] = me & ~states['veto'][ix]
            states['ever'][ix] |= me
            states['seen'][ix] |= me | states['hard'][ix]
            states['scored'][ix] = valid[::-1,::-1].T
            i,j=compute(t,traj[max(0,n-2)],return_sweep_indices=True)
            inds=(j-Y0,i-X0)
            states['driven'][inds]=True
            untraversed=states['direct'] & ~states['driven']
            counts={k:int(v.sum()) for k,v in states.items()}
            counts['untraversed']=int(untraversed.sum())
            for k,key in [('direct','direct'),('ever','measured_cells'),('seen','observed_cells'),
                          ('veto','veto'),('scored','scored'),('untraversed','untraversed_cells')]:
                require(counts[k]==r[key],f'v{n} {k} {counts[k]} != {r[key]}')
            eligible=(prior[inds] & ~states['direct'][inds] & ~states['veto'][inds])
            support=[len(i),int(states['direct'][inds].sum()),int(eligible.sum())]
            require(support==[r[f'executed_{k}_cells'] for k in ('support','measured','prior')],f'v{n} support')
            require(round(counts['ever']*S**2,4)==r['measured_m2'],'area mismatch')
            for tag,cond in [('centre_outside',hypot(t['x'],t['y'])>3+1e-8),
                             ('body_outside',rectangle(point(t),PHYSICAL)['nearest_m']>3+1e-8),
                             ('planning_outside',rectangle(point(t),NAV)['nearest_m']>3+1e-8),
                             ('all_measured_sweep',support[0]==support[1])]:
                if cond: first.setdefault(tag,n)
            if n in (45,end):
                # Categorical display only. Veto takes precedence. Prior is not a measurement.
                image=np.zeros(prior.shape,'uint8')
                image[untraversed]=1
                image[states['direct'] & states['driven']]=2
                image[states['veto']]=3
                the_maps[n]=image
                counts['max_direct_y_m']=float(cy[states['direct']].max()*S)
                counts['max_ever_y_m']=float(cy[states['ever']].max()*S)
                counts['max_seen_y_m']=float(cy[states['seen']].max()*S)
            for leg in legs:
                if n!=leg['frame']:continue
                gx,gy=leg['grid_xy']
                ind=gy-Y0,gx-X0
                e={k:bool(v[ind]) for k,v in states.items()}
                e.update(prior=bool(prior[ind]),within_3m=hypot(gx,gy)*S<=3,
                         untraversed=bool(untraversed[ind]),grid_xy=[gx,gy])
                if leg['is_roadmap_hub']:
                    require(e['untraversed'] and e['scored'] and leg['roadmap_unvisited'],f'v{n} conflict')
                hubs[n]=e
            frames.append(dict(frame=n,stamp_ns=ns,**counts,measured_m2=r['measured_m2'],
                               swept_support_measured_prior=support))
    return dict(world_index_bounds=EXTENT,cell_m=S,frame_id='map',frames=frames,
                first_frame=first,selected_endpoints=hubs,source_hashes={
                    str(p.relative_to(WS)):sha(p) for p in (OUT/'door_runs.json',OUT/'door_hubs.json',
                     ROOT/'audit.jsonl',ROOT/'rejection_cdr.json')},
                archive_sha256=meta['sha256'],
                map_sha256={n:sha256(v.tobytes()).hexdigest() for n,v in the_maps.items()},
                classes={'0':'no current direct support or veto','1':'direct, outside cumulative executed sweep',
                         '2':'direct, within cumulative executed sweep','3':'veto including quality rejections'},
                scope='Detour, contiguous complete frames only. World y and x indices increase from the lower left. '
                      'Direct and current veto follow recorded HT update order. The prior is excluded from direct. '
                      'Sweeps are geometric reconstructions, checked against every issued count. No mesh input.'),the_maps


if __name__=='__main__':
    report,maps=read()
    np.savez_compressed(OUT/'door_grid.npz',**{f'frame_{n}':a for n,a in maps.items()})
    (OUT/'door_grid.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(report['first_frame'],report['frames'][44],report['frames'][-1])
