"""No controller, ROS or inference. Reconstruct the two recorded ingress checks."""
from collections import Counter
import json
from math import cos, sin, degrees
from pathlib import Path

import numpy as np
from draw import Page, OUT, WS, DATA, INK, MUTED, TRACK, ACCENT, BG, require, sha
from long_cross import compute, rectangle, NAV

BAG=DATA/'real_second.liPC4LnS'
TILES={'support':'#559F94','unscored':'#E6B646','never':'#CFDBE3','quality':'#B33E57',
       'history':'#67378B','low':'#B04A0A','outside':'#F3F6F7','connector':'#C77617'}
CLASSES={'unknown_only':'never','never':'never','unknown_and_quality':'mixed','never+quality':'mixed',
         'quality':'quality','quality_only':'quality','hard+quality':'history',
         'connector':'connector','accepted':'accepted'}
TILES.update(mixed='#8796B2',accepted=ACCENT)
PICKS={'A':(16,42,54),'B':(42,)}


def load(file):
    return json.loads(file.read_text())


def lines(file):
    return [json.loads(x) for x in file.read_text().splitlines()]


def audit():
    files=[DATA/'real_ingress_audit.json',WS/'evidence/navigation/profiles64_v1.jsonl',
           BAG/'independent.json',BAG/'dual_audit.json',BAG/'capture.jsonl',BAG/'replay.jsonl',
           DATA/'real_sector64.json',DATA/'second_sector64.json']
    primary,second,dual=map(load,(files[0],files[2],files[3]))
    auto=[r for r in lines(files[1]) if r['kind']=='page' and r['stream']=='auto']
    head,*cap=lines(files[4])
    archive=lines(files[5])
    nav=[r['result'] for r in archive if r['topic']=='navigation_status']
    recorded={r['stamp_ns']:r for r in archive if r['topic']=='ht'}
    require(head['frames']==len(auto)==len(nav)==len(cap)==len(dual['rows'])==64 and
            dual['independent_grid_cdr_equal']==64 and dual['missing_primary_ht_frames']==[42] and
            len(recorded)==63 and all(r['prior_cells']==0 for r in nav),'listener provenance')
    report={'sources_sha256':{str(p.relative_to(WS)):sha(p) for p in files},'recordings':{},
            'scope':'Fixed real-bag trajectories. No commands issued. Static footprint requires direct support. '
                    'HT validity uses me, ph, v, no ob and all eight finite. Only actual failed candidate readers '
                    'are called low, and only relative to the 0.65 pivot threshold. Different local map origins.'}
    for label,root,rows,src in [('A',DATA,primary['rows'],primary['recording']),('B',BAG,second['rows'],second['source'])]:
        sector=load(files[6 if label=='A' else 7])
        require(src==sector['source'] and len(rows)==len(sector['rows'])==64,'source sequence')
        # World grid state before each gate. Rebuilt in ordinary dense arrays, no planner dependency.
        first_hard=np.zeros((800,800),np.int32)
        veto=np.zeros_like(first_hard,bool)
        ever=np.zeros_like(veto)
        rec=dict(source=src,rows=[],examples={})
        for n,r in enumerate(rows,1):
            path=root/'registered'/f'frame_{n:04}.npz'
            digest=sha(path)
            a0=auto[n-1] if label=='A' else cap[n-1]
            require(digest==a0.get('sha256',a0.get('npz_sha256')),'file digest')
            scan=sector['rows'][n-1]
            with np.load(path,allow_pickle=False) as f:
                a={k:f[k] for k in ('ns','xy','root_m','s','ph','me','ob','v','hard','fresh')}
            ns=int(a['ns'])
            x,y,h=map(float,a['root_m'])
            require(r['frame']==n and r['ns']==ns==scan['ns'] and
                    scan['sha256']==r.get('raw_sha256',r.get('input_sha256')) and
                    np.allclose([x,y,h],r.get('pose',r.get('root_m')),atol=1e-9,rtol=0),'stamp or pose')
            if label=='A':
                q=auto[n-1]
                require(q['stamp_ns']==ns and q['version']==n and q['results']['baseline']['status']==r['status'],'baseline link')
                if r['status']=='unsafe_ingress':
                    require(q['results']['baseline']['why']==r['ingress_failure'] and
                            not q['results']['baseline']['path'],'record A cause')
            else:
                q=nav[n-1]
                d=dual['rows'][n-1]
                require(q['stamp_ns']==d['ns']==a0['ns']==ns and n==d['frame']==a0['frame']==q['version'] and
                        d['independent_ht_sha256']==a0['grid_sha256'] and d['main_ht']==(ns in recorded)==(n!=42)
                        and q['status']==r['status']=='unsafe_ingress' and q['why']==r['why']
                        and not q['path_poses'] and not q['path_m'] and not q['auto_locked'],'record B listener')
            me,ob,hard,fresh,v,ph=[a[k] for k in ('me','ob','hard','fresh','v','ph')]
            good=me & ph & v & ~ob
            require(np.array_equal(me,ph) and not np.any(hard&~ob) and
                    np.isfinite(a['s'][:,good]).all() and ((a['s'][:,good]>=0)&(a['s'][:,good]<=1)).all(),
                    'HT mask')
            if label=='B':
                require(int(good.sum())==d['counts']['all_eight_valid']==a0['scored'] and
                        int(me.sum())==d['counts']['me']==a0['measured'],'capture summary')
            cx,cy=120+np.rint(a['xy'][:2]/.04).astype(int)
            require(a['xy'][2]==.04 and me.shape==(241,241) and
                    max(abs(a['xy'][0]-x),abs(a['xy'][1]-y))<.020001,'registration')
            roi=np.s_[cx+400:cx+159:-1,cy+400:cy+159:-1]
            require(first_hard[roi].shape==(241,241),'world bounds')
            first_hard[roi][(first_hard[roi]==0)&hard]=n
            veto[roi] &= ~fresh
            veto[roi] |= ob | (first_hard[roi]!=0)
            ever[roi] |= me
            t=dict(x=x,y=y,yaw=h,turn_rad=0.,signed_m=0.)
            X,Y=compute(t,t,return_sweep_indices=True)
            i,j=cx-X,cy-Y
            W=(X+400,Y+400)
            hist=first_hard[W]>0
            quality=ob[i,j]&~hist
            direct=me[i,j]&~veto[W]
            never=~ever[W]&~veto[W]
            require(not hard[i,j].any() and np.all(direct|hist|quality|never),'support classification')
            counts=dict(support=int(direct.sum()),never=int(never.sum()),quality=int(quality.sum()),
                        history=int(hist.sum()),unscored=int((direct&~good[i,j]).sum()))
            require(sum(counts[k] for k in ('support','never','quality','history'))==len(X)==r.get('body_cells',r.get('pose_cells')),
                    'footprint alignment')
            orig=r.get('support_counts',r.get('missing_by_source'))
            require([counts[k] for k in ('never','quality','history')]==
                    [orig.get('never',orig.get('never_measured',0)),orig.get('quality',0),orig.get('hard',0)],'audit class counts')
            if label=='B':
                require(not d['body_hard_current'] and d['body_hard_latched_only']==counts['history'],'history count')
            if counts['support']<len(X):
                keys=sorted(zip(X[~direct&veto[W]].tolist(),Y[~direct&veto[W]].tolist()))
                reason='obstacle' if keys else 'unknown'
                ref=r.get('ingress_failure',r.get('why'))
                require(ref==[reason,list((keys or sorted(zip(X[never].tolist(),Y[never].tolist())))[0]),-1.],
                        f'first denial {label}/{n}')
            rec['rows'].append(dict(frame=n,ns=ns,pose=[x,y,h],status=r['status'],cells=len(X),
                                    category=CLASSES[r['category']],npz_sha256=digest,**counts))
            if n not in PICKS[label]:continue
            tile={}
            for u,w,ok,H,Q,U,V in zip(X,Y,direct,hist,quality,never,good[i,j]):
                tile[int(u),int(w)]='history' if H else 'quality' if Q else 'never' if U else 'support' if V else 'unscored'
            witnesses=[]
            if label=='A' and n==54:
                reasons=Counter()
                for c in r['candidates']:
                    kind,raw,_=c['result']
                    require(c['failed_index']==0 and c['word'][0] in '+-','first action')
                    u,w=raw[:2]
                    reasons[(kind,u,w)]+=1
                    if reasons[(kind,u,w)]>1:continue
                    if kind=='direction':
                        k,val,threshold=raw[2:]
                        require(good[cx-u,cy-w] and a['s'][k,cx-u,cy-w]==val and val<threshold/100==.65,'direction gate')
                        witnesses.append(dict(world_grid=[u,w],kind='low',channel=k,score=val,gate=.65,within_static=(u,w) in tile))
                    else:
                        require(ob[cx-u,cy-w] and not hard[cx-u,cy-w] and (u,w) not in tile,'rotation witness')
                        witnesses.append(dict(world_grid=[u,w],kind='quality',within_static=False))
                for q in witnesses:
                    q['candidates']=reasons[('direction' if q['kind']=='low' else 'obstacle',*q['world_grid'])]
                require([q['candidates'] for q in witnesses]==[5,4,1],'connector result order')
            if n==42:
                u,w=r.get('ingress_failure',r.get('why'))[1]
                ix=cx-u,cy-w
                witnesses.append(dict(world_grid=[u,w],kind=tile[u,w],current_me=bool(me[ix]),current_ob=bool(ob[ix]),
                                      current_hard=bool(hard[ix]),current_scored=bool(good[ix]),first_hard=int(first_hard[400+u,400+w])))
            rec['examples'][n]=dict(cells=[[u,w,c] for (u,w),c in tile.items()],witnesses=witnesses,
                                    raw_me_in_body=int(me[i,j].sum()),current_hard_in_body=int(hard[i,j].sum()),
                                    footprint=rectangle(point_from(t),NAV)['corners_xy_m'])
        rec['categories']=dict(Counter(u['category'] for u in rec['rows']))
        rec['statuses']=dict(Counter(u['status'] for u in rec['rows']))
        report['recordings'][label]=rec
    a,b=report['recordings'].values()
    require(a['statuses']['unsafe_ingress']==40 and b['statuses']=={'unsafe_ingress':64} and
            a['rows'][15]['unscored']==26 and a['rows'][15]['never']==475 and
            a['rows'][41]['support']==499 and b['rows'][41]['support']==432 and
            b['examples'][42]['witnesses'][0]['first_hard']==18 and b['examples'][42]['witnesses'][0]['current_me'] and
            a['rows'][53]['support']==502,'selected example changed')
    return report


def point_from(t):
    return t['x'],t['y'],t['yaw']


if __name__=='__main__':
    m=audit()
    for k,v in m['recordings'].items():print(k,v['categories'],v['statuses'],[r['witnesses'] for r in v['examples'].values()])
    (OUT/'real_ingress.json').write_text(json.dumps(m,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
