"""Inspect the two logged, denied v528 words and projected visibility. Never select a route."""
from math import tau,cos,sin,ceil,hypot,dist
from itertools import groupby
import numpy as np
from draw import require


def rays():
    # Horizontal/vertical grid-line crossing events, simultaneous corner cells included.
    out=[]
    for i in range(96):
        a=tau*i/96
        steps=[]
        for ax,c in enumerate((cos(a),sin(a))):
            if abs(c)<1e-12:continue
            for n in range(60):
                t=(.5+n)/abs(c)
                if t<=60:steps.append((t,ax,1 if c>0 else -1))
        steps.sort();p=[0,0];ray=[]
        while steps:
            t,ax,z=steps.pop(0)
            if steps and abs(steps[0][0]-t)<1e-9:
                _,bx,w=steps.pop(0)
                r=p.copy();s=p.copy();r[ax]+=z;s[bx]+=w
                ray.append([r,s]);p[bx]+=w
            p[ax]+=z;ray.append([p.copy(),p.copy()])
        out.append(ray)
    fan=np.array([r+[r[-1]]*(max(map(len,out))-len(r)) for r in out])
    return fan


def visibility(world,lo,points):
    # Encode the registered observation state only. A beam stops at the first
    # non-direct group, with a veto taking priority at a corner.
    a=np.zeros_like(world['direct'],dtype=np.int8)
    a[world['seen']|world['hard']]=2;a[world['direct']]=1;a[world['veto']]=3
    a=np.pad(a,62)
    rays0=rays();out={}
    for x,y in points:
        i,j=x-lo[0]+62,y-lo[1]+62
        z=a[i+rays0[:,:,:,0],j+rays0[:,:,:,1]]
        hits=(z!=1).any(2)
        first=hits.argmax(1)
        k=(np.arange(96),first)
        q=z[k];cells=rays0[k]
        valid=(q==0)&~(q==3).any(1,keepdims=True)&hits.any(1,keepdims=True)
        out[x,y]={(x+int(u),y+int(v)) for u,v in cells[valid]}
    return out


def check_route(world,lo,root,entry,ref):
    # Called only after the motion/lattice file SHA checks in tunnel120_run.
    from scout_navigation.motion import template
    from scout_navigation.lattice import next_state,signed,ns
    end,word,reported_margin,reported_ticks,gain=entry
    p=tuple(root);points=[p[:2]];origins=set();turns=moves=0;travel=0.;margin=1.
    nominal=100000000;reads=0;used=set()
    for c in word+'S':
        x,y,h,g=p
        _,gates,cells=template(h,c)
        used.update((x+i,y+j) for i,j in cells)
        for i,j,k,cut in gates:
            ix=x+i-lo[0],y+j-lo[1],k
            z=float(world['scores'][ix]);low=float(world['minimum'][ix])
            require(z>=cut/100 and low>=cut/100,'directional replay failed')
            margin=min(margin,z-cut/100);reads+=1
        if c=='S':break
        q=next_state(p,c);d,w=signed(h,c);nominal+=ns(h,c)
        ticks=ceil(max(abs(d)/.06,abs(w)/.12)-1.e-9)
        if d:
            moves+=ticks;travel+=abs(d);points.append(q[:2])
            for i in range(1,ticks):
                f=i*.06/abs(d)
                origins.add(tuple(round(p[j]+f*(q[j]-p[j])) for j in (0,1)))
            origins.add(q[:2])
        else:turns+=ticks
        p=q
    require(all(world['direct'][x-lo[0],y-lo[1]] for x,y in used),'unsupported sweep')
    require(list(p)==end==ref['end'] and abs(margin-reported_margin)<1e-7 and
            moves+turns+1==reported_ticks==ref['ticks']==335 and nominal==ref['nominal_ns']
            and ref['only_prior_checks']==0 and moves==312 and turns==22,'word geometry')
    return dict(word=word,groups=[[c,len(list(g))] for c,g in groupby(word)],end=end,margin=margin,
                center_xy_m=[[x*.04,y*.04] for x,y in points],travel_m=travel,move_ticks=moves,
                pivot_ticks=turns,ack_ticks=1,ticks=moves+turns+1,gate_checks=reads,
                measured_sweep_cells=len(used),nominal_ns=nominal,executed=False),origins-{tuple(root[:2])}


def diagnose(world,lo,visited,study,n,preview,canonical):
    menu=study['denied_menu'];root=menu['root'];here=tuple(root[:2])
    require(preview['menu_sha256']==study['menu_sha256']==canonical(menu) and
            preview['evidence_sha256']==study['evidence_sha256'] and preview['version']==528
            and root==n['grid_root']==preview['root'] and not n['ok'] and not menu['bootstrap'] and
            len(menu['ingress'])==1 and menu['budget_ns']==15_000_000_000,'v528 bound menu')
    candidates=[check_route(world,lo,root,q,r) for q,r in zip(menu['first'],preview['first'],strict=True)]
    require(len(candidates)==2 and candidates[0][0]['center_xy_m']==candidates[1][0]['center_xy_m']
            and candidates[0][1]==candidates[1][1],'coincident geometric traces')
    points={tuple(r['xy']) for r in preview['sites_detail']}
    require(len(points)==n['sites']==preview['sites']==103 and here in points,'site inventory')
    visible=visibility(world,lo,points|candidates[0][1])
    sites=[]
    for row in preview['sites_detail']:
        xy=tuple(row['xy']);x,y=xy;gain=len(visible[xy]);d=dist(xy,here)*.04
        nearest=min(dist(xy,q) for q in visited)*.04
        unvisited=nearest>hypot(.485,.37)+.04/2**.5+.100001
        require(row['gain']==gain and abs(row['distance_m']-d)<1e-7 and
                row['unvisited']==unvisited and world['direct'][x-lo[0],y-lo[1]],'site support / gain / prior visit')
        sites.append(dict(xy=[x,y],xy_m=[x*.04,y*.04],unvisited=unvisited,distance_m=d,nearest_history_m=nearest,
                          first_unknown_cells=gain,can_nominate=row['can_nominate'],nominated=row['nominated'],
                          lower_ticks_from_preview=row['min_lower_ticks']))
    positive=[r for r in sites if r['first_unknown_cells']]
    near=[r for r in sites if not r['first_unknown_cells'] and r['can_nominate'] and r['lower_ticks_from_preview']<=150]
    best=min(positive,key=lambda q:q['distance_m'])
    require(len(positive)==8 and len(near)==54 and not visible[here] and all(r['unvisited'] for r in positive)
            and sum(t['unvisited'] for t in sites)==n['unvisited_sites']==74 and
            best['xy']==[72,-22] and best['first_unknown_cells']==15 and best['distance_m']>9. and
            best['lower_ticks_from_preview']==327,'nearest positive and nearby zero-gain stations')
    unique=set().union(*(visible[q] for q in candidates[0][1]))
    require(len(unique)==41 and all(row[4]==41 for row in menu['first']),'predicted path gain')
    # Store exact support classes in a compact text raster. Do not bring future observations into this snapshot.
    raster=np.zeros_like(world['direct'],dtype=np.uint8)
    raster[world['direct']]=1;raster[world['direct']&world['driven']]=2;raster[world['veto']]=3
    x,y=np.nonzero(raster);a,b,c,d=int(x.min()),int(x.max()),int(y.min()),int(y.max())
    data=[''.join(map(str,row)) for row in raster[a:b+1,c:d+1].T[::-1]]
    return dict(v=528,ports=menu['ports'],root=root,sites=sites,candidates=[item for item,_ in candidates],
                menu_sha256=study['menu_sha256'],evidence_sha256=study['evidence_sha256'],
                site_provenance='Station XY and relaxed tick lower bounds from v528_preview. Actual XY distance, prior visits, local support, 96-ray gain and candidate ticks independently checked.',
                nearby_eligible_no_gain=len(near),nearest_positive=best,projected_union=sorted(unique),
                direct_cells=n['direct'],untraversed_cells=n['untraversed_cells'],
                grid=dict(xmin=int(a+lo[0]),xmax=int(b+lo[0]),ymin=int(c+lo[1]),ymax=int(d+lo[1]),
                          keys=['other','current direct outside all prior body sweeps','current direct swept','veto'],
                          orientation='rows decreasing world y, columns increasing x, 0.04 m',raster=data))
