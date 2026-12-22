"""World-aligned old route windows in real received GridMaps, optionally with original GPU inputs."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from itertools import islice
from pathlib import Path
import json

import numpy as np

from audit_replay_withdrawal import read,packet,ix,reconstruct,swept_cells,inspect_gate
from audit_real_ingress import raw_positions,EPS
from archive_second import REF,BAG,read_frame,digest,require
from scout_navigation.messages import decode_grid
from scout_perception.bag import frames,time_ns


def centre(anchor,key):
    return np.asarray(anchor,dtype=int)-np.asarray(key[:2])+145


def window(a,c):
    i,j=c
    require(25<=i<a.shape[0]-25 and 25<=j<a.shape[1]-25,'truncated receptive field')
    return a[i-25:i+26,j-25:j+26]


def beam_stats(scan,base,lidar,grid,sha):
    require(time_ns(scan)==grid['ns'] and sha256(scan.data).hexdigest()==sha,'raw sensor identity')
    _,_,hits,cells,gap,filtered=raw_positions(scan,dict(base=base,lidar=lidar))
    safe=(gap>=EPS).all(axis=1)&~filtered
    return dict(xy=cells[safe],z=hits[safe,2])


def stats(a):
    a=np.asarray(a)
    if not a.size:
        return dict(n=0)
    return dict(n=len(a),p0_25_50_75_100=np.percentile(a,[0,25,50,75,100]).tolist())


def support(p,c):
    return {k:window(p[k],ix(p,c)) for k in ('me','h','ob','v','fresh','hard')}


def input_diff(details,key):
    a,b=details
    c,d=centre(a['anchor'],key),centre(b['anchor'],key)
    wa,wb=window(a['input'],c),window(b['input'],d)
    diff=abs(wa-wb)
    def tag(p,center):
        direct=window(p['direct'],center)
        wall=np.isfinite(window(p['wall'],center))
        require(not np.any(direct&wall),'conflicting context source')
        return np.where(direct,'direct',np.where(wall,'obstacle','nearest'))
    x,y=tag(a,c),tag(b,d)
    changes=Counter((str(i)+'>'+str(j)) for i,j in zip(x[diff>.001],y[diff>.001]))
    col,row=np.unravel_index(np.argmax(diff),diff.shape)
    loc=(np.asarray(key[:2])+25-[col,row]).tolist()
    return dict(max_abs_m=float(diff.max()),over_1mm=int((diff>.001).sum()),over_20mm=int((diff>.02).sum()),
        source_changes_over_1mm=dict(changes),largest_at=loc,nearest_in_window=[int((v=='nearest').sum()) for v in (x,y)],
        identical=bool(np.array_equal(wa,wb)),direct_both=int(((x=='direct')&(y=='direct')).sum()),
        input_centre_m=[float(t[25,25]) for t in (wa,wb)])


def read_details(folder,grids):
    if folder is None:
        return None
    records=list(map(json.loads,(folder/'frames.jsonl').read_text().splitlines()))
    out=[]
    for n,p in zip((198,199),grids,strict=True):
        row=records[n-1]
        msg=read_frame(folder,row)['ht']
        d=decode_grid(msg)
        for k in ('s','h','me','v','ob','hard','fresh'):
            require(np.array_equal(d[k],p[k],equal_nan=True),'changed original grid at event')
        f=folder/'detail'/f'{n:04}.npz'
        require(digest(f)==row['sha256']['detail'],'detached detail')
        with np.load(f,allow_pickle=False) as data:
            want=('input','direct','wall','ground','anchor','observed','rejected','valid','bins','world')
            x={k:data[k] for k in want}
        require(d['ns']==row['ns'] and np.array_equal(x['valid'],p['v']),'paired HT input')
        valid=x['bins'][:,2]==1
        ids=x['bins'][valid,0].astype(int)
        x['native_cells']=x['anchor']+np.stack([ids//293,ids%293],axis=1)-146
        x['native_z']=x['world'][valid,2]
        out.append(x)
    return out


def audit(archive):
    _,obs,plans=read(REF)
    grids=[packet(REF,r) for r in obs[197:199]]
    extra=read_details(archive,grids)
    old=plans[197]
    readers=set()
    swept_cells(reconstruct(old),old['word'],readers)
    require(len(readers)==old['directional_gates'],'not the checked command word')
    raw=json.loads((REF/'independent.json').read_text())['source_sha256']
    beams=[]
    for n,(data,p) in enumerate(zip(islice(frames(BAG),197,199),grids,strict=True),198):
        scan,base,lidar,_,_=data
        beams.append(beam_stats(scan,base,lidar,p,raw[str(n)]))
    output=[]
    labels=Counter()
    for key in sorted(readers):
        start,end=[inspect_gate(p,key) for p in grids]
        require(start['margin']>=0 and end['score'] is not None,'unavailable HT gate')
        a,b=[support(p,key) for p in grids]
        dh=np.abs(a['h']-b['h'])
        finite=np.isfinite(dh)
        ia,ib=np.unravel_index(np.nanargmax(dh),dh.shape)
        loc=(np.asarray(key[:2])+25-[ia,ib]).tolist()
        probe=[]
        for j,(sensor,p) in enumerate(zip(beams,grids,strict=True)):
            selected=(sensor['xy']==loc).all(axis=1)
            unit=stats(sensor['z'][selected])
            if extra is not None:
                x=extra[j]
                native=(x['native_cells']==loc).all(axis=1)
                unit['native']=stats(x['native_z'][native])
            probe.append(unit)
        failed=end['margin']<0
        label='fell_below' if failed else 'retained'
        labels[label]+=1
        c=dict(gate=key,state=label,initial=start['score'],later=end['score'],score_delta=end['score']-start['score'],
             height_abs_delta_at_gate_m=float(dh[25,25]),largest_published_change_m=float(dh[ia,ib]),
             largest_at=loc,largest_change_beams=probe,changed_over_1mm=int((dh>.001).sum()),
             changed_over_20mm=int((dh>.02).sum()),unknown_in_either=int((~finite).sum()),
             fresh_in_second=int(b['fresh'].sum()),toggles={k:int((a[k]!=b[k]).sum()) for k in ('me','ob','hard','v')})
        if extra is not None:
            c['network_input']=input_diff(extra,key)
        output.append(c)
    groups={}
    for label in labels:
        rows=[r for r in output if r['state']==label]
        groups[label]=dict(n=len(rows),direction=dict(Counter(r['gate'][2] for r in rows)),
            threshold=dict(Counter(r['gate'][3] for r in rows)),distinct_cells=len({r['gate'][:2] for r in rows}),
            largest_locations=dict(Counter(str(r['largest_at']) for r in rows)),
            hard_toggled=sum(bool(r['toggles']['hard']) for r in rows),
            support_toggled=sum(bool(r['toggles']['v']) for r in rows),
            **{k:stats([r[k] for r in rows]) for k in ('score_delta','height_abs_delta_at_gate_m',
              'largest_published_change_m','changed_over_1mm','changed_over_20mm','unknown_in_either','fresh_in_second')})
        if extra is not None:
            d=[r['network_input'] for r in rows]
            groups[label]['input']=dict(identical=sum(r['identical'] for r in d),
                nearest_any=sum(any(r['nearest_in_window']) for r in d),
                max_abs_m=stats([r['max_abs_m'] for r in d]),changed_over_1mm=stats([r['over_1mm'] for r in d]),
                aggregation_repeats_overlapping_windows=dict(sum((Counter(r['source_changes_over_1mm']) for r in d),Counter())))
    return dict(source=REF.name,additional_archive=archive.name if archive else None,
        grid_anchors=[np.rint(np.asarray(p['xy'][:2])/.04).astype(int).tolist() for p in grids],
        scope='All 51x51 neighborhoods are world aligned, not cropped at a page boundary. Published height '
        'is not the original network input. Beam counts use finite non-self rays excluding 20 micrometre '
        'XY ties. Native mapper validity is separate, present only with a full archive. No synthetic intervention. '
        'Overlapping observation windows are not statistically independent.',groups=groups,rows=output)


if __name__=='__main__':
    a=ArgumentParser(description=__doc__)
    a.add_argument('--archive',type=Path)
    print(json.dumps(audit(a.parse_args().archive),indent=2,allow_nan=False))
