"""Read-only check for repeated close returns in a fixed sensor sector.

The region was identified post hoc on the first bag. Do not pass these bounds
to the mapping node. A stable return relative to a LiDAR is not proof that the
return is invalid or that free ground lies behind it.
"""
from argparse import ArgumentParser
from hashlib import sha256
from itertools import islice
import json
from pathlib import Path

import numpy as np
from scout_perception.runtime import BAG
from scout_perception.bag import frames, time_ns, xyz

WINDOW=dict(x=[.60,.70],abs_y=[.40,.48],z=[.02,.12],azimuth_deg=[40.,44.],elevation_deg=[-48.30,-48.])


def box(values,interval):
    return (values>=interval[0]) & (values<=interval[1])


def summarize(rows):
    selected=[r for r in rows if r['beams']]
    a=dict(hits=sum(r['beams'] for r in rows),horizontal_window_hits=sum(r['horizontal'] for r in rows),
           observed_frames=len(selected),ray_count=sum(r['ray_count'] for r in rows))
    if selected:
        for key in ('centre_body','centre_world'):
            a[key+'_std_m']=np.std([r[key] for r in selected],axis=0).tolist()
            a[key+'_mean_m']=np.mean([r[key] for r in selected],axis=0).tolist()
        a['elevation_range_deg']=[min(r['elevation'][0] for r in selected),max(r['elevation'][1] for r in selected)]
    sectors=[r for r in rows if r['ray_count']]
    if sectors:
        a['ray_frame_median_range_m']=np.percentile([r['ray_median_m'] for r in sectors],[0,25,50,75,100]).tolist()
        a['ray_frame_median_body_z_m']=np.percentile([r['ray_median_z'] for r in sectors],[0,25,50,75,100]).tolist()
    return a


def read(folder):
    rows=[]
    for scan,base,lidar,_,_ in islice(frames(folder),64):
        points=xyz(scan)
        points=points[np.isfinite(points).all(axis=1)].astype(float)
        relative=np.linalg.inv(base)@lidar
        body=points@relative[:3,:3].T+relative[:3,3]
        world=points@lidar[:3,:3].T+lidar[:3,3]
        x,y,z=body.T
        az=np.rad2deg(np.arctan2(points[:,1],points[:,0]))
        el=np.rad2deg(np.arctan2(points[:,2],np.hypot(points[:,0],points[:,1])))
        row=dict(frame=len(rows)+1,ns=time_ns(scan),sha256=sha256(scan.data).hexdigest())
        for side,sign in [('left',1),('right',-1)]:
            horizontal=box(x,WINDOW['x']) & box(sign*y,WINDOW['abs_y'])
            selected=horizontal&box(z,WINDOW['z'])
            rays=box(sign*az,WINDOW['azimuth_deg'])&box(el,WINDOW['elevation_deg'])
            report=dict(horizontal=int(horizontal.sum()),beams=int(selected.sum()),ray_count=int(rays.sum()))
            if selected.any():
                report.update(centre_world=world[selected].mean(0).tolist(),
                              centre_body=body[selected].mean(0).tolist(),
                              elevation=[float(el[selected].min()),float(el[selected].max())])
            if rays.any():
                report.update(ray_median_m=float(np.median(np.linalg.norm(points[rays],axis=1))),
                              ray_median_z=float(np.median(z[rays])))
            row[side]=report
        rows.append(row)
    if len(rows)!=64:
        raise ValueError('Require 64 consecutive valid observations')
    return dict(source=str(folder),window=WINDOW,method_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                scope='Descriptive sensor coordinates only. First bag used to select ROI. No model or navigation intervention.',
                summary={s:summarize([r[s] for r in rows]) for s in ('left','right')},rows=rows)


if __name__=='__main__':
    args=ArgumentParser(description=__doc__)
    args.add_argument('folder',type=Path,nargs='?',default=BAG)
    print(json.dumps(read(args.parse_args().folder),indent=2,allow_nan=False))
