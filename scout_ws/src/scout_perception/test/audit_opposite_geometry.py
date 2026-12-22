"""Keep Garage HT selection independent of the post hoc physical strip qualification."""
import sys
from collections import Counter,defaultdict
from pathlib import Path
import gzip,json
from hashlib import sha256
from math import dist
import numpy as np
from scipy.ndimage import distance_transform_edt

from audit_opposite_transits import decode,require,ordered
sys.path.insert(0,'experiments/garage')
from qualify_directions import GARAGE,GARAGE_HASH,load_mesh,lane,HALF_PI


def inspect(source):
    saved=json.loads(source.read_text())
    records=[r for r in saved['rows'] if r['frame']>=144]
    require(len(records)==20 and len({r['sha256'] for r in records})==20,'unexpected independent map list')
    groups=defaultdict(lambda:defaultdict(list))
    by_map={}
    for r in records:
        by_map[r['sha256']]=r
        for evt in r['examples']:
            if not evt['outside']:
                continue
            x,y=(round(v*25) for v in evt['world_xy_m'])
            groups[x,y,evt['down']>=.5][r['map_to_world_xy_m'][1]].append((r['sha256'],evt))
    common={k:v for k,v in groups.items() if set(v)=={39.,49.}}
    stable={k:v for k,v in common.items() if all(len(g)==10 for g in v.values())}
    require(stable,'no events shared over the complete static sample')
    world=np.asarray([[x,y] for x,y,_ in stable])*.04
    mesh=load_mesh(GARAGE)
    mask=((mesh[:,:,:2].max(1)>=world.min(0)-1.6)&(mesh[:,:,:2].min(1)<=world.max(0)+1.6)).all(1)
    mesh=mesh[mask]
    normal=np.cross(mesh[:,1]-mesh[:,0],mesh[:,2]-mesh[:,0])
    normal/=np.maximum(1.e-100,np.linalg.norm(normal,axis=1,keepdims=True))
    selected={k:[] for k in stable}
    for sign,r in by_map.items():
        p,o=decode(gzip.decompress(Path(r['file']).read_bytes()),sign,r['frame'])
        offset=r['map_to_world_xy_m']
        obstacle=distance_transform_edt(~p['ob'])*.04
        hard=distance_transform_edt(~p['hard'])*.04
        missing=distance_transform_edt(p['me'])*.04
        for k,group in stable.items():
            _,row=next(t for t in group[offset[1]] if t[0]==sign)
            x,y=row['grid']
            i,j=o-[x,y]
            front=[]
            for z,points in enumerate(row['fronts']):
                for d in points:
                    a,b=o-d['cell']
                    w=np.s_[max(0,a-25):a+26,max(0,b-25):b+26]
                    front.append(dict(cell=d['cell'],channel=2 if z==0 else 6,
                        world_xy_m=(.04*np.asarray(d['cell'])+offset).tolist(),
                        score=d['score'],swap_channel_only=d['swap_channel_only'],
                        nearest_obstacle_m=float(obstacle[a,b]),nearest_hard_m=float(hard[a,b]),
                        nearest_missing_m=float(missing[a,b]),
                        covered=int(p['me'][w].size),hard=int(p['hard'][w].sum()),
                        missing=int((~p['me'][w]).sum()),expired=int(p['expired'][w].sum())))
            selected[k].append(dict(sha256=sign,frame=r['frame'],offset=offset,
                z_m=[float(p['h'][i,j]),float(p['h'][i,j-1])],front=front,
                swapped_only_at_each_physical_front=[min(e['swap_channel_only'] for e in f) for f in row['fronts']],
                down=row['down'],up=row['up']))
    result=[]
    for (x,y,down_ok),group in sorted(selected.items()):
        a=np.array([x,y])*.04
        b=a+[0.,.04]
        src=np.median(np.asarray([r['z_m'] for r in group]),axis=0)
        arms=[]
        for start,yaw,z in ((a,HALF_PI,src[0]),(b,-HALF_PI,src[1])):
            report=lane(mesh,normal,np.r_[start,z],yaw,span=.04)
            flags=[f for f in report['flags'] if f!='terminal_envelope_inside_prior']
            arms.append(dict(start_xy=start.tolist(),yaw=yaw,deck=report['deck'],attitude=report['attitude_deg'],
                             flags=flags,prism=report['sweep'],tyre_miss=report['failed_tyre_rays']))
        mismatch=max(abs(arms[0]['deck'][l]-arms[1]['deck'][r])
              for l,r in (('start_z_m','end_z_m'),('end_z_m','start_z_m')))
        passed=not any(r['flags'] for r in arms) and mismatch<.0005
        fixed=np.array([r['swapped_only_at_each_physical_front'] for r in group])
        result.append(dict(garage_xy_m=a.tolist(),down_pass=down_ok,
            geometry_both_clear=passed,endpoint_error_m=mismatch,
            down_range=[min(r['down'] for r in group),max(r['down'] for r in group)],
            up_range=[min(r['up'] for r in group),max(r['up'] for r in group)],
            swapped_channel_passes_per_front=(fixed>=.5).sum(axis=0).tolist(),geometry=arms,events=group))
    clear=[r for r in result if r['geometry_both_clear']]
    xs={round(r['garage_xy_m'][0]*25) for r in clear}
    ys=sorted(round(r['garage_xy_m'][1]*25) for r in clear)
    require(len(xs)==1 and ys==list(range(ys[0],ys[-1]+1)),'single contiguous strip required')
    strip=[]
    x=next(iter(xs))*.04
    for extra in (0.,.04,.12,.24,.48,1.):
        start,end=ys[0]*.04-extra,(ys[-1]+1)*.04+extra
        for side in (-.04,-.02,0.,.02,.04):
            pair=[]
            for y,yaw in ((start,HALF_PI),(end,-HALF_PI)):
                hint=clear[0]['geometry'][0]['deck']['start_z_m']-(y-ys[0]*.04)*.07856
                arm=lane(mesh,normal,np.array([x+side,y,hint]),yaw,span=end-start)
                flags=[f for f in arm['flags'] if f!='terminal_envelope_inside_prior']
                pair.append(dict(start_xyz=[x+side,y,arm['deck']['start_z_m']],yaw=yaw,
                    z_end=arm['deck']['end_z_m'],flags=flags,prism=arm['sweep'],
                    pivot_clear=arm['pivot_clear_at_start_end'],tyre_miss=arm['failed_tyre_rays']))
            strip.append(dict(extension_at_either_end_m=extra,x_offset_m=side,arms=pair,
                              both_clear=not any(a['flags'] for a in pair)))
    return dict(source_sha256=sha256(source.read_bytes()).hexdigest(),mesh_sha256=GARAGE_HASH,
        scope='Post hoc secondary locations, not the scheduled centreline. Direct support, no prior overlap. '
            'No historical latch reconstruction from sparse frames. Native strip check omits the terminal '
            'outside-prior condition for a 4 cm segment only. It does not establish contact forces or drivability.',
        sources={k:r['file'] for k,r in by_map.items()},shared_directional_segments=len(common),
        unanimous_across_all_twenty=len(stable),both_strips_clear=sum(r['geometry_both_clear'] for r in result),
        extension_checks=strip,rows=result)


if __name__=='__main__':
    print(json.dumps(inspect(Path(sys.argv[1])),allow_nan=False,separators=(',',':')))
