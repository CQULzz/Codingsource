"""Distinguish a conservative tilted prism from the as-modelled five Scout collision solids."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
import sys
import gzip
import json
import numpy as np

from audit_opposite_transits import decode,require,PRIOR
sys.path.insert(0,'experiments/garage')
from audit_pose import GARAGE, GARAGE_HASH, load_mesh, triangle_box, rotation, HALF, TOP
from qualify import MARGIN,SLACK

RESULT=Path('evidence/perception/garage_transit_geometry_03.json')
RIG=Path('evidence/perception/rig_geometry.json')
EXPECTED='e8fbd975980569db81bd639d828d0848ddb81e03c837e185c79d676a3090a658'


def cut(poly,k,sign,limit):
    if not len(poly):
        return []
    out=[]
    p=poly[-1]
    for q in poly:
        a=sign*p[k]-limit
        b=sign*q[k]-limit
        if (a<=0)!=(b<=0):
            out.append(p+(q-p)*a/(a-b))
        if b<=0:
            out.append(q)
        p=q
    return out


def clip(poly,low,high):
    for k in range(3):
        poly=cut(poly,k,1,high[k])
        poly=cut(poly,k,-1,-low[k])
    return np.asarray(poly)


def box_bounds(lo,hi,axis):
    return float(np.maximum(axis*np.array(lo),axis*np.array(hi)).sum())


def max_body(rig,axis):
    out={}
    for name,item in rig['collisions'].items():
        centre=np.array(item['pose'][:3])
        if 'size' in item:
            extent=float(abs(axis)@np.asarray(item['size'])*.5)
        else:
            # Cylinder axis is lateral. Its support over the radial cross section is exact.
            require(abs(abs(item['pose'][3])-np.pi/2)<1.e-9,'wheel axis')
            extent=abs(axis[1])*item['width']/2+np.linalg.norm(axis[[0,2]])*item['radius']
        out[name]=float(centre@axis+extent)
    visual={k:box_bounds(r['min'],r['max'],axis) for k,r in rig['sensor_mesh_bounds'].items()}
    return out,visual


def examine(row,mesh,ids,rig):
    results=[]
    for arm in row['geometry']:
        p=np.array([*arm['start_xy'],arm['deck']['start_z_m'],
                np.deg2rad(arm['attitude']['roll']),np.deg2rad(arm['attitude']['pitch']),arm['yaw']])
        rot=rotation(p)
        tri=(mesh-p[:3])@rot
        span=.04/np.linalg.norm(rot[:2,0])
        endpoint=p[:3]+span*rot[:,0]
        solids,visual=max_body(rig,rot[1])
        clips=[]
        for extra in (MARGIN,0.):
            a,b=HALF+extra
            lo=np.array([-a,-b,SLACK])
            hi=np.array([a+span,b,TOP])
            sat=triangle_box(tri-(lo+hi)/2,(hi-lo)/2)
            events=[]
            for q in np.flatnonzero(sat):
                poly=clip(tri[q],lo,hi)
                require(len(poly)>=3,'boundary-only intersection')
                area=.5*np.linalg.norm(sum((np.cross(poly[j-1]-poly[0],poly[j]-poly[0])
                    for j in range(2,len(poly))),np.zeros(3)))
                require(area>1.e-12,'edge touch')
                xyz=poly@rot.T+p[:3]
                events.append(dict(face=int(ids[q]),area_m2=float(area),
                    height_above_plane_m=[float(poly[:,2].min()),float(poly[:,2].max())],
                    world_bounds_m=[xyz.min(axis=0).tolist(),xyz.max(axis=0).tolist()]))
            if extra==MARGIN:
                require(len(events)==arm['prism']['obstacle_faces'],'changed SAT count')
            require(events,'empty contacts')
            clips.append(dict(padding_m=extra,contacts=events,
                first_interference_height_m=min(e['height_above_plane_m'][0] for e in events)))
        affected={e['face'] for t in clips for e in t['contacts']}
        obstacles=mesh[np.isin(ids,list(affected))]
        base_y=float(obstacles[:,:,1].min())
        require(abs(base_y-45.66738)<1.e-7,'different barrier')
        gap=base_y-max(p[1],endpoint[1])
        margin={k:float(gap-v) for k,v in solids.items()}
        visual_gap={k:float(gap-v) for k,v in visual.items()}
        require(min(margin.values())>0. and min(visual_gap.values())>0.,'nominal solid could collide')
        # The actual shapes fit entirely within the bigger prism, except at the
        # tread and its ground contact. Any pillar hit must also be in its SAT set.
        results.append(dict(yaw=arm['yaw'],clips=clips,obstacle_y_min_m=base_y,
            separating_y_gap_m=margin,visual_aabb_y_gap_m=visual_gap,
            endpoint_xyz=endpoint.tolist()))
    return results


def count_packet(p,ij):
    i,j=ij
    ok=np.isfinite(p['s'][:,i,j]).all(axis=0)
    return {**{k:int(p[k][i,j].sum()) for k in ('me','hard','ob','expired','fresh','v')},
            'ob_not_hard':int((p['ob'][i,j]&~p['hard'][i,j]).sum()),'all_eight_scored':int(ok.sum()),
            'n':len(i)}


def view(p,o,xy):
    i,j=o-xy
    if not (0<=i<241 and 0<=j<241):
        return dict(cell=xy,visible=False)
    record={k:bool(p[k][i,j]) for k in ('me','hard','ob','expired','fresh','v')}
    h=float(p['h'][i,j])
    return dict(cell=xy,visible=True,h=h if np.isfinite(h) else None,**record,
          scores=[float(s) if np.isfinite(s) else None for s in p['s'][:,i,j]])


def audit():
    require(sha256(RESULT.read_bytes()).hexdigest()==EXPECTED,'sampling changed')
    source=json.loads(RESULT.read_text())
    rig=json.loads(RIG.read_text())
    physics=Path('evidence/garage/physics_source_01/review.json')
    require(sha256(physics.read_bytes()).hexdigest()=='1b4758a405c3e3a2c8d058b81617bdcdff38a9b67f3f3549c17edd22ce5cd95b',
            'independent collision source changed')
    links=json.loads(physics.read_text())['links']
    for name,item in rig['collisions'].items():
        link=links[name.removeprefix('collision_').removesuffix('_0')]
        if 'size' in item:
            require(item['size']==link['body_box_m'],'independent body box mismatch')
        else:
            require(link['radius_m']==item['radius'] and link['width_m']==item['width'] and
                np.allclose(np.array(link['centre_m'])+[0,0,.23479],item['pose'][:3],rtol=0,atol=1.e-9),
                'independent wheel mismatch')
    for direction in ('up','down'):
        meta=json.loads(Path(f'evidence/garage/grade10_{direction}_ingress_01/run.json').read_text())
        require(meta['assets_sha256']['scout_world']==rig['scenario_sha256'],'rig drift')
        for k in ('gpu.py','local_plane.py','fusion121.py'):
            name='src/scout_perception/scout_perception/'+k
            recorded,=[v for f,v in meta['code_sha256'].items() if f.endswith('/scout_perception/'+k)]
            require(recorded==sha256(Path(name).read_bytes()).hexdigest(),'GPU code drift')
    require(len(rig['collisions'])==5 and len(rig['sensor_mesh_bounds'])==8,'unexpected physical model')
    full=load_mesh(GARAGE)
    ids=np.flatnonzero(((full.max(1)>=[36.8,44.0,1.5])&(full.min(1)<=[45.4,46.4,4.2])).all(1))
    mesh=full[ids]
    records=[r for r in source['rows'] if not r['geometry_both_clear']]
    require(len(records)==25,'fixed set mismatch')
    data=[]
    for r in records:
        arms=examine(r,mesh,ids,rig)
        data.append(dict(xy=r['garage_xy_m'],arms=arms,maps=[]))
    faces=sorted({e['face'] for d in data for a in d['arms'] for t in a['clips'] for e in t['contacts']})
    for q in faces:
        cross=np.cross(full[q,1]-full[q,0],full[q,2]-full[q,0])
        require(abs(cross[2])/np.linalg.norm(cross)<1.e-7,'not a vertical face')
    summary=Counter()
    for sign,file in source['sources'].items():
        n=next(r['frame'] for r in records[0]['events'] if r['sha256']==sign)
        p,o=decode(gzip.decompress(Path(file).read_bytes()),sign,n)
        for r,d in zip(records,data,strict=True):
            event,=[e for e in r['events'] if e['sha256']==sign]
            x,y=map(int,np.rint((np.array(r['garage_xy_m'])-event['offset'])/.04))
            body={(x+i,y+j) for i in range(-9,10) for j in range(-12,14)}
            require(not body&PRIOR,'prior overlap')
            stats=count_packet(p,(o-np.asarray(list(body))).T)
            require(stats['me']==494 and not (stats['ob'] or stats['hard'] or stats['expired']),'body changed')
            reads=[view(p,o,[x,y+j]) for j in (12,13,-11,-12)]
            require(all(None not in l['scores'] and l['me'] for l in reads),'missing gate')
            down=min(l['scores'][2] for l in reads[:2])
            up=min(l['scores'][6] for l in reads[2:])
            require(down==event['down']<.5 and up==event['up']>=.5,'direction misclassification')
            earlier=[t for t in d['maps'] if t['offset']==event['offset'] and t['version']<n]
            edge=[]
            for dy in (13,14,15):
                row=count_packet(p,(o-np.array([[x+i,y+dy] for i in range(-9,10)])).T)
                edge.append(dict(y=round(event['offset'][1]+(y+dy)*.04,3),**row))
            t=Counter()
            for k,row in enumerate(edge):
                for key in ('hard','ob','ob_not_hard','expired','me','all_eight_scored'):
                    if row[key]:
                        t[f'row{k}_{key}_any']+=1
            summary.update(t)
            d['maps'].append(dict(sha256=sign,version=n,offset=event['offset'],start_cell=[x,y],
                sweep=stats,readers=reads,side_rows=edge,down=down,up=up,
                earlier_saved_count=len(earlier),
                earlier_saved_low_up=any(t['up']<.5 for t in earlier),
                earlier_saved_low_down=any(t['down']<.5 for t in earlier),
                beyond_sweep=[view(p,o,[x,y+j]) for j in (14,15)]))
    require(all(len(r['maps'])==20 and sum(t['earlier_saved_count'] for t in r['maps'])==90
                for r in data),'incorrect sparse chronology')
    def extrema(v):
        return [min(v),max(v)]
    all_arms=[a for d in data for a in d['arms']]
    return dict(source_sha256=EXPECTED,rig_sha256=sha256(RIG.read_bytes()).hexdigest(),mesh_sha256=GARAGE_HASH,
        scope='25 already selected off-route static segments, two map streams, no executed action here. '
        'Gaps are separation on world Y at the measured deck attitude, not dynamic tolerances. '
        'The visible grid lacks raw beam/source masks and earlier complete mission state. No permission inferred.',
        faces={str(q):full[q].tolist() for q in faces},segments=len(data),
        padded_first_z_m=extrema([a['clips'][0]['first_interference_height_m'] for a in all_arms]),
        nominal_first_z_m=extrema([a['clips'][1]['first_interference_height_m'] for a in all_arms]),
        chassis_y_gap_m=extrema([a['separating_y_gap_m']['collision_base_link_0'] for a in all_arms]),
        wheel_y_gap_m=extrema([min(v for k,v in a['separating_y_gap_m'].items() if 'wheel' in k) for a in all_arms]),
        visual_y_gap_m=extrema([min(a['visual_aabb_y_gap_m'].values()) for a in all_arms]),
        row_maps_with_evidence=summary,rows=data)


if __name__=='__main__':
    print(json.dumps(audit(),allow_nan=False,separators=(',',':')))
