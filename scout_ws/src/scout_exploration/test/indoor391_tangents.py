"""Measure the TARE suffix from three immutable logs only. No planner or ROS imports."""
from collections import Counter
from hashlib import sha256
from math import atan2, copysign, dist, fsum, hypot, pi, remainder
from pathlib import Path
import json

BASE=Path('/mnt/data/scout_research_20261219/sim77/tare39_01/bridge/evidence/tare/tare39_01')
PINS={'native':'aa388c8273094e15d9a97c2cc62c5f222365d1f17bd8a8bfbe8e24c77738e484',
      'decisions':'36d02a89c2c0be929cbf70c5a7441d72bbf17cb472f23b01877a72541fd202ad',
      'receipts':'7602e0ec29a0f68c7652cfe2623a5236e82583e67b6da4ae73e2c29d8289d528'}
TICK=100_000_000
START,STOP=230,390


def require(ok,reason):
    if not ok:
        raise ValueError(reason)


def load(key):
    raw=(BASE/(key+'.jsonl')).read_bytes()
    require(sha256(raw).hexdigest()==PINS[key] and raw.endswith(b'\n'), 'wrong log '+key)
    return [json.loads(row) for row in raw.splitlines()]


def index(rows,kind,field,value,expected):
    result={}
    for r in rows:
        if r[kind]!=value:
            continue
        i=r[field]
        require(i not in result,'duplicate '+value)
        result[i]=r
    require(set(result)==set(expected),'wrong versions '+value)
    return result


def project(points,source):
    """Closed segment projection in map XY. Keep all ties and avoid zero-length edges."""
    candidates=[]
    for i,(p,q) in enumerate(zip(points,points[1:])):
        x,y=q[0]-p[0],q[1]-p[1]
        if x==y==0:
            continue
        frac=max(0.,min(1.,((source[0]-p[0])*x+(source[1]-p[1])*y)/(x*x+y*y)))
        pt=[p[0]+frac*x,p[1]+frac*y]
        candidates.append((dist(source[:2],pt),i,frac,pt,atan2(y,x)))
    d=min(c[0] for c in candidates)
    return dict(distance_m=d,near=[dict(edge=i,fraction=f,xy=pt,heading_rad=a)
                    for z,i,f,pt,a in candidates if z<d+1.e-10])


def ray(points,axis,goal):
    """A geometry check only. Does a recorded local vertex lie between the input axis and waypoint?"""
    dx,dy=goal[0]-axis[0],goal[1]-axis[1]
    length=hypot(dx,dy)
    hits=[]
    for i,p in enumerate(points):
        x,y=p[0]-axis[0],p[1]-axis[1]
        t=(dx*x+dy*y)/length
        err=abs(dx*y-dy*x)/length
        if 0<t<length and err<1.e-9:
            hits.append(dict(index=i,along_m=t,lateral_m=err))
    return dict(range_m=length,bearing_rad=atan2(dy,dx),hits=hits)


def turns(path):
    """Count all leading pivots at the recorded tracking cap, then locate the first translation."""
    result=[]
    for a,b in zip(path,path[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        if hypot(dx,dy)>1.e-5:
            return result,atan2(dy,dx)
        remain=remainder(b[2]-a[2],2*pi)
        while abs(remain)>1.e-6:
            d=copysign(min(abs(remain),.12),remain)
            result.append(d)
            remain-=d
    raise ValueError('no planned translation')


def metrics(groups):
    def change(key):
        return sum(x[key]!=y[key] for x,y in zip(groups,groups[1:]))
    def diameter(key):
        return max(dist(x[key][:2],y[key][:2]) for x in groups for y in groups)
    def limits(xs):
        return [min(xs),max(xs)]
    angles=[q['ray']['bearing_rad'] for q in groups]
    return dict(groups=len(groups),xyz_waypoints=len({tuple(q['waypoint']) for q in groups}),
        waypoint_diameter_m=diameter('waypoint'),bearing_rad=limits(angles),
        bearing_span_rad=max(angles)-min(angles),prefix_diameter_m=diameter('prefix'),
        prefix_changes=change('prefix'),first_drive_heading_changes=change('first_drive_heading_rad'),
        local_cross_track_m=limits([q['local']['distance_m'] for q in groups]),
        global_min_distance_m=limits([q['global_projection']['distance_m'] for q in groups]))


def audit():
    native=load('native')
    rows=load('decisions')
    rec=load('receipts')
    all_v=range(1,392)
    require([q['index'] for q in rows]==list(all_v),'decision indexing')
    frames=index(native,'event','index','input',all_v)
    out={k:index(native,'event','index',k,range(5,391,5)) for k in ('local_path','global_path','way_point')}
    issued=index(rec,'kind','version','issued',all_v)
    joined=index(rec,'kind','stamp_ns','join',(i*TICK for i in all_v))
    groups=[]
    readbacks=[]
    for v in range(START,STOP+2):
        row=rows[v-1]
        n=row['navigation']
        w=row['tare']
        curr=frames[v]
        j=joined[v*TICK]
        body=curr['end_xyzyaw']
        pose=[body[0],body[1],body[3]]
        ack=j['consumed_readback']
        require(n['version']==issued[v]['version']==w['index']==v and
            n['stamp_ns']==issued[v]['stamp_ns']==row['stamp_ns']==curr['stamp_ns']==v*TICK and
            j['cdr_sha256']==row['cdr_sha256'] and curr['cloud_sha256']==row['cloud_sha256'] and
            w==n['tare'] and n['ok']==issued[v]['ok']==True and n['word']==issued[v]['word'] and
            dist(n['measured_pose'][:3],pose)<1.e-10 and dist(pose,ack['entity_xyyaw'])<1.e-10 and
            ack['source_version']==v-1 and
            ack['state']=='tracking' and ack['stamp_ns']==v*TICK and
            ack['path_stamp_ns']==curr['source_ns']==(v-1)*TICK and
            n['prefix_source']=='measured_hub' and n['planned_end']==n['intermediate_target']==row['path'][-1] and
            n['intermediate'] and not n['at_final_goal'] and not w['reset'] and
            w['source_frame']==issued[v]['source_frame']==v//5*5, 'unbound action '+str(v))
        if v==STOP+1:
            break
        nxt=frames[v+1]
        require(nxt['start_xyzyaw']==body and nxt['source_ns']==v*TICK, 'broken entity sequence')
        if v%5==0:
            lp,gp,wp=(out[k][v] for k in ('local_path','global_path','way_point'))
            local,glob,goal=lp['xyz'],gp['xyz'],wp['xyz']
            require(w['state']=='new' and n['status']=='verified_prefix' and
                    lp['frame']==gp['frame']==wp['frame']=='map' and goal==w['sensor_xyz'],
                    'missing native output')
            if not groups:
                local_ref,global_ref=local,glob
            require(local==local_ref and glob==global_ref,'native path changed')
            axis=curr['axis_xyz']
            local_at=project(local,axis)
            r=ray(local,axis,goal)
            require([x['index'] for x in r['hits']]==[54,55] and abs(r['range_m']-8.)<1.e-9 and
                    [x['edge'] for x in local_at['near']]==[45] and
                    abs(local_at['near'][0]['heading_rad'])<1.e-10,'different local geometry')
            lead,bearing=turns(row['path'])
            g=dict(v=v,source_ns=curr['source_ns'],native_stamps_ns=[z['stamp_ns'] for z in (lp,gp,wp)],
                axis=axis,waypoint=goal,local=local_at,ray=r,global_projection=project(glob,axis),
                prefix=n['planned_end'],terminal_reason=n['terminal_reason'],start_pose=pose,
                first_drive_heading_rad=bearing,planned_pivot_ticks=len(lead),planned_first_translation_tick=len(lead)+1,
                issued_ticks=min(5,STOP-v+1),first_path_xyz_yaw=row['path'][:4])
            groups.append(g)
        else:
            require(w['state']=='held' and n['status']=='revalidated','held first leg changed')
        require(n['planned_end']==g['prefix'] and w['sensor_xyz']==g['waypoint'],'wrong grouped path')
        b=nxt['end_xyzyaw']
        delta=remainder(b[3]-body[3],2*pi)
        planned=turns(row['path'])[0]
        require(body[:2]==b[:2] and planned and abs(delta-planned[0])<1.e-9 and
                abs(delta-lead[v-g['v']])<1.e-9 and abs(delta)>1.e-6,'different first control')
        readbacks.append(dict(v=v,entity=v+1,xy=pose[:2],turn=delta,measured_cells=n['measured_cells']))
    actual=[q['turn'] for q in readbacks]
    counts=Counter((q['planned_pivot_ticks'],q['issued_ticks']) for q in groups)
    return dict(source=str(BASE),sha256=PINS,scope='Source v230..390 only. v391 provides the last readback. '
        'Local tangent uses ordered XY and the native input axis. No native control attribution.',
        native_paths=dict(frame='map',local_xyz=local_ref,global_xyz=global_ref,
                          equal_ordered_xyz_groups=len(groups)),
        all_groups=metrics(groups),after_first_update=metrics(groups[1:]),
        leading_turns=[dict(planned=k,issued=j,groups=n) for (k,j),n in sorted(counts.items())],
        intervals=len(readbacks),positive=sum(d>0 for d in actual),negative=sum(d<0 for d in actual),
        sign_changes=sum(a*b<0 for a,b in zip(actual,actual[1:])),abs_turn_rad=fsum(map(abs,actual)),
        net_turn_rad=fsum(actual),initial_cells=readbacks[0]['measured_cells'],
        terminal_cells=rows[-1]['navigation']['measured_cells'],
        last_growth=max(i for i in range(START+1,STOP+2)
                        if rows[i-1]['navigation']['measured_cells']>rows[i-2]['navigation']['measured_cells']),
        groups=groups,steps=readbacks)


if __name__=='__main__':
    print(json.dumps(audit(),separators=(',',':'),allow_nan=False))
