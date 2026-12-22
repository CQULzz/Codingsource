"""Post-run finite-aperture contact at measured Gazebo poses. No claims between samples."""
from pathlib import Path
import json
import math
from hashlib import sha256
from argparse import ArgumentParser

EPS=1.e-10
def clip(polygon,axis,lower,sign):
    if not polygon:
        return []
    prev=polygon[-1]
    keep=[]
    for cur in polygon:
        a,b=(prev[axis]-lower)*sign,(cur[axis]-lower)*sign
        if (a<0)!=(b<0):
            q=a/(a-b)
            keep.append(tuple(x+q*(y-x) for x,y in zip(prev,cur)))
        if b>=0:
            keep.append(cur)
        prev=cur
    return keep


def area(polygon):
    return abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(polygon,polygon[1:]+polygon[:1])))/2.


def section(row,dims,xlim,ylim):
    x,y,yaw=row['x'],row['y'],row['yaw']
    a,b=dims['length_m']/2,dims['width_m']/2
    c,s=math.cos(yaw),math.sin(yaw)
    body=[(x+c*u-s*v,y+s*u+c*v) for u,v in ((a,b),(-a,b),(-a,-b),(a,-b))]
    band=clip(clip(body,1,ylim[0],1),1,ylim[1],-1)
    inside=clip(clip(band,0,xlim[0],1),0,xlim[1],-1)
    if area(inside)<=EPS:
        return None
    return dict(frame=row['stamp_ns']//100000000,stamp_ns=row['stamp_ns'],x=x,y=y,yaw=yaw,
                intersection_m2=area(inside),depth_m=max(q[1] for q in inside)-ylim[0],
                min_section_side_clearance_m=min(min(q[0]-xlim[0],xlim[1]-q[0]) for q in band),
                center_inside=xlim[0]<=x<=xlim[1] and ylim[0]<=y<=ylim[1])


def assess(trace):
    fixture=json.loads(Path(__file__).with_name('geometry.json').read_text())
    limits=fixture['opening']['x_m'],fixture['opening']['y_m']
    raw=trace.read_bytes()
    rows=list(map(json.loads,raw.split(b'\n')[:-1]))
    assert all(q['stamp_ns']==i*100000000 for i,q in enumerate(rows,1))
    result={}
    for kind,dimensions in fixture['envelopes'].items():
        events=[]
        for row in rows:
            hit=section(row,dimensions,*limits)
            if not hit:
                continue
            if not events or events[-1][-1]['frame']+1!=hit['frame']:
                events.append([])
            events[-1].append(hit)
        result[kind]=[dict(first=part[0],last=part[-1],max_depth=max(part,key=lambda q:q['depth_m']),
                        minimum_sampled_side_clearance_m=min(q['min_section_side_clearance_m'] for q in part),
                        centre_inside_frames=sum(q['center_inside'] for q in part),
                        end='still_overlapping' if part[-1]['frame']==len(rows) else
                            ('withdrew' if rows[part[-1]['frame']]['y']<limits[1][0] else 'left_aperture'))
                      for part in events]
    return dict(trajectory_sha256=sha256(raw).hexdigest(),records=len(rows),events=result,
           scope='Positive-area overlap at individual readbacks. Does not certify passage, side clearance between frames, or collision response.')


if __name__=='__main__':
    p=ArgumentParser()
    p.add_argument('trace',type=Path)
    print(json.dumps(assess(p.parse_args().trace),indent=2))
