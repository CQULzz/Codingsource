"""Non-rendering map layout for the two 20 s return studies.

Run from scout_ws with single-thread BLAS and python3 -B. Outputs a compact
layout check to stdout only. No return run is admitted by this preparation.
"""
from dataclasses import dataclass
from math import ceil,cos,floor,sin
import json
from draw import require
from frontier_plot import equal_xy_transform,check_xy_fit
from return20_read import ADMITTED,PRIOR,S,read_prefix

# Three synchronized map windows per scene. Captions, axes, receipts and legends
# have independent gutters. These rectangles describe a future figure, not data.
COLS=('去程扫体与触发图','静态原路参照与触发时的返航计划','返程实走与触发后新增')
SCENE_NAMES={'Indoor':'室内','Tunnel':'隧道'}
WIDTH,HEIGHT=3270,2180
CELL_COLORS={'measured_not_driven':'#BAE0D4','only_prior':'#F2DEB0','veto':'#9A7275',
             'historical_only':'#E2E8EE','exploration_sweep':'#AAC6E5','new_observation':'#0A8460'}
LINE_STYLES={'outbound':('#245BAF','solid'),'reference_R':('#586877','dotted'),
             'prediction_at_trigger':('#AF5C00','dashed'),'observed_return':('#006F61','solid'),
             'reissued_path':('#7A4691','dashdot'),'prior_circle':('#97630A','dashed')}

@dataclass(frozen=True)
class Pane:
    role:int
    box:tuple
    east:tuple
    north:tuple
    pixels_per_m:float
    xy:object
    check:dict

def scene_layers(t):
    # The footprint is an independent overlay. Do not lose vetoes or prior
    # dependence under the car. "Direct" is not a directional passability label.
    require(t.hard<=t.denied and t.direct<=t.measured and not t.direct&t.denied,'support partition')
    background=dict(measured_not_driven=t.untraversed,only_prior=t.prior_only,veto=t.denied,
                    historical_only=t.measured-t.direct-t.denied-t.prior_only,
                    measured_driven=t.direct&t.footprint)
    require(sum(map(len,background.values()))==len(set().union(*background.values())),'exclusive trigger classes')
    require(t.measured|t.denied|PRIOR==set().union(*background.values()),'trigger extent')
    return dict(trigger=background,exploration_sweep=t.footprint,
                outbound=t.poses,reference_R=t.static_reference(),prior_circle=(0.,0.,3.),
                prior_from_history=t.prior_only&t.measured,prior_never_measured=t.prior_only-t.measured,
                origin=t.origin,handoff=t.trigger,prediction_at_trigger=None,observed_return=None,
                new_observation=None,reissued_path=None,terminal_pose=None,stationary_confirmations=None)

def footprint_markers(p):
    x,y,h=p;a,b=cos(h),sin(h)
    return [(x+u*a-v*b,y+u*b+v*a) for u in (-.485,.485) for v in (-.37,.37)]+[(x+.78*a,y+.78*b)]

def extent(layers):
    cells=set().union(*layers['trigger'].values(),layers['exploration_sweep'])
    if layers['new_observation'] is not None:cells.update(layers['new_observation'])
    x=[p[0] for p in cells];y=[p[1] for p in cells]
    markers=[((i+dx)*S,(j+dy)*S) for i,dx in ((min(x),-.5),(max(x),.5))
             for j,dy in ((min(y),-.5),(max(y),.5))]
    markers += [(i,j) for i in (-3.,3.) for j in (-3.,3.)]
    markers += [q[:2] for q in layers['outbound']]
    markers += [q[:2] for q in layers['reference_R']['poses']]
    for branch in ('prediction_at_trigger','observed_return','reissued_path'):
        if layers[branch] is not None:markers.extend(p[:2] for p in layers[branch])
    for role in ('origin','handoff','terminal_pose'):
        if layers[role] is not None:markers+=footprint_markers(layers[role])
    xs,ys=zip(*markers)
    # Padding in whole map cells. The physical edges remain at half-cell boundaries.
    return markers,(floor(min(xs)/S)-13,ceil(max(xs)/S)+13,floor(min(ys)/S)-13,ceil(max(ys)/S)+13)

def align_rows(runs):
    require([t.scene for t in runs]==list(ADMITTED),'both scenes in a fixed order')
    layers=[scene_layers(t) for t in runs];bounds=[extent(k) for k in layers]
    cols=max(e-w+1 for _,(w,e,b,t) in bounds)
    rows=max(t-b+1 for _,(w,e,b,t) in bounds)
    # The same 4 cm cell has the same size throughout the six panels.
    data_w,data_h=954,622
    panels=[];regions=[]
    def reserve(x,y,w,h):
        require(0<=x<x+w<=WIDTH and 0<=y<y+h<=HEIGHT,'page bounds')
        require(all(x+w<=left or right<=x or y+h<=top or bottom<=y for left,top,right,bottom in regions),
                'overlapping layout regions')
        regions.append((x,y,x+w,y+h))
    reserve(58,30,3154,94);reserve(58,130,3154,72)
    for row,(markers,(left,right,bottom,top)) in enumerate(bounds):
        west=left-(cols-(right-left+1))//2
        south=bottom-(rows-(top-bottom+1))//2
        xb=((west-.5)*S,(west+cols-.5)*S);yb=((south-.5)*S,(south+rows-.5)*S)
        y=222+row*906;reserve(58,y,3154,62)
        pane=[]
        for col in range(3):
            x=58+col*1062
            reserve(x,y+68,1030,49)
            reserve(x,y+120,1030,677) # includes the axis labels
            reserve(x,y+803,1030,94)
            xy,box,s=equal_xy_transform(xb,yb,x+57,y+129,data_w,data_h)
            verified=check_xy_fit(markers,xb,yb,box,xy,12.)
            pane.append(Pane(col,box,xb,yb,s,xy,verified))
        panels.append(pane)
    reserve(58,2044,3154,112)
    require(max(abs(p.pixels_per_m-panels[0][0].pixels_per_m) for row in panels for p in row)<1e-9,
            'all panels need one common scale')
    return layers,panels

def prepare():
    runs=[read_prefix(scene) for scene in ADMITTED]
    layers,panels=align_rows(runs)
    for t,layers_i,panes in zip(runs,layers,panels,strict=True):
        require(all(layers_i[k] is None for k in ('prediction_at_trigger','observed_return','new_observation',
                    'reissued_path','terminal_pose','stationary_confirmations')),'no return data admitted')
        print(json.dumps(dict(**t.counts(),axes=[panes[0].east,panes[0].north],px_per_m=panes[0].pixels_per_m,
                              verified_panels=len(panes),images_written=0),allow_nan=False),flush=True)
if __name__=='__main__':prepare()
