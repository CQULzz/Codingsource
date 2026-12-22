"""Audit six recorded Garage frames after inference. No planner, simulator or GPU model is run."""
from pathlib import Path
import json
from hashlib import sha256

import numpy as np
from scipy.ndimage import distance_transform_edt
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Patch, Rectangle

from scout_perception.bag import xyz
from scout_perception.check_plane import samples

OUT = Path('evidence/perception')
READY = Path('evidence/garage/READY_FOR_PERCEPTION.json')
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
REG = FontProperties(fname=FONT)
BOLD = FontProperties(fname=FONT.replace('Regular','Bold'))
INK = '#162e45'
MUTED = '#41576a'
BG = '#f9fbfd'
GROUPS = ('slope','flat')


def fit(points):
    # Independent of odometry, ground mask, plane fit, HT and collision mesh.
    # Fixed XY window in both maps. Endpoints are already in gravity-aligned map.
    x,y,z = points.T
    keep = np.isfinite(points).all(axis=1) & (np.abs(x)<=1.2) & (y>=.25) & (y<=1.5)
    x,y,z = x[keep], y[keep], z[keep]
    A = np.column_stack([x,y,np.ones(len(x))])
    valid = np.ones(len(x),bool)
    for _ in range(4):
        coeff, _, rank, _ = np.linalg.lstsq(A[valid],z[valid],rcond=None)
        if rank != 3:
            raise ValueError('degenerate audit window')
        residual = z-A@coeff
        valid = abs(residual)<max(.01,3*np.median(abs(residual)))
    return dict(points=len(x),inliers=int(valid.sum()),gradient=coeff[:2].tolist(),
                intercept=float(coeff[2]),signed_deg=np.degrees(np.arctan(coeff[:2])).tolist(),
                abs_error_p95_m=float(np.percentile(abs(residual[valid]),95)))


def read(name):
    meta = json.loads(READY.read_text())['samples'][name]
    db = Path('evidence/garage')/name/'sample/sample_0.db3'
    if sha256(db.read_bytes()).hexdigest()!=meta['sha256']:
        raise ValueError('sample archive changed')
    out = []
    log = [json.loads(s) for s in (OUT/f'garage_{name}01.jsonl').read_text().splitlines()][1:]
    for frame,(ns,batch) in enumerate(samples(db),1):
        with np.load(OUT/f'garage_{name}01/frame_{frame:04}.npz',allow_pickle=False) as data:
            p = {k:data[k] for k in data.files}
        if p['ns']!=ns or sha256(batch['points'].data).hexdigest()!=log[frame-1]['sha256']:
            raise ValueError('raw inputs do not match replay')
        i,j = np.indices((241,241))
        x,y = p['xy'][0]+.04*(120-i),p['xy'][1]+.04*(120-j)
        cloud = fit(xyz(batch['points']))
        height = fit(np.column_stack([x.ravel(),y.ravel(),p['h'].ravel()]))
        ok = p['me'] & p['v']
        grade = ok & (np.hypot(p['slope_x'],p['slope_y'])>=np.tan(np.radians(2.)))
        a,b = np.nonzero(grade)
        k = np.floor(np.arctan2(p['slope_y'][grade],p['slope_x'][grade])*4/np.pi+.5).astype(int)%8
        # The reference pair follows the physical incline of the ramp in map XY.
        # At the level spawn it is only a comparison of +/-y, not uphill/downhill.
        rows={}
        boundary=distance_transform_edt(p['me'])*.04
        for label, first, second in [('per_cell',p['s'][k,a,b],p['s'][(k+4)%8,a,b]),
                                    ('minus_y_vs_plus_y',p['s'][6,a,b],p['s'][2,a,b])]:
            rows[label]={}
            for threshold in (.5,.65):
                flip = (first>=threshold)!=(second>=threshold)
                rows[label][str(threshold)] = dict(flips=int(flip.sum()),
                    first_only=int(((first>=threshold)&flip).sum()),
                    second_only=int(((second>=threshold)&flip).sum()),
                    local_gradient_bins=np.bincount(k[flip],minlength=8).tolist(),
                    within_8cm_of_missing_support=int((boundary[grade][flip]<=.0800001).sum()),
                    ahead_of_start=int((y[grade][flip]>0).sum()))
        out.append(dict(ns=ns,frame=frame,cloud_fit=cloud,height_fit=height,measured=int(p['me'].sum()),
                        scored=int(ok.sum()),grade_cells=len(k),unscored_direct=int((p['me']&~ok).sum()),
                        veto=int(p['ob'].sum()),hard=int(p['hard'].sum()),thresholds=rows))
    if len(out)!=3:
        raise ValueError('expected the two three-frame samples')
    return out,p,x,y,grade


def label(fig,x,y,s,sz,color=INK,strong=False,**kw):
    return fig.text(x,y,s,fontproperties=BOLD if strong else REG,fontsize=sz,color=color,**kw)


def map_panel(ax,p,data,cmap,lo,hi,limits):
    cx,cy=p['xy'][:2]
    h=ax.imshow(data[::-1,::-1].T,origin='lower',interpolation='nearest',
                extent=(cx-4.82,cx+4.82,cy-4.82,cy+4.82),cmap=cmap,vmin=lo,vmax=hi)
    ax.set_xlim(*limits[:2]);ax.set_ylim(*limits[2:])
    ax.set_facecolor('#e9eef4')
    ax.tick_params(labelsize=8.5,length=2,color='#8796a5',labelcolor=MUTED)
    for spine in ax.spines.values():
        spine.set_color('#c4cfda')
    ax.set_xlabel('x  (m)',fontsize=9,color=MUTED,labelpad=0)
    ax.set_ylabel('y  (m)',fontsize=9,color=MUTED,labelpad=0)
    if limits[1]>0:
        ax.plot(0,.12,'o',mec='white',mew=1.0,ms=5,mfc=INK)
        ax.annotate('',xy=(0,.73),xytext=(0,.12),arrowprops=dict(arrowstyle='->',color=INK,lw=1.3))
    return h


def main():
    stats={}; arrays={}
    for group in GROUPS:
        stats[group],*arrays[group]=read(group)
    report=dict(units='metres, signed angle in degrees',window_m=dict(x=[-1.2,1.2],y=[.25,1.5]),
                comparison='measured and scored gradient >= 2 degrees; same front cell; first axis is -y for fixed pair',
                fit='Original gravity-registered point XYZ and finite GPU h cells fitted separately, no tilt or masks in regression. Shared simulator registration.',
                **stats)
    (OUT/'garage_profile.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    fig=plt.figure(figsize=(16,10.8),facecolor=BG,dpi=145)
    label(fig,.045,.946,'Garage   |   坡向、地面支撑与 HT 方向判别',23,strong=True)
    label(fig,.046,.907,'原生仿真点云，坡面与平地各 3 帧。地图显示第 3 帧，箭头沿车头 +y。两组起点不同，坐标均以各自起点为原点。',12,MUTED)
    left=[.044,.347,.663]
    for x,title in zip(left,['01    沿 +y 的有符号坡度','02    直接支撑与评分范围','03    坡向门槛翻转位置']):
        label(fig,x,.859,title,14,strong=True)
    state_cmap=ListedColormap(['#e9eef4','#92c4d7','#0c6672','#bc4d48'])
    for row,group in enumerate(GROUPS):
        p,x,y,grade=arrays[group]
        d=stats[group][-1]
        top=[.793,.434][row]
        gy=np.degrees(np.arctan(p['slope_y']))
        az=np.ma.masked_where(~p['me'],gy)
        s='坡面' if group=='slope' else '平地起点'
        label(fig,left[0],top+.021,f"{s}   ·   原始点云拟合 {d['cloud_fit']['signed_deg'][1]:+.3f}°".replace('-0.000','0.000'),11)
        label(fig,left[1],top+.021,f"直测 {d['measured']:,}   /   可评分 {d['scored']:,}   /   否决 {d['veto']:,}",11)
        ax=fig.add_axes([left[0]+.012,top-.267,.243,.267])
        gradient=map_panel(ax,p,az,'RdBu_r',-6,6,(-3.,3.,-3.,3.))
        ax.add_patch(Rectangle((-1.2,.25),2.4,1.25,fill=False,ec='#263543',lw=1,ls='--'))
        ax=fig.add_axes([left[1]+.012,top-.267,.243,.267])
        state=np.where(p['ob'],3,np.where(p['me'],np.where(p['v'],2,1),0))
        map_panel(ax,p,state,state_cmap,-.5,3.5,(-4.8,4.8,-4.8,4.8))
        if group=='slope':
            ax.add_patch(Rectangle((-1.74,-2.21),1.52,1.52,fill=False,ec=INK,lw=1.3))
    bar=fig.colorbar(gradient,cax=fig.add_axes([.073,.116,.206,.012]),orientation='horizontal',ticks=[-6,-3,0,3,6])
    bar.ax.tick_params(labelsize=9,length=2,color=MUTED,labelcolor=MUTED)
    bar.outline.set_visible(False)
    label(fig,.048,.065,'负值为沿 +y 下坡。虚线框为独立拟合区域。',10,MUTED)
    legend=fig.legend([Patch(facecolor=c) for c in state_cmap.colors],
               ['未确认','直测未评分','直测有评分','否决（含质量拒绝）'],
               loc='lower left',bbox_to_anchor=(.343,.056),ncol=2,prop=REG,
               columnspacing=1.,handletextpad=.45,frameon=False,borderpad=0.)
    for t in legend.get_texts():t.set_color(MUTED)
    p,x,y,grade=arrays['slope']
    up,down = p['s'][6]>=.50,p['s'][2]>=.50
    state=np.where(grade,1,0); state[grade&up&~down]=2;state[grade&down&~up]=3
    fixed=stats['slope'][-1]['thresholds']['minus_y_vs_plus_y']['0.5']
    label(fig,left[2],.814,'固定比较上坡 −y 和下坡 +y，门槛 0.50',11)
    colors=['#e9eef4','#b4c6cf','#b54b31','#076d98']
    ax=fig.add_axes([left[2]+.01,.526,.248,.267])
    map_panel(ax,p,state,ListedColormap(colors),-.5,3.5,(-1.74,-.22,-2.21,-.69))
    ax.set_xticks([-1.6,-1.2,-.8,-.4]);ax.set_yticks([-2.,-1.6,-1.2,-.8])
    label(fig,left[2],.475,f"仅上坡达标 {fixed['first_only']} 格",10,colors[2],True)
    label(fig,left[2]+.126,.475,f"仅下坡达标 {fixed['second_only']} 格",10,colors[3],True)
    label(fig,left[2],.446,'灰蓝格为两向判定相同。浅灰格未纳入比较。',10,MUTED)
    label(fig,left[2],.393,'三个时刻的独立高程拟合',13,strong=True)
    for offset,t in enumerate(['样本与数据','第 1 帧','第 2 帧','第 3 帧']):
        label(fig,left[2]+[0,.112,.184,.252][offset],.35,t,10,MUTED,True)
    for num,(name,group,kind) in enumerate([('坡面点云','slope','cloud_fit'),('坡面高程','slope','height_fit'),
                                           ('平地点云','flat','cloud_fit'),('平地高程','flat','height_fit')]):
        y0=.313-num*.035
        label(fig,left[2],y0,name,10)
        for z,frame in enumerate(stats[group]):
            theta=frame[kind]['signed_deg'][1]
            label(fig,left[2]+[.112,.184,.252][z],y0,('0.000°' if abs(theta)<.0005 else f'{theta:+.3f}°'),10)
    label(fig,left[2],.159,'仅在直接实测、有评分且坡度 ≥ 2° 的格上比较。',10,MUTED)
    local=stats['slope'][-1]['thresholds']['per_cell']['0.5']
    label(fig,left[2],.127,f"逐格选坡向时有 {local['flips']} 格翻转，其中 {local['within_8cm_of_missing_support']} 格距缺测格",10,MUTED)
    label(fig,left[2],.096,f"不超过 8 cm。固定坡向后有 {fixed['flips']} 格，车前 {fixed['ahead_of_start']} 格。",10,MUTED)
    label(fig,left[2],.055,'判别变化不代表车辆已通过或更安全。',11,'#9e462b',True)
    fig.savefig(OUT/'garage_profile.png',dpi=145)
    plt.close(fig)


if __name__=='__main__':
    main()
