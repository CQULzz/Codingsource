"""Static scientific plots of Scout's recorded grids. No ROS, GPU or image inputs."""
from pathlib import Path
from functools import lru_cache
from math import sin, cos, atan2, hypot, pi, ceil, floor
import hashlib
import json
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageColor

WS = Path(__file__).resolve().parents[2]
DATA, OUT = WS/'evidence/perception', WS/'evidence/visual'
OUT.mkdir(exist_ok=True)
INK, MUTED, ACCENT, BG = '#132F45', '#476174', '#007468', '#FCFDFC'
UNKNOWN, OB, UNSCORED, FAR, NEAR = '#E9EEF1', '#916677', '#A2B3C0', '#9EDFD0', '#CEF0EA'
TRACK, PATH, REVERSE, HUB, GOAL = '#1A4EB8', '#CA4300', '#7126AD', '#093F50', '#A62051'
S = .04

def require(ok, message):
    if not ok:
        raise ValueError(message)

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def sample(frame, moving=True, folder=None, log=None):
    folder = folder or (DATA/'moving' if moving else DATA)
    log = log or DATA/('moving.jsonl' if moving else 'replay_first20.jsonl')
    history = []
    with log.open() as stream:
        meta = json.loads(next(stream))
        for line in stream:
            row = json.loads(line)
            require(row['frame'] == len(history)+1 and (not history or row['ns']>history[-1]['ns']), 'log order')
            history.append(row)
            if row['frame'] == frame:
                break
    require(len(history) == frame, 'frame absent')
    archive = folder/f'frame_{frame:04d}.npz'
    with np.load(archive, allow_pickle=False) as src:
        a = dict(src.items())
    a['archive'] = str(archive.relative_to(WS))
    a['sha256'] = sha(archive)
    require(int(a['ns']) == row['ns'] and np.allclose(row['root_m'],a['root_m'],rtol=0,atol=1e-10),'stamp or pose mismatch')
    require(a['pose_ns'][0]<=a['ns']<=a['pose_ns'][1], 'odometry bracket')
    b = a['base']
    require(np.allclose(a['root_m'], [b[0,3],b[1,3],atan2(b[1,0],b[0,0])],rtol=0,atol=1e-10),'base mismatch')
    require(np.allclose(a['xy'][2],S) and np.max(abs(a['xy'][:2]-a['root_m'][:2]))<=S/2+1e-5,'grid registration')
    me, ob, ph, v, h, s = [a[k] for k in ('me','ob','ph','v','h','s')]
    require(all(t.shape==(241,241) and t.dtype==bool for t in (me,ob,ph,v)) and s.shape==(8,241,241),'layout')
    require(not np.any(me&(~ph|ob|~np.isfinite(h))), 'support mismatch')
    ok = me & v
    require(np.isfinite(s[:,ok]).all() and ((s[:,ok]>=0)&(s[:,ok]<=1)).all(),'invalid probabilities')
    for key,number in [('measured',me.sum()),('obstacles',ob.sum()),('scored',ok.sum()),
                       ('varying',(np.ptp(s[:,ok],axis=0)>1e-5).sum())]:
        if key in row:
            require(row[key]==number, f'{key} mismatch')
    a['ok'] = ok
    return a, history, meta

def rgb(color):
    return ImageColor.getrgb(color)

def paint(a, colors, lo=0, hi=1):
    stops = np.array([rgb(c) for c in colors])
    x = np.linspace(lo,hi,len(stops))
    return np.stack([np.interp(a,x,k) for k in stops.T],axis=-1).round().astype('uint8')

@lru_cache(None)
def font(size, weight):
    return ImageFont.truetype(f'/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc',size,index=2)

class Page:
    def __init__(self,w,h):
        self.im = Image.new('RGB',(w,h),BG)
        self.d = ImageDraw.Draw(self.im)
    def label(self,x,y,t,size=25,color=INK,weight='Regular',anchor='lm'):
        self.d.text((x,y),str(t),font=font(size,weight),fill=color,anchor=anchor)
    def rule(self,x,y,x2,col='#BECED4',width=2):
        self.d.line((x,y,x2,y),fill=col,width=width)
    def dot(self,p,r,fill,edge='white',w=3):
        x,y=p
        self.d.ellipse((x-r,y-r,x+r,y+r),fill=fill,outline=edge,width=w)
    def arrow(self,p,q,color,width=4,head=14):
        x,y=p
        a,b=q
        t=atan2(b-y,a-x)
        self.d.line((x,y,a,b),fill=color,width=width)
        self.d.polygon([(a,b)]+[(a-head*cos(t+z),b-head*sin(t+z)) for z in (-.48,.48)],fill=color)
    def key(self,x,y,c,t,size=23):
        self.d.rectangle((x,y-11,x+23,y+12),fill=c,outline='#8797A1',width=1)
        self.label(x+34,y,t,size,MUTED)
    def save(self,name):
        self.im.save(OUT/(name+'.png'),compress_level=5)
        print(OUT/(name+'.png'),flush=True)

class Map:
    """Native [i,j] runs along -x and -y. Pixels run right on +x and down on -y."""
    def __init__(self,page,raw,xy,left,top,scale,window=None):
        self.page=page
        w=raw.shape[0]
        require(raw.shape==(241,241,3) and w==241,'map shape')
        # Each corner is an outer cell boundary. No smoothing, no filled holes.
        grid = raw[::-1,:,:].transpose(1,0,2)
        x,y=xy[:2]
        i,j,n = (0,0,w) if window is None else window
        require(i>=0 and j>=0 and max(i,j)+n<=w, 'crop outside map')
        self.x0,self.y1=x+(i-120.5)*S,y+(120.5-j)*S
        self.left,self.top,self.size,self.ppm = left,top,n*scale,scale/S
        self.x1,self.y0=self.x0+n*S,self.y1-n*S
        page.im.paste(Image.fromarray(grid[j:j+n,i:i+n]).resize((self.size,)*2,getattr(Image, "Resampling", Image).NEAREST),(left,top))
        page.d.rectangle((left-1,top-1,left+self.size,top+self.size),outline='#91A7B1',width=2)
    def pt(self,pos):
        x,y=pos[:2]
        return (round(self.left+(x-self.x0)*self.ppm-.5),round(self.top+(self.y1-y)*self.ppm-.5))
    def inside(self,pos,pad=0):
        x,y=pos[:2]
        return self.x0+pad<x<self.x1-pad and self.y0+pad<y<self.y1-pad
    def axes(self,step=2,size=23):
        p=self.page
        for a in range(ceil((self.x0+.04)/step),floor((self.x1-.04)/step)+1):
            x,y=self.pt((a*step,self.y0))
            p.d.line((x,y,x,y+8),fill=MUTED,width=2)
            p.label(x,y+28,f'{a*step:g}',size,MUTED,anchor='mm')
        for a in range(ceil((self.y0+.04)/step),floor((self.y1-.04)/step)+1):
            x,y=self.pt((self.x0,a*step))
            p.d.line((x-8,y,x,y),fill=MUTED,width=2)
            p.label(x-14,y,f'{a*step:g}',size,MUTED,anchor='rm')
        p.label(self.left+self.size/2,self.top+self.size+63,'x / m',size,MUTED,'Medium','mm')
        p.label(self.left-16,self.top-25,'y / m',size,MUTED,'Medium','rm')
    def trace(self,points,col,width):
        pts=[self.pt(q) for q in points]
        self.page.d.line(pts,fill=col,width=width,joint='curve')
    def car(self,pos,r=18):
        x,y=self.pt(pos)
        t=pos[2]
        for scale,c in [(r+5,'white'),(r,TRACK)]:
            self.page.d.polygon([(x+scale*cos(t+a)*k,y-scale*sin(t+a)*k) for a,k in
                [(0,1.25),(2.45,1),(pi,.44),(-2.45,1)]],fill=c)
