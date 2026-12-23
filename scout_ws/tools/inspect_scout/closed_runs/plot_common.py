"""Shared data checks and equal-scale CPU drawing primitives for closed runs."""
from pathlib import Path
from hashlib import sha256
from functools import lru_cache
from math import cos,sin
import math
from PIL import Image, ImageDraw, ImageFont
E=Path(__file__).resolve().parents[3]/'evidence'
HERE=E/'visual/return380_prep'
HERE.mkdir(parents=True,exist_ok=True)
NAV=E/'navigation/return_ticks01'
PRED=E/'perception/return_predict_v1'
DIGESTS={}
def need(v,why):
    if not v: raise ValueError(why)
def digest(p):return sha256(p.read_bytes()).hexdigest()
def check(p,expected):
    need(digest(p)==expected,p.name+' signature')
    DIGESTS[str(p.relative_to(E))]=expected
    for ln in p.read_text().splitlines():
        h,fn=ln.split()
        need(not Path(fn).is_absolute() and '..' not in Path(fn).parts and digest(p.parent/fn)==h,'seal '+fn)
        DIGESTS[str((p.parent/fn).relative_to(E))]=h
def close(a,b,l=1e-10):return abs(a-b)<l
INK='#112F43';SUB='#405E72';TEAL='#04695E';SEA='#DDF2EE';ORANGE='#A8440A';DIM='#DBE5EB'
BLUE='#1B54A0';PAPER='#FBFDFC';GRAY='#EDF2F5'
@lru_cache(None)
def font(sz,bold):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-'+
        ('Bold' if bold else 'Regular')+'.ttc',sz,index=2)
W,H=2220,1450
class Page:
    def __init__(self):
        self.im=Image.new('RGB',(W,H),PAPER);self.d=ImageDraw.Draw(self.im)
        self.textboxes=[]
    def txt(self,x,y,s,sz=26,col=INK,b=False,anchor='lm',limit=None):
        f=font(sz,b);box=self.d.textbbox((x,y),s,font=f,anchor=anchor)
        need(box[0]>0 and box[1]>=0 and box[2]<W and box[3]<H and
            (limit is None or box[2]-box[0]<=limit),f'text bounds {s} {box}')
        for other,t in self.textboxes:
            need(min(box[2],other[2])<=max(box[0],other[0]) or
                 min(box[3],other[3])<=max(box[1],other[1]),'label overlap '+s+' / '+t)
        self.textboxes.append((box,s));self.d.text((x,y),s,font=f,anchor=anchor,fill=col)
    def line(self,points,col=DIM,w=2):self.d.line(points,fill=col,width=w)
    def rect(self,box,color,edge=None,w=1):self.d.rectangle(box,fill=color,outline=edge,width=w)
    def dot(self,x,y,r,color):self.d.ellipse((x-r,y-r,x+r,y+r),fill=color)
    def arrow(self,x,y,a,L,col,w=5):
        u,v=x+L*math.cos(a),y-L*math.sin(a)
        self.line([(x,y),(u,v)],col,w)
        self.d.polygon([(u,v)]+[(u-16*math.cos(a+d),v+16*math.sin(a+d)) for d in (-.47,.47)],fill=col)

DARK='#102F44'
class Painter(Page):
    def __init__(self):
        super().__init__()
    def flag(self,x,y,m,col=DARK,sz=23,anchor='mm'):
        l,t,r,b=self.d.textbbox((x,y),m,font=font(sz,True),anchor=anchor)
        self.d.rounded_rectangle((l-7,t-5,r+7,b+6),5,fill='#FFFFFF')
        self.txt(x,y,m,sz,col,True,anchor)
    def glyph(self,x,y,a,l,col,w=3,head=8):
        u,v=x+l*cos(a),y-l*sin(a)
        self.line([(x,y),(u,v)],col,w)
        self.d.polygon([(u,v)]+[(u-head*cos(a+z),v+head*sin(a+z)) for z in (-.48,.48)],fill=col)
    def legend(self,x,y,name,color,edge):
        self.rect((x,y-13,x+25,y+13),color,edge,2)
        self.txt(x+40,y,name,24,edge,True)
