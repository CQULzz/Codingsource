"""Four actual issued map snapshots. No previous or future filling of unknowns."""
from math import dist,atan2,pi,cos,sin
from collections import defaultdict
import json
import numpy as np
from PIL import Image
import plot_common as P
from detour_read import NEW,ROOT,TICK,ingest_packets,read_wire,path,aligned,rd
from return_indoor30 import occupancy
from plot_common import HERE,digest,need
from detour_plot import INK,MUT,BLUE,RED,GREEN,VIO,ORANGE,GRAY
UNK='#FAFCFC';OBS='#BAC8CD';UNDR='#B2E3CF';NO='#DB826A'
def fetch(d,root,key,vs):
    ar=root/'arrival.jsonl';need(digest(ar)==d[key]['arrival_sha'],'sealed arrival')
    topics=['observed','untraversed','navigation_status','path','odom']
    by=defaultdict(lambda: defaultdict(list))
    for q in map(json.loads,ar.open()):
        if q['version'] in vs and q['topic'] in topics:by[q['version']][q['topic']].append(q)
    for v in vs:
        ns=v*TICK
        buf,_,sha=ingest_packets(by[v],ns,ROOT=root)
        n=read_wire(buf['navigation_status'],'navigation_status',ns)[0]
        od=read_wire(buf['odom'],'odom',ns)[0]
        r=d[key+'_frames'][v-301]
        plan=path(buf['path'],ns)
        need(n['version']==r['v']==v and n['plan_ns']==n['map_ns']==ns and n['status']==r['status']
            and aligned([*od['xyz'][:2],od['yaw']],r['pose']) and len(plan)==n['path_poses']
            and (not plan if key=='old' else d['actual_paths'][str(v)]==plan),'matched decision')
        (ix,iy),obs=occupancy(buf['observed'],ns);(jx,jy),und=occupancy(buf['untraversed'],ns)
        need((ix,iy,obs.shape)==(-46,-168,(313,422)) and (jx,jy,und.shape)==(-45,-168,(313,421)) and
             set(np.unique(obs))=={-1,0,100} and set(np.unique(und))=={-1,100},'published grid domain')
        u=np.zeros_like(obs,dtype=bool);u[:,1:]=und==100
        need(not np.any(u&(obs!=0)) and int(u.sum())==n['untraversed_cells'],'published untraversed')
        codes=np.zeros_like(obs,dtype='u1');codes[obs==0]=1;codes[u]=2;codes[obs==100]=3
        hubs=[int(codes[y-iy,x-ix]) for x,y in [(192,-24),(168,-24)]]
        need(hubs=={380:[2,2],410:[1,2],482:[1,1]}[v],'direct hub cells')
        yield dict(v=v,arm=key,source=sha,origin=[ix,iy],shape=list(obs.shape),
            counts=[int((codes==i).sum()) for i in range(4)],hub_codes=hubs,
            pose=r['pose'],path=plan,history=[q['pose'] for q in d[key+'_frames'] if q['v']<=v]),codes
def line(p,a,b,c):
    pts=[]
    for q in a:
        if pts and dist(pts[-1],q)<1e-5:continue
        if len(pts)>1 and abs(dist(pts[-2],q)-dist(pts[-2],pts[-1])-dist(pts[-1],q))<1e-5:pts.pop()
        pts.append(q)
    for (x,y),(u,v) in zip(pts,pts[1:]):
        a=atan2(v-y,u-x);l=dist((x,y),(u,v))
        pt=lambda s:(x+cos(a)*s,y+sin(a)*s)
        for i in range(0,int(l),19):
            p.line([pt(i),pt(min(i+12,l))],'white',b+3);p.line([pt(i),pt(min(i+12,l))],c,b)
def render():
    extract=HERE/'detour_data.json';need(digest(extract)=='910765d5e916cfb0da82e0069a415278470e11c2090a71305476d2fa1f981d2d','input')
    d=rd(extract);parts=[*fetch(d,ROOT,'old',[380]),*fetch(d,NEW,'new',[380,410,482])]
    need(np.array_equal(parts[0][1],parts[1][1]),'same original terrain at fork')
    P.W,P.H=2320,1700;p=P.Painter();t=p.txt
    p.rect((0,0,2320,12),GREEN)
    t(69,70,'两次选站时，目标都在已测未驶区内',52,INK,True)
    t(2243,72,'INDOOR   /   原始任务栅格',27,GREEN,True,'rm')
    t(71,145,'每幅只用当帧已发布的两层地图和实际 Path。虚线是当前计划，蓝线从 v301 返航触发点画到当帧车心。',28,MUT)
    for x,c,label in [(73,UNDR,'已测未驶'),(368,OBS,'其余已观测格'),(740,NO,'否决'),(949,UNK,'无标记')]:
        p.rect((x,196,x+31,226),c,'#99B1BC',1);t(x+45,209,label,24,INK,True)
    p.line([(1198,212),(1256,212)],BLUE,8);t(1275,210,'返航实走',24,BLUE,True)
    line(p,[(1510,212),(1585,212)],5,VIO);t(1607,210,'原计划',24,VIO,True)
    p.glyph(1862,211,0,48,INK,5,16);t(1931,210,'实姿车头',24,INK,True)
    rgb=np.array([list(bytes.fromhex(x[1:])) for x in [UNK,OBS,UNDR,NO]],dtype=np.uint8)
    step=3;lo=-25;hi=316;top=52;bot=-88;w=(hi-lo+1)*step;h=(top-bot+1)*step
    headlines=['原版 v380  ·  空路，停止','绕行版 v380  ·  枢纽一','绕行版 v410  ·  枢纽二','绕行版 v482  ·  重新签发整路']
    desc=['零动作，v381 车心保持在 (8.56, −1.36) m。','15 姿态，目标为 (7.68, −0.96) m，首拍前进 6 cm。',
        '39 姿态，目标为 (6.72, −0.96) m，首拍原地转向。','196 姿态，目标为原初姿。虚线部分此刻尚未实走。']
    for i,(r,codes) in enumerate(parts):
        x=102+i%2*1124;y=343+i//2*611
        t(x-22,y-53,headlines[i],31,RED if not i else GREEN,True)
        t(x+w,y-52,f"全图已测未驶 {r['counts'][2]:,} 格",23,MUT,False,'rm')
        ix,iy=r['origin']
        view=codes[bot-iy:top-iy+1,lo-ix:hi-ix+1][::-1];need(view.shape==(141,342),'crop')
        crop=Image.fromarray(rgb[view]);p.im.paste(crop.resize((w,h),getattr(Image,"Resampling",Image).NEAREST),(x,y))
        p.d.rectangle((x,y,x+w,y+h),outline='#9BB0B9',width=2)
        X=lambda z:x+(z/.04-lo+.5)*step
        Y=lambda z:y+(top-z/.04+.5)*step
        xy=lambda pose:(X(pose[0]),Y(pose[1]))
        for tick in [0,2,4,6,8,10,12]:
            t(X(tick),y+h+22,str(tick),19,MUT,False,'mm')
        for tick in [-3,-2,-1,0,1,2]:
            t(x-10,Y(tick),str(tick).replace('-','−'),19,MUT,False,'rm')
        track=list(map(xy,r['history']));plan=list(map(xy,r['path']))
        need(all(x<a<x+w and y<b<y+h for a,b in track+plan),'inside viewport')
        p.line(track,'white',12);p.line(track,BLUE,7)
        if plan:
            line(p,plan,6,VIO)
            a,b=plan[-1];p.d.ellipse((a-12,b-12,a+12,b+12),outline='white',width=6)
            p.d.ellipse((a-10,b-10,a+10,b+10),outline=VIO,width=4)
            p.line([(a,b-11),(a-17,b-82)],VIO,3)
            p.flag(a-16,b-97,['','枢纽一','枢纽二','初姿'][i],VIO,22)
        a,b=track[-1];p.dot(a,b,12,'white');p.dot(a,b,8,INK)
        p.glyph(a,b,r['pose'][2],35,INK,5,14)
        t(x-22,y+h+65,desc[i],24,INK)
    p.line([(70,1502),(2242,1502)],'#B8C9D2',2)
    t(72,1551,'同一坐标窗，X 向右、Y 向上，单位 m。格宽 4 cm。四幅图都是原栅格数据重绘，未用 RViz 截图推断格值。',26,INK,True)
    t(72,1608,'灰色可能包含已驶格、历史实测或当前缺支撑格，不能一律视为已走。白色无标记区不推断可行性。圈内标记为当拍已签目标。',24,MUT)
    t(72,1658,'两轮 v380 的完整栅格逐格相同。v380、v410 均先查整路无候选，再选择普通实测枢纽。后续观测只用于各自的当帧。',24,MUT)
    image=HERE/'detour_maps.png';p.im.save(image)
    meta=dict(figure_sha256=digest(image),labels=len(p.textboxes),crop=[[lo,hi],[bot,top]],pixel_per_cell=[3,3],
              codes=['unmarked','observed_other','untraversed','veto'],equal_v380=True,
              frames=[f for f,_ in parts])
    (HERE/'detour_maps.json').write_text(json.dumps(meta,separators=(',',':'))+'\n')
    print(meta['figure_sha256'],meta['labels'])
if __name__=='__main__':render()
