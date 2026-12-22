"""Read v903/904 direct CDR, feedback and fixed-centre geometry. No planner, ROS or inference."""
from math import sin,cos,pi,hypot,dist,atan2,sqrt
from hashlib import sha256
from zipfile import ZipFile
from pathlib import Path
import json,numpy as np
from draw import Page,WS,OUT,INK,MUTED,ACCENT,BG,TRACK,require,font
from door_run import digest,aligned
from tunnel120_run import grid,rows
from indoor391_map import read_wire

D=WS/'evidence/garage/heading_geometry_01/fixed_centre_01'
P=WS/'evidence/perception/heading_sensitivity_v1/v903'
R=WS/'evidence/sim/indoor_door_detour02'
NAME='heading903_geometry'
RED='#AD3C2F';GOLD='#94500B';PURPLE='#683A94';LIGHT='#E5EDF0';LINE='#A9BDC8'
def read(f):return json.loads(f.read_bytes())
def transform(p,u,v):
    x,y,h=p
    return x+u*cos(h)-v*sin(h),y+u*sin(h)+v*cos(h)
def rectangle(p,b):
    x,y,a,d=b
    return [transform(p,x+t*a,y+w*d) for t,w in [(1,1),(-1,1),(-1,-1),(1,-1)]]
def near(q):return abs(q)<1.e-7
def evidence():
    ref=read(D/'figure.json')
    require(digest(D/'figure.json')=='ea7117a72013b49b036b6e5a3382b5439001ea4f382359d485e3cc6e2c2c46db','five cases')
    for line in (D/'HANDOFF.sha256').read_text().splitlines():
        h,k=line.split('  ',1)
        if not k.startswith('/'):require(h==digest(D/k),k)
    ix=read(P/'index.json');execution={q['v']:q['ex'] for q in read(P/'execution.json')}
    for k in ['trajectory.jsonl','receipts.jsonl','rejection_cdr.zip']:
        require(digest(R/k)==ix['source'][k],k)
    original={q['stamp_ns']//100000000:q for q in rows(R/'trajectory.jsonl') if 90300000000<=q['stamp_ns']<=90500000000}
    inst={r['v']:r for r in ix['entries']};native={};poses=[];packet={};inputs={}
    for f in [D/'figure.json',D/'HANDOFF.sha256',P/'index.json',P/'execution.json',P/'903.npz',P/'904.npz',R/'trajectory.jsonl',R/'receipts.jsonl']:
        inputs[str(f.relative_to(WS))]=digest(f)
    inputs[str((R/'rejection_cdr.zip').relative_to(WS))]=ix['source']['rejection_cdr.zip']
    with ZipFile(R/'rejection_cdr.zip') as z:
        for v in [903,904,905]:
            sub=inst[v];p=sub['start'];ns=v*100000000
            def raw(k):
                record=sub['wire']['/scout/'+k];data=z.read(record['name'])
                require(record['name']==f'{ns}/{k}.cdr' and record['bytes']==len(data) and
                    sha256(data).hexdigest()==record['sha256'],'original '+k)
                return data
            od=read_wire(raw('odom'),'odom',ns)[0]
            require(aligned(p,[*od['xyz'][:2],od['yaw']]) and original[v]['odom_xyyaw']==p and
                sub['receipts']['version']==v and sub['receipts']['measured_pose'][:3]==p,'pose at v'+str(v))
            poses.append(p);packet[v]=sub['wire']
            if v==905:break
            a,centre=grid(raw('ht'),ns,p)
            x,y=ix['lo'];i,j=x-centre[0]+120,y-centre[1]+120
            with np.load(P/f'{v}.npz',allow_pickle=False) as crop:
                for k in ('me','ob','ph','v','hard','fresh','expired','h',*[f's{n}' for n in range(8)]):
                    b=crop['s'][int(k[-1])] if k.startswith('s') else crop[k]
                    require(np.array_equal(b,a[k][i:i+b.shape[0],j:j+b.shape[1]],equal_nan=True),'direct CDR and ROI '+k)
            native[v]=(a,centre)
    def score(v,key):
        x,y,k=key;raw,(u,t)=native[v];idx=x-u+120,y-t+120
        require(all(raw[j][idx] for j in ('ph','me','v')) and not raw['ob'][idx],'support')
        return float(raw[f's{k}'][idx])
    drive=[]
    for v in (903,904):
        e=execution[v];s=inst[v];f=s['feedback'];p=original[v+1]
        require(f==inst[v+1]['current_step'] and f['action']['source_version']==p['source_version']==v and
            p['turn_rad']==e['yaw_delta_rad']==0 and f['action']['signed_m']==p['signed_m']>0
            and e['start']==s['start']==poses[v-903] and e['end']==s['feedback_pose']==poses[v-902]
            and near(dist(e['start'][:2],e['end'][:2])-p['signed_m']) and e['cmd']=='F' and
            e['A']['all_pass'] and not e['B']['all_pass'],'real motion or diagnostic read')
        for family in ['A','B']:
            for point in e[family]['reads']:
                require(score(v,point['key'][:3])==point['score'] and point['key'][3]==50,'current gate')
        drive.append(dict(source=v,readback=v+1,signed_m=p['signed_m'],A=e['A']['reads'],B=e['B']['reads']))
    line=ref['obstacle_segment_xy'];edge=line[0][0]
    require(line[1][0]==edge and ref['source_ht']==packet[903]['/scout/ht']['sha256'] and
        ref['recorded_source_poses']==poses[:2] and ref['rows'][0]['end_actual_xyyaw']==poses[2]
        and near(sum(q['signed_m'] for q in drive)-ref['rows'][0]['distance_m']),'v903 through 905')
    geo=ref['vehicle']['body_frame_rectangles_cx_cy_hx_hy'];cases=ref['rows']
    require([r['real'] for r in cases]==[True,False,False,False,False] and
            [r['role'] for r in cases]==['recorded_903_904','keep_C_L','keep_C_U','keep_B_s1','keep_B_s2'],'roles')
    for n,r in enumerate(cases):
        pose=r['start_xyyaw'];x,y,k=r['raw_key'];offset={1:(9,9),2:(0,12)}[k]
        require([round(pose[i]/.04)+offset[i] for i in (0,1)]==[x,y] and
          score(903,r['raw_key'])==r['raw_score'] and (r['raw_score']<.5)==(n==3)
          and (n==0 or near(pose[2]-k*pi/4) and near(r['distance_m']-.04*sqrt(2))),'forward offset, length, score')
        # These straight segments have nondecreasing x. The minimum x corner at t=0
        # projects onto the finite original east face. Test each height-band projection separately.
        closest={}
        for label,boxes in geo.items():
            allpts=[q for b in boxes for q in rectangle(pose,b)]
            corner=min(allpts,key=lambda p:p[0])
            gap=max(0,corner[0]-edge)
            lo,hi=r['minimum_xy_m'][label]
            if not line[0][1]<=corner[1]<=line[1][1]:
                corner=next(q for q in allpts if near(q[0]-corner[0]) and line[0][1]<=q[1]<=line[1][1])
            require(lo-1e-9<=gap<=hi+1.e-9 and (gap==0)==(n==3),'finite-face gap '+label)
            closest[label]=dict(corner=corner,distance_m=gap)
        r['independent_xy']=closest
        require((r['wheels']=='intersection')==(n==3),'wheel cylinder witness')
        if n==3:require(r['initial_wheel'][0]['wheel']==[-.249,.29153] and r['initial_wheel'][0]['face']==10425,'left rear')
    C=poses[0];Q=transform(C,.4825,0);sep=dist(cases[3]['start_xyyaw'][:2],cases[4]['start_xyyaw'][:2])
    require(dist(Q,ref['Q_actual_heading_mapping'])<1.e-8 and [round(v/.04) for v in Q]==[88,395] and
        cases[1]['start_xyyaw'][:2]==cases[2]['start_xyyaw'][:2]==C[:2] and near(sep-sqrt(.36**2+.12**2)),'fixed reference')
    return dict(sources=inputs,packets=packet,poses=poses,motion=drive,inverse_centre_separation_m=sep,
        original_geometry=ref,scope='Real Indoor simulation motion v903 and v904 only. Other four rows are offline positive probes. Fixed HT at v903. No dynamics or calibration.')
def dash(d,p,q,color,width=3,step=12):
    a,b=p;dx=q[0]-a;dy=q[1]-b;l=hypot(dx,dy)
    if l<1:return
    for j in range(0,int(l),step):
        t=min(j+step*.52,l)
        d.line((a+dx*j/l,b+dy*j/l,a+dx*t/l,b+dy*t/l),fill=color,width=width)
def plot(z):
    ref=z['original_geometry'];geo=ref['vehicle']['body_frame_rectangles_cx_cy_hx_hy'];cases=ref['rows']
    page=Page(2820,1730);d=page.d
    def tx(x,y,s,sz=26,col=INK,b=False,anchor='lm',limit=None):
        f=font(sz,'Bold' if b else 'Regular')
        bnd=d.textbbox((x,y),str(s),font=f,anchor=anchor)
        require(0<bnd[0]<bnd[2]<2820 and 0<bnd[1]<bnd[3]<1730 and (not limit or bnd[2]-bnd[0]<=limit),'text bounds '+str(s))
        page.label(x,y,s,sz,col,'Bold' if b else 'Regular',anchor)
    tx(62,53,'INDOOR   /   detour02     ·     闭环仿真记录与事后几何核验     /     v903 → v905',26,ACCENT,True)
    tx(62,123,'固定车心时两档分数都高于 0.50。固定前缘格时，反推车心相差 379.47 mm',51,INK,True)
    tx(63,195,'仅第 1 列实走。其余 4 列在原 v903 地图上假设正向直移 56.569 mm，连起姿一起检查。平移读分门槛为 0.50。',30,MUTED)
    # Five independently framed views. Same axes, same metric scale, corresponding table columns.
    left=301;step=494;w=455;top=398;h=440;scale=250.;xmin=2.39;ymax=16.22
    def center(i):return left+i*step+w/2
    for i,j,col,bg,s in [(0,0,TRACK,'#E3EDF9','实走两拍'),(1,2,ACCENT,'#DEEFEA','假设 1　固定原车心 C，读格随方向移动'),(3,4,PURPLE,'#EFE7F4','假设 2　固定前缘格 B，按通道反推车心')]:
        d.rounded_rectangle((left+i*step-7,248,left+j*step+w+7,313),10,fill=bg)
        tx((center(i)+center(j))/2,279,s,30,col,True,'mm',(j-i)*step+w-10)
    tx(62,281,'比较条件',28,MUTED,True)
    tx(62,354,'起始车头',27,MUTED,True)
    tx(62,438,'地图坐标',27,INK,True)
    tx(62,485,'+X 向右 →',24,MUTED);tx(62,527,'+Y 向上 ↑',24,MUTED);tx(62,570,'单位 m',24,MUTED)
    tx(62,646,'原方块东面',25,INK,True);tx(62,690,'x = 2.7088',24,MUTED)
    d.line((66,760,191,760),fill=INK,width=5)
    for k in (66,191):d.line((k,751,k,769),fill=INK,width=4)
    tx(128,794,'0.50 m',23,MUTED,False,'mm')
    for n,r in enumerate(cases):
        xbase=left+n*step;col=TRACK if n==0 else ACCENT if n<3 else PURPLE
        p=r['start_xyyaw'];cross=n==3
        def pt(q,check=True):
            x=xbase+(q[0]-xmin)*scale;y=top+(ymax-q[1])*scale
            if check:require(xbase+1<x<xbase+w-1 and top+1<y<top+h-1,'map overflow')
            return x,y
        desc=['63.435°　原姿态','45°　名义姿态','90°　名义姿态','45°　反推姿态','90°　反推姿态'][n]
        tx(center(n),353,desc,30,col,True,'mm',w)
        d.rectangle((xbase,top,xbase+w,top+h),fill='#F2F6F7',outline='#B6C7CD',width=2)
        for x in [2.5,3,3.5,4]:
            xx=pt((x,15.3))[0];d.line((xx,top+1,xx,top+h-1),fill='#D4E0E4',width=2)
            tx(xx,top+h+24,f'{x:.1f}',20,MUTED,False,'mm')
        for y in [14.5,15,15.5,16]:
            yy=pt((3.,y))[1];d.line((xbase+1,yy,xbase+w-1,yy),fill='#D4E0E4',width=2)
            if not n:tx(xbase-11,yy,f'{y:.1f}',20,MUTED,False,'rm')
        a,b=map(pt,ref['obstacle_segment_xy'])
        d.rectangle((xbase+2,b[1],a[0],a[1]),fill='#D8C4B0')
        d.line([a,b],fill='#80563E',width=6)
        # The dashed outline is the real vehicle's padded dimensions at each stated start.
        for key in ['padded','body','base','wheel_boxes']:
            for k,box in enumerate(geo[key]):
                poly=[pt(q) for q in rectangle(p,box)]
                if key=='padded':
                    for aa,bb in zip(poly,poly[1:]+poly[:1]):dash(d,aa,bb,col,3,12)
                elif key=='body':d.polygon(poly,fill='#FCFDFC',outline=col,width=3)
                elif key=='base':d.polygon(poly,fill='#DDE8EE' if not cross else '#FAE1D7',outline='#516F7F' if not cross else RED,width=3)
                else:d.polygon(poly,fill=RED if k==2 and cross else '#486371',outline='#1D4054',width=2)
        d.line([a,b],fill='#80563E',width=3)
        if cross:
            x,y=pt(transform(p,-.249,.29153));page.dot((x,y),8,'#FCEAE1',RED,3)
            d.line((x-46,y-88,x-9,y-12),fill=RED,width=3)
            tx(x-50,y-110,'左后轮',22,RED,True,'mm')
        else:
            corner=r['independent_xy']['padded']['corner'];u=pt(corner);t=pt((2.7088,corner[1]))
            d.line((t,u),fill=GOLD,width=5)
            for x,y in [t,u]:d.line((x,y-6,x,y+6),fill=GOLD,width=3)
        # A ray locates a read; only the blue three-point segment connects measured centres.
        pos=pt(p);k=r['raw_key'];q=(k[0]*.04,k[1]*.04);e=pt(q)
        dash(d,pos,e,'#718B93',3,10)
        page.arrow(pt(transform(p,.145,0)),pt(transform(p,.345,0)),col,5,16)
        x,y=e
        d.polygon([(x,y-10),(x+10,y),(x,y+10),(x-10,y)],fill=RED if cross else col,outline='#FFFFFF',width=2)
        tx(x+13,y-23,['A','A','s2','B','B'][n],24,RED if cross else col,True)
        if n==0:
            track=[pt(a) for a in z['poses']]
            d.line(track,fill=TRACK,width=7)
            for j,q in enumerate(track):page.dot(q,[7,4,5][j],TRACK,'#FFFFFF',2)
            q=pt((88*.04,395*.04));page.dot(q,7,'#FFF',PURPLE,3);tx(q[0]+1,q[1]-27,'B',22,PURPLE,True,'mm')
        else:page.dot(pos,8,'white',col,4)
    x=62;y=924
    for off,col,t in [(0,'#D8C4B0','原方块局部'),(293,'#486371','车轮外接盒'),(581,'#DDE8EE','底盘'),(796,'#FCFDFC','车体实线'),(1102,ACCENT,'虚线外廓为每侧加 2 cm'),(1645,GOLD,'包络至东面净距'),(2058,PURPLE,'菱形为分数读格，箭头为车头')]:
        page.key(x+off,y,col,t,24)
    page.rule(62,969,2755)
    rowspec=[('起始车心 / m',lambda i,r:'(%.2f, %.2f)'%tuple(r['start_xyyaw'][:2])),
        ('v903 读格',lambda i,r:'(%d, %d)　s%d'%tuple(r['raw_key'])),
        ('HT 当前分',lambda i,r:f"{r['raw_score']:.6f}　"+('低于门槛' if i==3 else '通过')),
        ('车体净距 / mm','body'),('包络净距 / mm','padded'),('底盘净距 / mm','base'),('轮盒净距 / mm','wheel_boxes'),
        ('轮胎圆柱',lambda i,r:'起姿左后轮相交' if i==3 else '分离')]
    for j,(label,get) in enumerate(rowspec):
        y=1007+j*56
        if j in (2,4):d.rounded_rectangle((52,y-24,2763,y+26),7,fill='#EDF3F3')
        tx(66,y,label,25,INK,True)
        for i,r in enumerate(cases):
            s=get(i,r) if callable(get) else ('相交' if i==3 else '%.3f'%(1000*r['independent_xy'][get]['distance_m']))
            ink=RED if i==3 and j>=2 else ACCENT if j==2 else INK
            tx(center(i),y,s,28,ink,j in (2,4,7),'mm',w)
    page.rule(62,1440,2755)
    tx(62,1481,'只有蓝色 3 个车心点来自实体回读。',28,TRACK,True)
    tx(580,1481,'v903、904 分别前进 60.000 和 29.443 mm，v905 回读 (3.36, 15.44) m。两拍都在门洞外。',27,INK)
    tx(62,1542,'实姿 63.435° 采用最近方向 s1。A 为实际起步读格。沿实姿车头投影 0.4825 m 落在 B 格，B 的 s1 低分来自同一张图上的另一处。',27,INK)
    tx(62,1600,'表列全段最小水平净距，图示起姿。B 格按 45° 档反推时，起姿底盘和左后轮均与方块相交。若按连续距离反推，底盘净距 8.634 mm，左后轮仍相交。',26,MUTED)
    tx(62,1658,'几何来自原场景网格的事后核验，未输入规划器。通道中心角只是假设，训练含 ±22.5° 扰动。不能由此分离位置和朝向的作用，也不能据分数判断物理安全。',26,MUTED)
    page.save(NAME)
    z['map']=dict(xmin=xmin,ymax=ymax,px_per_m=scale,panel_wh=[w,h],same_xy=True)
    z['png_sha256']=digest(OUT/(NAME+'.png'))
    (OUT/(NAME+'.json')).write_text(json.dumps(z,ensure_ascii=False,allow_nan=False,indent=1)+'\n')
if __name__=='__main__':plot(evidence())
