"""Registered third-recording issue-time keys. Native s4 from the signed CDR.
Every score glyph is sourced by world key, phase, head, route and action.
"""
from math import dist
from PIL import ImageColor
from draw import INK,MUTED,require,OUT
from indoor391_plot import Sheet
from frontier_plot import equal_xy_transform,check_xy_fit
from third_rotation_read import read,digest,put,grid,RAW
NAME='third_rotation';SIZE=(2480,2000);L,R=72,2408
TEAL='#046953';DARK='#18384D';BLUE='#1B5595';RED='#AB2F42';GRAY='#557081';FR='#93ABB7'
YELLOW='#FFD061';BG='#F1F6F8';MIST='#D8E6EA';S=.04
def tx(p,x,y,t,sz=24,c=INK,w='Regular',a='lm'):p.label(x,y,t,sz,c,w,a)
def section(p,y,head,aux):
    tx(p,L,y,head,33,DARK,'Bold');tx(p,R,y,aux,23,MUTED,'Medium','rm')
def color(q):
    stops=['#F8FBFB','#BCDAD8','#79BCB9','#347F86','#16475D'];a=max(0,min(4.,q*4))
    j=min(3,int(a));t=a-j
    return tuple(round((1-t)*x+t*y) for x,y in zip(ImageColor.getrgb(stops[j]),ImageColor.getrgb(stops[j+1])))
def read_data():
    src=OUT/(NAME+'.json')
    require(digest(src)=='e1b89d077a1807a7248dd38e706344081c4bffe0eced75c3dc4932531a236a61','archive summary')
    d=read(src);z=d['changed'];routes={x['issued']:x for x in d['routes']}
    require(d['all_checks_passed'] and d['index_rows_checked']==756 and d['original_cdr_checked']==36 and
        d['phase_degrees']==[0,90,180,270] and d['translation_gates']==260 and d['pivot_gates']==38 and
        d['issued_gates']==298 and d['unique_gates']==218 and d['changed_pivots']==len(z)==4 and not d['changed_translations'],
        'issue-time scope')
    expected=[[0,0,0,0],[0,3,0,1],[0,1,0,1],[0,0,0,0]]
    expected_next=[[0,0,0,0],[0,2,0,1],[0,1,0,0],[3,1,0,2]]
    for i,r in enumerate(routes.values()):
        a,b=r['views']
        require(a['failed_count']==expected[i] and b['failed_count']==expected_next[i] and
            len(b['missing_xy'])==[2,3,0,1][i] and set(map(tuple,b['missing_xy']))==set(map(tuple,b['obstacle_xy'])) and
            b['actual']['status']==['unsupported_pose','verified','verified','unsafe_ingress'][i]
            and (not b['actual']['ok'] or b['actual']['word']!=r['word']),'timeline')
    for j,q in enumerate(z):
        item=routes[q['issued']]['views'][0]['keys'][q['index']]
        require(q['key']==[-85+j,5,4,65] and q['centre']==[-73+j,5] and
            q['original_threshold']==.65 and [e[-1] for e in q['native_ijk']]==[4,6,0,2] and
            q['scores']==item['scores'] and q['key']==item['key'] and min(q['scores'])<.65<=q['scores'][0] and
            q['read']['me'] and not q['read']['fresh'] and not q['read']['ob'] and
            not any(q['action_body'][k] for k in ('unobserved','outside','obstacle','hard'))
            and dist(q['start_pose'][:2],q['end_pose'][:2])<1e-10,'read key and issued geometry')
    return d,z,routes
def map_panel(p,d,z,v,x):
    f=d['frames'][str(v)];src=RAW/'frames'/f'{v:04}'/'ht.cdr'
    require(digest(src)==f['cdr']['ht'],'s4 source')
    _,scores,val=grid(src.read_bytes(),f['ns'],f['anchor'])
    k=44;w,h=24,9;west=-89;south=1;y=314
    xb=((west-.5)*S,(west+w-.5)*S);yb=((south-.5)*S,(south+h-.5)*S)
    xy,box,scale=equal_xy_transform(xb,yb,x,y,w*k,h*k);l,u,r,b=box
    idx=lambda i,j:(120+f['anchor'][0]-i,120+f['anchor'][1]-j)
    sources=[]
    for i in range(west,west+w):
        for j in range(south,south+h):
            ii,jj=idx(i,j);valid=bool(val[ii,jj]);q=float(scores[4,ii,jj]) if valid else None
            x0=x+(i-west)*k;y0=y+(south+h-1-j)*k
            p.d.rectangle((x0,y0,x0+k-1,y0+k-1),fill=color(q) if valid else '#EDF0F3',outline='#B9D5D6',width=1)
            sources.append([i,j,q])
    p.d.rectangle(box,outline=FR,width=2)
    for xx in range(-88,-65,4):
        cx=xy(xx*S,.2)[0];p.d.line((cx,b,cx,b+8),fill=FR,width=2)
        tx(p,cx,b+31,f'{xx*S:.2f}'.replace('-','−'),21,MUTED,a='mm')
    for yy in [1,5,9]:
        cy=xy(0,yy*S)[1];p.rule(l-6,cy,l,FR,2);tx(p,l-12,cy,f'{yy*S:.2f}',21,MUTED,a='rm')
    tx(p,l-10,u-24,'Y / m',21,MUTED,'Medium','rm');tx(p,r,u-24,'X / m',21,MUTED,'Medium','rm')
    sub=[(j,q) for j,q in enumerate(z) if q['issued']==v]
    tx(p,l+10,u-34,f'v{v}   ·   '+('3 个读格' if v==104 else '1 个读格'),26,BLUE,'Bold')
    tx(p,l+687,u-34,'原坐标   /   s4 向西',23,TEAL,'Medium','mm')
    # All four gate centres share a single y. Arrows span the vacant interval
    # between front and reference-square groups, not a trajectory or a length bar.
    cy=xy(0,.20)[1];mid=(l+r)/2
    p.arrow((mid+130,cy),(mid-130,cy),'white',6,21)
    tx(p,mid,cy-47,'向西读取',23,'white','Bold','mm')
    points=[]
    for j,q in sub:
        i0,j0=q['key'][:2];ii,jj=idx(i0,j0)
        require(float(scores[4,ii,jj])==q['scores'][0] and q['native_ijk'][0]==[ii,jj,4],'native s4')
        for (cx,cy1),front in [(q['world_m'],True),(q['centre_m'],False)]:
            a,b1=xy(cx,cy1);points.append((cx,cy1))
            p.d.rectangle((a-k/2+1,b1-k/2+1,a+k/2-1,b1+k/2-1),fill=YELLOW if front else '#ECF7FF',outline=DARK,width=3)
            tx(p,a,b1-1,'ABCD'[j],24,DARK,'Bold','mm')
    fit=check_xy_fit(points,xb,yb,box,xy,k/2)
    return dict(version=v,source=f['cdr']['ht'],layer='s4',bounds_m=[xb,yb],box_px=box,fit=fit,values=sources)
def plot(p,z):
    section(p,878,'02   同一世界读格，按坐标相位重映通道','分数越过 0.65 才改变原地转动判定   ·   每个点均标出原始读值')
    xx0=175;dx=554;bottom=1330;y=lambda s:bottom-(s-.50)*1140
    for j in range(4):
        x=xx0+dx*j
        if j%2==0:p.d.rectangle((x,942,x+dx-1,bottom),fill=BG)
    for score in [.50,.55,.60,.65,.70,.75,.80]:
        v=y(score);c=RED if score==.65 else MUTED
        p.rule(xx0,v,xx0+4*dx,RED if score==.65 else MIST,3 if score==.65 else 1)
        tx(p,xx0-17,v,f'{score:.2f}',23,c,'Bold' if score==.65 else 'Medium','rm')
    for j in range(1,4):p.d.line((xx0+j*dx,930,xx0+j*dx,1398),fill='#C4D3D7',width=2)
    rows=[];dots=[]
    for j,q in enumerate(z):
        m=xx0+dx*j+dx/2
        tx(p,m,946,f"{'ABCD'[j]}    v{q['issued']}  第 {q['step']} 步    {q['turn_deg']:+.3f}°",24,DARK,'Bold','mm')
        for i,val in enumerate(q['scores']):
            x=m+(i-1.5)*132;v=y(val);ok=val>=q['original_threshold'];c=TEAL if ok else RED
            p.d.line((x,y(.65),x,v),fill='#7CACA6' if ok else '#DCA7AF',width=4)
            p.dot((x,v),11,c,'white',2);dots.append((x,v,c))
            tx(p,x,v+(-28 if ok else 26),f'{val:.6f}',21,c,'Bold','mm')
            tx(p,x,1362,f'{90*i}°',22,DARK,'Medium','mm')
            tx(p,x,1401,f"s{q['native_ijk'][i][2]}",20,MUTED,'Medium','mm')
            rows.append(dict(letter='ABCD'[j],v=q['issued'],step=q['step'],key=q['key'],phase=90*i,score=val,
                pixel=[x,v],native=q['native_ijk'][i],passed=ok,colour=c))
        tx(p,m,1456,f"X = {q['world_m'][0]:.2f} m".replace('-','−'),23,BLUE,'Bold','mm')
    for x,v,c in dots:require(p.im.getpixel((int(x),int(v)))==ImageColor.getrgb(c),'dot colour')
    require(len(rows)==16 and sum(not r['passed'] for r in rows)==6,'per-phase failures')
    return rows
def build():
    d,z,routes=read_data();p=Sheet(*SIZE)
    tx(p,L,63,'四个转动读格改变判定，集中在相邻两帧的 12 cm 内',46,DARK,'Bold')
    tx(p,R,64,'第三份实录   /   仅回放，无执行',26,TEAL,'Bold','rm')
    tx(p,L,132,'756 帧中有 4 条原计划获批。固定原路线和物理方向，只改变输入的坐标表示。按路线去重后，38 个转动读键中有 4 个跨阈值，260 个平移读键的判定均未变化。',25,MUTED)
    p.rule(L,179,R)
    section(p,226,'01   原始西向分数与四个前缘读格','同一世界窗口   ·   黄色为前缘，浅色为对应车心参考格   ·   每格 4 cm')
    maps=[map_panel(p,d,z,v,x) for v,x in [(104,150),(105,1340)]]
    tx(p,L,795,'四个格心都在 Y = 0.20 m，前缘比车心参考格向西偏 0.48 m。参考格取自计划动作，连续车心可偏离格心。',23,INK)
    tx(p,1811,795,'原始 s4',22,MUTED,'Medium');tx(p,1959,795,'0',21,MUTED,'Medium','rm')
    for i in range(371):p.d.line((1972+i,784,1972+i,805),fill=color(i/370))
    tx(p,2358,795,'1',21,MUTED,'Medium')
    p.rule(L,831,R);rows=plot(p,z);p.rule(L,1501,R)
    section(p,1554,'03   下一帧的实际规划使用了新位姿','左侧只重读固定旧路，右侧为原始导航回执')
    tx(p,L,1623,'原坐标下重读旧路线',25,BLUE,'Bold');tx(p,1320,1623,'同帧新实姿的规划结果',25,BLUE,'Bold')
    for i,(source,n,old,gap,result) in enumerate([(104,105,'79 个方向门均过，原车身扫体内 3 格缺测。',6.32,'另签一条路线。'),
            (105,106,'75 个方向门均过，原车身扫体无缺测。',6.20,'另签一条路线。')]):
        r=routes[source];view=r['views'][1];require(abs(view['start_to_observed_xy_m']*100-gap)<.005,'pose distance')
        y=1682+i*56
        tx(p,L,y,f'v{source} → v{n}    {old}',24,INK)
        tx(p,1320,y,f'v{n}    当前实姿比旧起点偏移 {gap:.2f} cm，{result}',24,INK)
    p.rule(L,1792,R)
    tx(p,L,1846,'原地转动门槛为 0.65，平移为 0.50。按未舍入值判定，绿色通过，红色未过。90° 下四格均未过，270° 下 B、C 未过，180° 下四格都通过。',23,INK,'Medium')
    tx(p,L,1902,'0°、90°、180°、270° 是同一张输入、读格和方向共同旋转的四种坐标选择。实际车头没有因此转动。四格有实测支撑，当前均无新测量。',23,MUTED)
    tx(p,L,1957,'来源  ·  九月 16_35_48 的 HT、原路径、动作与归档模型输出。四路内合计 298 键，跨路线去重为 218 键。两帧共用相邻地面，不能据此判定物理安全。',23,MUTED)
    p.save(NAME)
    put(OUT/(NAME+'_layout.json'),dict(dimensions=SIZE,figure=digest(OUT/(NAME+'.png')),summary=digest(OUT/(NAME+'.json')),
        maps=maps,labels_checked=len(p.labels),plotted_scores=rows))
if __name__=='__main__':build()
