"""Signed Indoor30 comparison. Plots only the two bound JSON extracts."""
from math import atan2, sin, cos, pi, dist, sqrt, degrees
from pathlib import Path
from collections import Counter
from PIL import Image
import json
import plot_common as R
from plot_common import need,digest,HERE
INK='#132F42';MUT='#415E6D';GRID='#D4E1E6';BLUE='#285FA8';RED='#BA4329';VIO='#7148AC'
GREEN='#007768';PAPER='#FBFDFC';AQUA='#D7F2EB';ORANGE='#A9520A';GRAY='#F0F5F7';BLACK='#152D3C'
def load():
    a=HERE/'detour_data.json';b=HERE/'detour_beams.json'
    need(digest(a)=='910765d5e916cfb0da82e0069a415278470e11c2090a71305476d2fa1f981d2d' and
        digest(b)=='f1b17825129440044fefa643319035cd9f1e14f6648de98b4c1fc4fcdb5cbeee','bound inputs')
    d,z=(json.loads(k.read_bytes()) for k in (a,b))
    need(d['old_crops']['440']==d['old_crops']['380']==d['new_crops']['380'] and
        all(d['new_frames'][q-301]['pose']==d['old_frames'][q-301]['pose'] for q in range(301,381)) and
        [r['measured_gain'] for r in d['segments']]==[404,406,7,4,None] and
        abs(d['new_frames'][737-301]['pose'][2]+pi/4)<1e-8 and
        d['new_window'][385-379]['cells']['A']['bits']==d['new_window'][385-379]['cells']['B']['bits']=='0010000',
        'anchors')
    return d,z
def base(h,title,subtitle,badge):
    R.W,R.H=2280,h;p=R.Painter();t=p.txt
    p.rect((0,0,R.W,13),GREEN)
    t(70,73,title,54,INK,True)
    t(2208,76,badge,27,GREEN,True,'rm')
    t(72,148,subtitle,30,MUT)
    return p
def save(p,name,extra):
    path=HERE/(name+'.png');p.im.save(path,compress_level=6)
    with Image.open(path) as im: im.verify()
    return dict(name=path.name,sha256=digest(path),size=p.im.size,labels=len(p.textboxes),text_bounds_and_overlap='pass',**extra)
def ticks(p,x,y,w,h,xf,yf,xt,yt):
    p.rect((x,y,x+w,y+h),'#F2F6F8')
    for n in xt:
        a=xf(n);p.line([(a,y),(a,y+h)],GRID);p.txt(a,y+h+31,str(n),23,MUT,False,'mm')
    for n in yt:
        a=yf(n);p.line([(x,a),(x+w,a)],GRID)
        p.txt(x-15,a,str(n).replace('-','−'),23,MUT,False,'rm')
    p.txt(x+w,y+h+31,'X / m',23,MUT,True,'rm');p.txt(x-8,y-12,'Y / m',22,MUT,True,'rm')
def bar(p,x,y,c,t,d=45):
    p.line([(x,y),(x+d,y)],c,9);p.txt(x+d+16,y,t,25,c,True)
def pin(p,x,y,col):
    p.dot(x,y,15,'white');p.dot(x,y,12,col);p.dot(x,y,5,'white')
def map_return(p,d):
    t=p.txt
    for x,c,str_ in [(119,BLUE,'两轮共同返程'),(514,VIO,'绕行版 · 两段临时目标'),(1040,GREEN,'绕行版 · 重接初姿'),(1518,RED,'原版停点')]:
        bar(p,x,216,c,str_)
    t(2205,216,'箭头沿实际平移方向',24,MUT,True,'rm')
    u=181.;ox=207;oy=346
    X=lambda x:ox+u*x
    Y=lambda y:oy-u*y
    xa,ya,w,h=118,268,2084,490
    ticks(p,xa,ya,w,h,X,Y,range(11),(0,-1,-2))
    # Shade just the intersecting part of the fixed disk, keeping all map axes metric.
    for py in range(ya+1,ya+h):
        right=X(sqrt(3**2-((py-oy)/u)**2))
        p.line([(xa+1,py),(right,py)],'#E6EFF8',1)
        if py%17<9:p.line([(right-1,py),(right+1,py)],'#7E9ABB',1)
    for x in [0,1,2]:
        p.line([(X(x),ya),(X(x),ya+h)],'#D4E0F0',2)
    for y in [0,-1,-2]:
        p.line([(xa,Y(y)),(X(sqrt(9-y*y)),Y(y))],'#D4E0F0',2)
    t(151,692,'3 m 固定先验区（局部）',23,'#506E91',True)
    def pt(v):
        x,y=d['new_frames'][v-301]['pose'][:2];return X(x),Y(y)
    for a,b,c in ((301,380,BLUE),(380,410,VIO),(410,482,VIO),(482,744,GREEN)):
        line=[pt(i) for i in range(a,b+1)]
        need(all(xa<x<xa+w and ya<y<ya+h for x,y in line),'return bounds')
        p.line(line,'white',18);p.line(line,c,11)
    for v,c in [(311,BLUE),(332,BLUE),(391,VIO),(444,VIO),(531,GREEN),(600,GREEN),(673,GREEN),(725,GREEN)]:
        x,y=pt(v);a,b=pt(v+1)
        need(dist((x,y),(a,b))>2,'moving marker')
        p.glyph(x,y,atan2(y-b,a-x),17,c,5,28)
    for v,col,dx,dy,m,anchor in [(744,GREEN,73,-17,'v744  回到初姿','lm'),
            (482,GREEN,-78,-89,'v482  枢纽二 · 重接整路','rm'),(410,VIO,20,-161,'v410  枢纽一','mm'),
            (380,RED,-40,100,'v380  原版停在此处','rm'),(301,BLUE,-43,-171,'v301  开始返航','rm')]:
        x,y=pt(v);p.line([(x,y),(x+dx,y+dy)],col,3);pin(p,x,y,col)
        p.flag(x+dx,y+dy,m,col,27,anchor)
    # Five actual world cell centres, never path centres or interpolated returns.
    for name,tint in zip('ABKDE',[RED,RED,ORANGE,BLUE,BLUE]):
        i,j=d['restored'][name]['xy'];x,y=X(i*.04),Y(j*.04)
        p.rect((x-4,y-4,x+4,y+4),tint,'white',1)
    x,y=X(3.84),Y(.04);p.line([(x+5,y),(x+81,y-17)],MUT,2)
    p.flag(x+82,y-17,'下图 5 个读格的位置',MUT,23,'lm')
    t(1020,657,'返航共 10.903 m，其中倒行 8.700 m',28,GREEN,True,'mm')
    t(1020,705,'v737 车心已到原点，车头仍为 −45°',24,MUT,False,'mm')
    return dict(px_per_m_xy=[u,u],bounds=[xa,ya,xa+w,ya+h],first_actual_point=301,last_actual_point=747,
        trajectory_drawn_through=744,unmoved_readbacks=[745,746,747],map_origin_pixel=[ox,oy])
def stages(p):
    y=834
    notes=[
        (69,RED,'v380  同一张图，首个命令不同','原版空路、零动作，连续拒发 61 拍。','绕行版签发 15 姿态，先前进 6 cm。','v381 实姿、里程和观测首次不同。'),
        (817,VIO,'v380–481  两个实测未驶的枢纽','先走 0.974 m 至枢纽一，新增 406 格。','再倒行 0.960 m 至枢纽二，新增 7 格。','两次新选，100 次沿用原中间段。'),
        (1550,GREEN,'v482  重获通往初姿的完整路线','196 姿态，实走 7.118 m 到 v744。','v745、746 两次静止回读后确认到位。','v747 再次静止，有地图，无新计划。')]
    for x,c,s,a,b,g in notes:
        p.rect((x,y,x+659,y+206),GRAY);p.rect((x,y,x+7,y+206),c)
        p.txt(x+27,y+34,s,28,c,True)
        for j,q in enumerate((a,b,g)):p.txt(x+27,y+86+43*j,q,25,INK)
def crops(p,d):
    t=p.txt
    t(70,1097,'同一片地面在各帧的原始 HT 状态',34,INK,True)
    t(2204,1097,'每格 4 cm  ·  世界格 x = 91…102 向右，y = −23…3 向上  ·  K 查正北 k2',25,MUT,False,'rm')
    col={'.':'#D6DEE3','?':'#FFFFFF','M':'#F4CA8A','S':'#AED2ED','N':'#2B9A7F','X':'#C44D3D'}
    for x,s,k in [(75,'本帧窗外','.'),(342,'未实测','?'),(593,'实测但无分','M'),(902,'实测且有分','S'),(1226,'当帧直测更新','N')]:
        p.rect((x,1142,x+29,1171),col[k],'#95ACB8');t(x+42,1155,s,24,INK)
    t(2206,1155,'黑框标出固定的五个格，绿色优先显示',23,MUT,False,'rm')
    info=[(379,'两轮 v379','A、B、K 在窗外',MUT),(380,'两轮 v380','A、B 缺支撑',RED),(440,'原版 v440','停点缺口仍在',RED),
          (383,'绕行 v383','K 先恢复分值',VIO),(407,'绕行 v407','A、B 同时新测',GREEN),(445,'绕行 v445','C、D 同时新测',GREEN),
          (482,'绕行 v482','才重发完整路线',GREEN)]
    pix=15;top=1264
    for i,(v,head,cap,c) in enumerate(info):
        mid=210+309*i;left=mid-6*pix
        t(mid,1219,head,26,c,True,'mm')
        a=d['old_crops' if v==440 else 'new_crops'][str(v)]
        need(len(a)==27 and all(len(r)==12 for r in a),'region size')
        for y,row in enumerate(a):
            for x,code in enumerate(row):
                xx,yy=left+x*pix,top+y*pix
                p.rect((xx,yy,xx+pix-1,yy+pix-1),col[code],'#E1E7EC')
                if code=='.':p.line([(xx,yy+pix-2),(xx+pix-2,yy)],'#BFCDD6',1)
        p.d.rectangle((left,top,left+pix*12,top+pix*27),outline='#849DA9',width=2)
        for label,cell in d['restored'].items():
            x,y=cell['xy'];px=left+(x-91)*pix;py=top+(3-y)*pix;cy=py+pix/2
            p.d.rectangle((px,py,px+pix,py+pix),outline=BLACK,width=3)
            yy=cy+{'A':10,'B':-10}.get(label,0)
            p.line([(px-1,cy),(left-8,yy)],BLACK,2)
            t(left-13,yy,{'D':'C','E':'D'}.get(label,label),20,BLACK,True,'rm')
        t(mid,1715,cap,24,c,True,'mm')
    p.line([(68,1761),(2212,1761)],GRID,3)
    t(70,1803,'v454 离线首次查到整路，v471 首次有全直测路线。直到 v482，在线规划才再次查询并签发回家整路。',26,INK,True)
    t(70,1856,'绕行版 446 个返航控制间隔，实际首步扫体和方向门使用纯先验均为 0。剩余计划中分别有 80、88 页涉及先验。',25,MUT)
    t(70,1907,'来源为两次独立定高闭环仿真的原始路径、同戳地图、执行回执和实体回读。仅比较本次任务，不推断实车安全或普遍优势。',24,MUT)
def main_chart(d):
    p=base(1955,'原版在转角停下，绕行版经两个临时目标回到初姿',
        '探索 30 秒后返航，同一初姿目标。两轮输入一致至 v380，绘线只连接各轮实际回读的车心。','INDOOR  /  闭环仿真    01')
    scale=map_return(p,d);stages(p);crops(p,d)
    return save(p,'detour',dict(map=scale,crop_px_per_cell_xy=[15,15],crop_world_xy=[[91,102],[-23,3]],pages=[379,380,440,383,407,445,482]))
def companion(d,z,c):
    p=base(1880,'两对格子先后补齐，整路何时接通？',
        '绕行版 v380–482 逐帧核对。上半页看地图与真实决策，下半页核对第一段 30 拍的事前预测。','INDOOR  /  闭环与离线复核    02')
    t=p.txt; rows=c['rows'];xs=472;u=16.5
    X=lambda v:xs+(v-380)*u
    t(74,222,'01   原图、离线可行性与实际签发',35,INK,True)
    t(2205,222,'每列 0.1 秒  ·  绿色表示条件满足，深绿点表示该行所列格在同一帧有新测',24,MUT,False,'rm')
    y0=345
    for v in (380,390,400,410,420,430,440,450,460,470,482):
        t(X(v),286,'v'+str(v),23,MUT,True,'mm')
        p.line([(X(v),310),(X(v),772)],GRID,2)
    bands=[('K  正北方向分','K',383,'v383  有分，未新测'),
           ('A、B  当前实测','AB_both',407,'v407  第一对齐全'),
           ('C、D  当前实测','CD_both',445,'v445  第二对齐全'),
           ('离线整路  ·  允许先验','current_connected',454,'v454  连通'),
           ('离线整路  ·  全直测','current_direct',471,'v471  连通')]
    for i,(head,key,first,m) in enumerate(bands):
        y=y0+i*66;t(76,y,head,27,INK,True)
        for q in rows:
            v=int(q['v']);on=q[key] in ('1','ok')
            need(on==(v>=first),'activation')
            x=X(v)
            p.rect((x-u/2,y-22,x+u/2-.1,y+22),[('#DFEAEE','#AFE1D4'),('#E6E8F3','#B8E2D7')][i>=3][on])
            if i<3 and all(q[g+'_fresh']=='1' for g in (('K',),('A','B'),('C','D'))[i]):
                p.dot(x,y+15,4,GREEN)
        x=X(first)-u/2
        p.rect((x,y-23,x+5,y+23),GREEN)
        t(x+14,y-2,m,23,GREEN,True)
    y=677
    t(76,y,'在线实际签发',27,INK,True)
    for v,stop,col,name in [(380,410,BLUE,'v380  枢纽一'),(410,482,VIO,'v410  枢纽二')]:
        x=X(v)-u/2;end=X(stop)-u/2
        p.rect((x,y-23,end-2,y+23),col);t(x+18,y-2,name,24,'white',True)
    p.rect((X(482)-u/2,y-25,X(482)+u/2,y+25),GREEN)
    t(X(482)-25,y-2,'至 v481 仍为中间段',24,'white',True,'rm')
    t(76,752,'整路查询',27,INK,True)
    for v,col,name,anchor in ((380,RED,'未找到整路','lm'),(410,RED,'未找到整路','lm'),(482,GREEN,'重查并实签整路','rm')):
        x=X(v);p.dot(x,752,10,col);t(x+(-23 if anchor=='rm' else 23),752,'v'+str(v)+'  '+name,25,col,True,anchor)
    p.rect((70,810,2210,973),GRAY);p.rect((70,810,77,973),VIO)
    t(97,843,'v445–453  两对均已实测，连续 9 张图仍不通。',27,INK,True)
    t(97,895,'v454–481  已有整路的 28 拍都在重验第二段，整路查询为 0 次。此间没有查路失败记录。',27,VIO,True)
    t(97,944,'离线逐图从当拍实姿和固定 v380 旧起点分别核验，首次接通时刻一致。v482 实签整路仍有 8 个方向键借用先验，实发首步未借用。',23,MUT)
    t(73,1035,'02   先冻结动作与地面高度，再核对实际新测',34,INK,True)
    t(2204,1035,'第一段 30 拍控制与实姿完全吻合  ·  两个 4 cm 格均在原地转向时收到新束',24,MUT,False,'rm')
    t(77,1102,'世界格与实测条件',26,INK,True)
    t(77,1154,'A  (94, −19)     B  (94, −18)',25,INK)
    t(77,1203,'K  (94, −12)     k2 ≥ 0.65',25,INK)
    t(77,1252,'C  (95, −2)       D  (96, 1)',25,INK)
    t(77,1310,'K 在 v383 恢复至 0.999862，',24,GREEN,True)
    t(77,1354,'到 v444 才再次直测。',24,GREEN,True)
    t(77,1401,'C、D 未计入下方预报样本。',23,MUT)
    # Columns are full real source versions, including the 28 zero counts.
    cols=[v for v in range(381,411)];xt=lambda v:871+(v-381)*44
    for v in cols:
        x=xt(v)
        if v in (381,385,390,395,400,405,410):
            t(x,1105,'v'+str(v),21,MUT,True,'mm')
        if v in (407,408):p.rect((x-21,1137,x+21,1432),'#D6EFE6')
    lookup={(r['v'],tuple(r['cell'])):r for r in z['rows']}
    for i,k in enumerate(('A','B')):
        for j,(code,title,hue) in enumerate((('predicted','预计束数',BLUE),('reconstructed','重建束数',GREEN),('ht_fresh','原图新测',VIO))):
            y=1160+i*159+j*44
            t(815,y,k+'  '+title,23,hue,True,'rm')
            for v in cols:
                x=xt(v);item=lookup[v,tuple(c['positions'][k])][code]
                count=int(item) if j==2 else len(item)
                p.rect((x-19,y-18,x+19,y+18),hue if count else '#EFF3F5')
                t(x,y-1,('有' if j==2 else str(count)) if count else ('·' if j==2 else '0'),20,
                    'white' if count else '#657D89',bool(count),'mm')
    t(869,1460,'v407  A / B 为 6 / 3 束，v408 为 3 / 6 束。其余 28 拍两格均为零。',24,GREEN,True)
    p.line([(69,1503),(2209,1503)],GRID,3)
    t(75,1551,'预报核对',27,BLUE,True);t(291,1551,'14 格 × 30 拍，共 420 次。22 次有落束，共 82 束，398 次为空。束号列表和当拍新测标志分别逐项吻合。',25,INK)
    t(75,1609,'来源边界',27,BLUE,True);t(291,1609,'归档仅保留扫描摘要。束号取自原生重建，v380–410 的 31 帧点数与 SHA-256 均吻合。原始 HT 另行读格核对。',25,INK)
    p.rect((70,1664,2210,1831),'#FCF1E6');t(100,1704,'旧 v380 固定图的独立逻辑诊断',27,ORANGE,True)
    t(100,1756,'保持其余检查，最少要省略两个支撑条件才有连接，恰好两种组合为 A+B 或 C+D。原路还受 K 缺分限制，但其他接法未必需要 K。',24,INK)
    t(100,1805,'这项诊断只适用于原 16 向离散图。没有删改实际门槛，不能把省略条件当作新观测、实际路线或物理通行证明。',24,MUT)
    return save(p,'detour_detail',dict(frame_limits=[380,482],interval_s=.1,version_unit_px=u,forecast_columns=[381,410],
        first_connection=454,first_strict=471,issued=482,marker='dark green dot = fresh for each named cell'))
if __name__=='__main__':
    d,z=load()
    source=HERE/'detour_connect.json'
    need(digest(source)=='ad82e71e6a79f714314d7a18a17e0e5951436de2f0ce94462dea9fc8153ec026','certificate join')
    c=json.loads(source.read_bytes())
    checks=[main_chart(d),companion(d,z,c)]
    (HERE/'detour_check.json').write_text(json.dumps(dict(figures=checks,source_data_sha256={p.name:digest(p) for p in
        (HERE/'detour_data.json',HERE/'detour_beams.json',source)}),indent=2)+'\n')
    print(checks)
