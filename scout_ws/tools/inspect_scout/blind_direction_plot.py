"""Chinese overview of independently joined directions against base + wheel geometry."""
import json,sys
from draw import Page,INK,ACCENT,TRACK,MUTED,OUT,require,font
from blind_direction_run import collect,NAME
from door_run import digest
W,H=2570,1865
RUST='#A43D2B';PURPLE='#6B4397';GOLD='#96501B';PALE='#E8F1F2';LINE='#C9D8DD'
def render(data):
    z=json.loads(json.dumps(data));p=Page(W,H);d=p.d
    def t(x,y,s,size=26,col=INK,b=False,anchor='lm',maxw=None):
        s=str(s);f=font(size,'Bold' if b else 'Regular')
        a=d.textbbox((x,y),s,font=f,anchor=anchor)
        require(a[0]>=0 and a[1]>0 and a[2]<W and a[3]<H and (not maxw or a[2]-a[0]<=maxw),f'{s} / {a}')
        p.label(x,y,s,size,col,'Bold' if b else 'Regular',anchor)
    def rule(y,x=66,x1=2504):p.rule(x,y,x1,LINE,2)
    def box(x,y,w,h,bg):d.rounded_rectangle((x,y,x+w,y+h),14,fill=bg)
    def num(n):return f'{n:,}'
    s=z['stats']['all'];u=z['stats']['all_earliest'];new=s['new_block'];no=s['new_block_supported']
    low=z['current_and_history'];ev=z['geometry_current']['new_block'];sub=z['subsets'];both=z['pairs']
    # Guard interpretive labels and the selected examples against any change in the archived cohort.
    require((s['rows'],s['blocked_at_start'],new,s['clear'],no,s['blocked_at_start_supported'])==
        (29224,4188,154,24882,0,0) and (ev['any_hard'],ev['veto_only'],ev['veto_unknown'],ev['missing'],ev['low'])==
        (154,61,93,153,1) and (s['support'],s['direct'],s['current_pass'],s['original_pass'])==
        (19569,18458,18640,18274) and (low['low'],low['missing_unpaid'],low['history'],low['history_direct'])==
        (3,926,366,362) and z['scored_new_ids']==[9261] and (u['rows'],u['new_block'],u['new_block_supported'])==
        (18976,98,0),'headline checks')
    require(sub['common']['n']==sub['common']['current_pass']==both['common_center']['both_pass']==13717 and
        both['common_pixel']['first_only']==17 and both['common_pixel']['both_pass']==13700 and
        (both['direct_scored_pixel']['first_only'],both['direct_scored_pixel']['second_only'])==(41,3),'paired labels')
    t(64,53,'创新一　/　八方向盲核　　  INDOOR  +  TUNNEL　　  两个仿真场景 · 10 个观测时刻 · 候选动作不代表实走',26,ACCENT,True)
    t(62,126,'154 条新增几何干涉的候选，全部未通过支撑检查',55,INK,True)
    t(65,206,'支撑通过后，留给方向评分识别的新增干涉为 0 条。额外拦截率的分母为零，无法估计。',34,RUST,True)
    t(66,269,'3,653 个站次 × 8 个车头方向。每向假设正驶 4 cm 或约 5.66 cm。支撑检查覆盖整车扫体、车心和前缘读点，跨帧重复保留。',28,MUTED)
    rule(315)
    t(65,362,'01　按底盘与四轮的连续几何分组',33,INK,True)
    t(1320,362,'02　支撑通过后，哪些候选又被拒绝？',33,INK,True)
    d.line((1280,347,1280,885),fill=LINE,width=2)
    t(66,422,'几何状态',25,MUTED);t(679,422,'候选数',25,MUTED,False,'rm');t(951,422,'支撑未过',25,MUTED,False,'rm');t(1210,422,'支撑通过',25,MUTED,False,'rm')
    for j,(label,key) in enumerate([('起姿已经相交','blocked_at_start'),('起姿分离，前进后相交','new_block'),('全段严格分离','clear'),('合计','rows')]):
        y=489+j*74
        if j==1:box(51,y-30,1180,60,'#F9E9E0')
        n=s[key];pass0=s[key+'_supported'] if j!=3 else s['support']
        if j==3:rule(y-38,66,1217)
        c=RUST if j==1 else INK
        t(67,y,label,29,c,j in (1,3),maxw=480)
        for x,n0 in zip((679,951,1210),(n,n-pass0,pass0)):t(x,y,num(n0),32,c,j in (1,3),'rm')
    t(66,785,'新增干涉中，Indoor 37 条、Tunnel 117 条。154 条均含当帧硬障否决格。',26,INK,maxw=1170)
    t(66,834,'61 条仅有否决格，93 条还含未知格。1 条方向分齐全，153 条缺分。',26,MUTED,maxw=1170)
    t(66,878,'同场景、同车心、同方向只取最早一次，18,976 条中新增 98 条，均未获支撑。',24,MUTED,maxw=1180)
    steps=[('只查支撑',s['support'],'18,458 条全由实测支撑，1,111 条需先验。'),
           ('再查当前方向',s['current_pass'],'减少 929 条。其中 926 条缺分且先验不能补足，3 条当前低分。'),
           ('再查历史低分',s['original_pass'],'再减少 366 条。其中 362 条全由实测支撑，4 条需先验。')]
    for j,(label,n,reason) in enumerate(steps):
        y=437+j*144
        t(1320,y,label,29,INK,True);t(2488,y,num(n)+' 条通过',33,ACCENT if j==0 else TRACK if j==1 else PURPLE,True,'rm')
        d.rectangle((1322,y+34,2488,y+54),fill='#E3ECEF')
        d.rectangle((1322,y+34,1322+1166*n/s['support'],y+54),fill=[ACCENT,TRACK,PURPLE][j])
        t(1321,y+91,reason,26,MUTED,maxw=1170)
    t(1320,878,'三步沿用同一支撑规则及 3 m 先验。后两步减少的 1,295 条均为全段分离。',24,INK,maxw=1180)
    rule(921)
    t(65,970,'03　两个沿 −X 正驶的候选，拒绝原因不同',33,INK,True)
    t(2500,970,'同一世界格、同一方向　　蓝点为本帧分数　　紫线为截至本帧的历史最低分',24,MUTED,False,'rm')
    cases=[('9261','新增左前轮干涉，支撑已拒绝',RUST,'485 / 494 格为直接支撑，5 格否决，4 格未知。',
             '两处当前读分也低，但支撑检查本身已经能排除该候选。'),
           ('4245','全段分离，历史低分单独拒绝',PURPLE,'494 / 494 格均为直接支撑，两处当前读分都过门槛。',
             '原规则保留同格同向低分，因此拒绝该候选。')]
    for n,(idx,title,col,l1,l2) in enumerate(cases):
        left=65+n*1254;wit=z['cases'][idx];r=wit['score'];readers=wit['original_reads']['readers'];a=wit['original_reads']['areas']['support']
        require(r['scene']=='indoor' and r['k']==4 and len(readers)==2 and a['n']==494 and
            (a['direct'],a['veto'],a['unknown'])==[(485,5,4),(494,0,0)][n] and
            r['support']==bool(n) and r['original_no_low']==bool(n) and not r['original'],'case annotation')
        box(left-8,1011,1196,432,'#F0F5F6')
        t(left+16,1057,'#'+idx+'　'+title,30,col,True,maxw=1150)
        t(left+16,1110,'Indoor  v%d　车心格 (%d, %d)　沿 −X 一步，读取 s4'%(r['version'],r['cx'],r['cy']),25,INK)
        t(left+16,1163,'前缘世界格',23,MUTED);t(left+891,1163,'当前分',23,TRACK,True,'rm');t(left+1152,1163,'历史最低分',23,PURPLE,True,'rm')
        x0=left+252;x1=left+676
        for xx,lab in [(x0,'0'),((x0+x1)/2,'门槛 0.50'),(x1,'1')]:t(xx,1163,lab,21,MUTED,False,'mm')
        for j,q in enumerate(readers):
            y=1222+j*61;t(left+17,y,'(%d, %d)'%tuple(q['q']),26,INK)
            d.line((x0,y,x1,y),fill='#B6C6CE',width=4)
            d.line(((x0+x1)/2,y-16,(x0+x1)/2,y+16),fill=GOLD,width=3)
            u=x0+(x1-x0)*q['score'];b=x0+(x1-x0)*q['low']
            d.line((b,y-17,b,y+17),fill=PURPLE,width=5)
            p.dot((u,y),9,TRACK,'#F0F5F6',2)
            t(left+891,y,f"{q['score']:.6f}",27,TRACK,True,'rm')
            t(left+1152,y,f"{q['low']:.6f}",27,PURPLE,True,'rm')
        t(left+16,1353,l1,26,INK,True,maxw=1155);t(left+16,1403,l2,25,MUTED,maxw=1155)
    t(65,1505,'04　均值的取法也会改变比较结果',32,INK,True)
    t(65,1562,'严格可比的 13,717 条中，当前方向分全部通过。每个方向均使用当帧原值，分数门槛为 0.50，缺分不计作低分。',27,INK)
    t(66,1623,'同一前缘格取八向均值',27,TRACK,True);t(415,1623,'13,700 条通过，17 条低于门槛。',27,INK)
    t(1315,1623,'同一车心取八处前缘分均值',27,ACCENT,True);t(1735,1623,'13,717 条均通过。',27,INK)
    t(66,1679,'严格组要求扫体和相关读格均有直接支撑，并且三种读法都有完整分数。该组没有新增干涉，不能据此对安全性排序。',26,MUTED)
    rule(1724)
    t(65,1767,'几何只合并底盘盒与四轮离地 5 mm 以上的圆柱。全段含起终姿，不合并轮地支撑、接地带、参考体或加余量体。',24,MUTED)
    t(65,1816,'来源　directional_geometry_v1 × blind_direction_geometry_01　·　原行号与八字段逐项匹配，支撑集合包含扫体、闭格车心和前缘读点。相关样本不作独立推断。',24,MUTED,maxw=2440)
    p.save(NAME)
if __name__=='__main__':
    out=collect() if '--recheck' in sys.argv else json.loads((OUT/(NAME+'.json')).read_bytes())
    render(out)
