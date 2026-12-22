"""Verify the registered offline cohort, real increments and original CDR scalar histories."""
import os
for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'): os.environ[k]='1'
from pathlib import Path
from collections import Counter,defaultdict
from hashlib import sha256
from itertools import product
from zipfile import ZipFile
import math as m, struct, json,gzip,sys
HERE=Path(__file__).resolve().parent
WS=HERE.parents[2]
P=WS/'evidence/perception/heading_sensitivity_v1'
D=WS/'evidence/garage/heading_geometry_01'
NAMES={'detour':'indoor_door_detour02','probe':'indoor_door_probe01'}
FOLD={n:WS/'evidence/sim'/p for n,p in NAMES.items()}
OFF=((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))
H=.04
R=.4825
F=-.005843221999999981
def need(x,y):
    if not x: raise ValueError(y)
def read(p):return json.loads(p.read_bytes())
def lines(p):return list(map(json.loads,p.open()))
def save(p,obj):
    raw=(json.dumps(obj,ensure_ascii=False,separators=(',',':'),allow_nan=False,sort_keys=True)+'\n').encode()
    if p.exists():need(p.read_bytes()==raw,('different existing output',p))
    else:
        with p.open('xb') as f:f.write(raw)
    print(p.name,len(raw),sha256(raw).hexdigest(),flush=True)
def digest(p):
    h=sha256()
    with p.open('rb') as stream:
        while x:=stream.read(1<<20):h.update(x)
    return h.hexdigest()
def lock():
    file=D/'INPUTS.sha256'
    need(digest(file)=='80bfa3c433edeb804c03665358138feb38ba6508f0cab9c1d52472f4e1a52010','unregistered set')
    out={}
    for line in file.read_text().splitlines():
        sig,rel=line.split('  ')
        f=WS/rel
        if f==P/'v903/execution.json' and digest(f)!=sig:
            # Concurrent documentation-only rename in a supplemental (unused) ledger.
            data=f.read_bytes()
            need(sha256(data).hexdigest()=='7c7fb461b5df3bfb9d03ff19bb0f3c5021af23d76a608f6f17197cf048e1af39' and
                 data.count(b'"minimum_margin"')==36 and
                 sha256(data.replace(b'"minimum_margin"',b'"recheck_pass"')).hexdigest()==sig,'different content')
        else:need(digest(f)==sig,f)
        out[f.name]=f
    return out
def pos(a):return [a[k] for k in ('x','y','yaw')]
def checktrace(n):
    base=FOLD[n]
    tr=lines(base/'trajectory.jsonl')
    sw=read(base/'sweep.json')
    hist=read(base/'history.json')
    for f in ['trajectory.jsonl','receipts.jsonl','rejection_cdr.json','rejection_cdr.zip']:
        need(digest(base/f)==hist['sha256'][f],(n,f))
    need(sw['trajectory_sha256']==hist['sha256']['trajectory.jsonl'] and sw['poses']==len(tr) and sw['mesh_sha256']=='0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b','sweep binding')
    need([r['result'] for r in lines(base/'receipts.jsonl')]==[b['source_status'] for b in tr[1:]],'different receipt')
    skips=[];maxerr=maxyaw=motionerr=0.
    for v,b in enumerate(tr,1):
        x,y,z,a=[b[k] for k in ('x','y','z','yaw')]
        need(all(m.isfinite(t) for t in (x,y,z,a,*b['odom_xyyaw'])) and abs(z-F)<1e-12 and b['stamp_ns']==v*10**8,'height/stamp')
        maxerr=max(maxerr,m.dist([x,y],b['odom_xyyaw'][:2]))
        maxyaw=max(maxyaw,abs(m.remainder(a-b['odom_xyyaw'][2],m.tau)))
        if v==1:continue
        d,w=b['signed_m'],b['turn_rad']
        s=b['source_status']
        need(s['version']==b['source_version']==v-1 and (v-1)*10**8==s['stamp_ns']==s['map_ns']==s['plan_ns']==b['source_plan_ns']==b['nav_ack_ns'],'control binding')
        need(not(d and w) and abs(d)<.100001 and abs(w)<m.pi/20+1e-6,'movement')
        if d or w:
            name='F' if d>0 else 'R' if d<0 else '+' if w>0 else '-'
            need(s['ok'] and s['word'],'missing authorized word')
            if s['word'][0]!=name:
                skips.append(dict(source=v-1,code=s['word'][:3],actual=name,measured=s['measured_pose'],
                                  ingress=s['ingress'],grid_root=s['grid_root'],revalidated=s['revalidated']))
        u,t,h=pos(tr[v-2])
        motionerr=max(motionerr,m.hypot(x-u-d*m.cos(h),y-t-d*m.sin(h)),abs(m.remainder(a-h-w,m.tau)))
    need(max(maxyaw,maxerr,motionerr)<1e-10,'entity drift')
    return tr,dict(steps=len(tr)-1,entity_odom_xy_max_m=maxerr,entity_odom_yaw_max_rad=maxyaw,increment_residual_max_m_or_rad=motionerr,
                   leading_symbol_mismatch=skips,original_sweep=sw,zip_sha256=hist['sha256']['rejection_cdr.zip'])
def reason(q):
    threshold=q['key'][3]/100
    if q['score'] is not None and q['score']<threshold:return 'current'
    if q['low'] is not None and q['low']<threshold:return 'history_only'
    return 'neither'
def cohort():
    meta=read(P/'verified/summary.json')
    inv=read(P/'inventory.json')
    summary={(r['arm'],r['v']):r for r in lines(P/'verified/intervals.jsonl')}
    counts=defaultdict(Counter);selected={n:{} for n in NAMES};uid={};rep={};trans=Counter()
    allr={}
    for n,g in meta.items():
        path=P/'verified'/(n+'.jsonl.gz')
        need(digest(path)==g['sha256'],'raw reads')
        with gzip.open(path) as f:rows=list(map(json.loads,f))
        need(Counter(r['kind'] for r in rows)=={k:v for k,v in inv[n]['intervals'].items() if k in ('off_F','off_R','turn')},'cohort')
        for r in rows:
            v=r['v'];s=summary[n,v];allr[n,v]=r
            need(r['names']==['anchor','A','B','L','U','D'] and r['arm']==n and r['kind']==s['kind'] and r['ns']==10**8*v,'cohort metadata')
            trans[s['state']['A']+'->'+s['state']['B']]+=1
            ca,cb=({j[i] for j in r['table']} for i in [1,2])
            need(all(r['reads'][i]['native_gate']=='ok' for i in ca),'A gate')
            reasons={reason(r['reads'][i]) for i in cb}-{'neither'}
            need(bool(reasons)==(s['state']['B']=='veto'),'B low vs summary')
            key=(r['ns'],r['ht_sha256'],tuple(r['pose']),tuple(r['end']))
            counts[n]['total']+=1
            id0=uid.setdefault(key,[n,v])
            if reasons:
                need(s['state']['A']=='scored' and not r['body_unsupported'],'A not scored')
                rep[key]=id0
                counts[n]['veto']+=1;counts[n][r['kind']]+=1
                counts[n]['+'.join(sorted(reasons))]+=1
                selected[n][v]=dict(id=id0,reason=sorted(reasons))
    need(len(summary)==len(allr)==1489 and sum(map(len,selected.values()))==89 and len(rep)==63,'denominator')
    return allr,selected,dict(by_arm=counts,transitions=trans,raw=len(summary),collapsed=len(uid),selected=89,selected_collapsed=len(rep))
def cells(z):return range(m.ceil(z/H-.5-1e-10),m.floor(z/H+.5+1e-10)+1)
def at(p,d,w,t):
    x,y,h=p
    return x+d*t*m.cos(h),y+d*t*m.sin(h),h+t*w
def cuts(p,d,w):
    x,y,h=p
    tests={0.,1.}
    if d:
        for start,axis in [(x,m.cos(h)),(y,m.sin(h))]:
            if abs(axis)<1e-12:continue
            for z in (start,start+R*axis):
                for i in range(m.floor(z/H)-4,m.floor(z/H)+5):
                    tests.add(((i+.5)*H-z)/(axis*d))
    else:
        for k in range(-18,19):tests.add((k*m.pi/8-h)/w)
        for i,c in enumerate((x,y)):
            for j in range(m.floor(c/H)-14,m.floor(c/H)+15):
                val=((j+.5)*H-c)/R
                if abs(val)>1:continue
                alpha=m.asin(val) if i else m.acos(val)
                for a in (alpha,m.pi-alpha if i else -alpha):
                    tests.add(m.remainder(a-h,m.tau)/w)
    return sorted(t for t in tests if 0<=t<=1)
def midpoint(p,d,w,t):
    x,y,h=at(p,d,w,t);h=m.remainder(h,m.tau)
    k=m.floor(h*4/m.pi+.5)%8
    a,b=OFF[k]
    fx,fy=x+R*m.cos(h),y+R*m.sin(h)
    for i,j,c,e in product(cells(x),cells(y),cells(fx),cells(fy)):
        yield (i+a,j+b,k),(c,e,k)
def invert(q,mode):
    i,j,k=q[:3];h=k*m.pi/4
    if mode=='grid':return [(i-OFF[k][0])*H,(j-OFF[k][1])*H,h]
    return [i*H-R*m.cos(h),j*H-R*m.sin(h),h]
def link(r):
    d,w=r['cmd'];p=r['pose']
    table=defaultdict(list);times=cuts(p,d,w)
    for t in times:
        for pair in midpoint(p,d,w,t):table[pair].append((t,t))
    for l,u in zip(times,times[1:]):
        if u-l<1e-12:continue
        for pair in midpoint(p,d,w,(l+u)/2):table[pair].append((l,u))
    def key(i):return tuple(r['reads'][i]['key'][:3])
    ref={(key(row[1]),key(row[2])) for row in r['table']}
    need(set(table)==ref,('analytic partitions',r['arm'],r['v'],set(table)^ref))
    pairs=[]
    for (a,b),segments in sorted(table.items()):
        l,u=max(segments,key=lambda v:v[1]-v[0]);t=(l+u)/2
        x,y,h=at(p,d,w,t);nose=[x+R*m.cos(h),y+R*m.sin(h)]
        def relative(q):
            z=[q[0]*H,q[1]*H]
            dx=z[0]-x;dy=z[1]-y
            return dict(key=q,xy=z,body_frame=[dx*m.cos(h)+dy*m.sin(h),-dx*m.sin(h)+dy*m.cos(h)],
                        to_nominal_front_m=m.dist(z,nose),grid_centre_shift_m=m.dist(invert(q,'grid')[:2],[x,y]),
                        metric_centre_shift_m=m.dist(invert(q,'metric')[:2],[x,y]))
        pairs.append(dict(A=relative(a),B=relative(b),witness_fraction=t,
                        occupied_fraction=sum(v-u for u,v in segments),t_closure=[min(u for u,v in segments),max(v for u,v in segments)],
                        witness_xyyaw=[x,y,h],nominal_xy=nose,bin_error_deg=m.degrees(m.remainder(a[2]*m.pi/4-h,m.tau))))
    return pairs
class CDR:
    def __init__(self,raw,v):
        need(raw[:4]==b'\0\1\0\0','encoding')
        self.raw=raw;self.offset=4
        need(self.u()*10**9+self.u()==v*10**8 and self.text()=='map','frame')
    def take(self,fmt,alignment=4):
        p=4+((self.offset-4+alignment-1)//alignment)*alignment
        self.offset=p+struct.calcsize('<'+fmt)
        return struct.unpack_from('<'+fmt,self.raw,p)
    def u(self):return self.take('I')[0]
    def text(self):
        n=self.u();p=self.offset;self.offset+=n
        need(self.raw[p+n-1]==0,'unterminated')
        return self.raw[p:p+n-1].decode()
    def grid(self):
        dx,l,w,x,y,z,u,v,r,a=self.take('10d',8)
        need(dx==H and l==w==9.64 and (u,v,r,a)==(0,0,0,1),'orientation')
        self.ij=(120+round(x/H),120+round(y/H));self.off={}
        labels=[self.text() for _ in range(self.u())]
        need(labels==['h','ph','me','v','ob','hard','fresh','expired']+['s'+str(i) for i in range(8)],labels)
        need([self.text() for _ in range(self.u())]==['h'] and self.u()==len(labels),'labels')
        for k in labels:
            need(self.u()==2 and self.text()=='column_index' and self.take('II')==(241,241**2) and self.text()=='row_index' and self.take('4I')==(241,241,0,241**2),'storage')
            self.off[k]=self.offset;self.offset+=4*241**2
        need(self.take('2H',2)==(0,0) and self.offset==len(self.raw),'circular')
        return self
    def value(self,q,key=None):
        i,j=self.ij[0]-q[0],self.ij[1]-q[1]
        if not(0<=i<241 and 0<=j<241):return None
        p=self.off[key if key else 's'+str(q[2])]+4*(j*241+i)
        val=struct.unpack_from('<f',self.raw,p)[0]
        return val if m.isfinite(val) else None
    def odom(self,a):
        need(self.text()=='base_footprint','frame')
        x,y,z,u,v,r,w=self.take('7d',8)
        need(u==v==0 and abs(r*r+w*w-1)<1e-11 and m.dist([a['x'],a['y'],a['z']],[x,y,z])<1e-9 and abs(m.remainder(2*m.atan2(r,w)-a['yaw'],m.tau))<1e-9,'pose')
def check(n,allr,selected):
    base=FOLD[n];tr,history=checktrace(n)
    context=set(range(83,99))
    if n=='detour':context.update(range(899,935))
    targets=sorted(set(selected)|context)
    keys=set();extra=set();pairs={}
    for v in selected:
        r=allr[n,v];pairs[v]=link(r)
        for obj in pairs[v]:
            for k in ['A','B']:keys.add(obj[k]['key'])
            if n=='detour' and v in [903,904]:
                extra.add((*obj['B']['key'][:2],2))
    first=read(P/'first'/(n+'.json'))['first_failure']
    need(first['source']==83 and first['word']==tr[83]['source_status']['word']=='+RRRRRR' and first['original_feedback_after_cut']['followed_sources']==list(range(83,99)),'first')
    initial={tuple(e['key'][:3]):e for e in first['failures']};need(initial.keys()<=keys,'not executed')
    archive=read(base/'rejection_cdr.json')
    need(archive['sha256']==history['zip_sha256'],'zip index')
    mins={};out=[];prefix=[];ht_reads=odom_reads=0
    with ZipFile(base/'rejection_cdr.zip') as z:
        def raw(v,label):
            obj=archive['frames'][str(v*10**8)]['/scout/'+label]
            b=z.read(obj['name']);h=sha256(b).hexdigest()
            need(h==obj['sha256'] and len(b)==obj['bytes'],'member')
            return CDR(b,v),h
        for v in range(1,max(targets)+1):
            g,h=raw(v,'ht');g.grid();ht_reads+=1
            for q in keys|extra:
                value=g.value(q)
                if value is not None and value<.65 and value<mins.get(q,[1])[0]:
                    need(g.value(q,'v')==g.value(q,'ph')==1 and g.value(q,'ob')==0,'invalid low')
                    mins[q]=[value,v,bool(g.value(q,'fresh'))]
            if v not in targets:continue
            b=tr[v];a=tr[v-1];s=b['source_status']
            od,oh=raw(v,'odom');od.odom(a);odom_reads+=1
            if v==83:
                need(first['ht_sha']==h,'first bytes')
                for q,e in sorted(initial.items()):
                    need(g.value(q)==e['score'] and mins[q][0]==e['low'],'v83 history')
                    prefix.append(dict(key=q,current=g.value(q),low=mins[q]))
            if v in context:
                seed=tr[83 if v<99 else 899]['source_status']['word']
                need(seed.endswith(s['word']) and s['revalidated']==(v not in [83,899]),'word drift')
            rec=dict(arm=n,v=v,source_ns=v*10**8,feedback_ns=(v+1)*10**8,ht=h,odom=oh,cloud_sha256=a['cloud_sha256'],
                start=pos(a),end=pos(b),z=a['z'],d=b['signed_m'],w=b['turn_rad'],word_initial=s['word'][0],
                first_command=('F' if b['signed_m']>0 else 'R' if b['signed_m']<0 else '+' if b['turn_rad']>0 else '-' if b['turn_rad']<0 else 'stop'),
                remaining_word=s['word'],revalidated=s['revalidated'],context=v in context,selection=selected.get(v),pairs=pairs.get(v,[]))
            if v in selected:
                r=allr[n,v]
                need(h==r['ht_sha256'] and [rec['d'],rec['w']]==r['cmd'] and m.dist(r['pose'][:2],pos(a)[:2])<1e-10 and abs(m.remainder(r['pose'][2]-a['yaw'],m.tau))<1e-9 and r['end']==b['odom_xyyaw'],'read binding')
                tab={tuple(e['key'][:3]):e for e in r['reads']}
                rec.update(dict(kind=r['kind'],body_prior_only=r['body_prior_only'],body_in_prior=r['body_in_prior'],body=r['body']))
                for pair in rec['pairs']:
                    for role in ('A','B'):
                        item=pair[role];q=item['key'];readout=tab[q]
                        need(readout['score']==g.value(q) and readout['low']==mins.get(q,[None])[0] and readout['support'] and not readout['veto'],'score or low')
                        item.update(score=g.value(q),low=mins.get(q),gate=readout['key'][3]/100,reason=reason(readout),fresh=bool(g.value(q,'fresh')))
                    if n=='detour' and v in [903,904]:
                        q=(*pair['B']['key'][:2],2)
                        need(g.value(q)==tab[q]['score'],'s2')
                        pair['B_s2']=dict(key=q,score=g.value(q),low=mins.get(q))
            out.append(rec)
    history.update(ht_raw_prefix=ht_reads,odom_raw=odom_reads,matched=list(targets),prefix=prefix)
    return history,out
def main():
    lock();allr,selected,den=cohort()
    result=dict(denominator=den,arms={},intervals=[])
    for name in NAMES:
        h,rs=check(name,allr,selected[name]);result['arms'][name]=h;result['intervals']+=rs
        print(name,len(rs),h['ht_raw_prefix'],flush=True)
    allpairs=[p for r in result['intervals'] for p in r['pairs']]
    need(len(allpairs)==326 and len({p[k]['key'] for p in allpairs for k in ['A','B']})==111,'pair denominator')
    save(D/'ledger.json',result)
if __name__=='__main__':main()
