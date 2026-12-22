"""Offline component-only evidence reader for indoor_door_sensor01, using stdlib CDR decoding."""
import json, struct, math, hashlib, zipfile
from pathlib import Path
from itertools import groupby
P=Path('/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01')
H=json.loads((P/'history.json').read_bytes())
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''): h.update(b)
    return h.hexdigest()
for k in ('rejection_cdr.zip','rejection_cdr.json','trajectory.jsonl'):
    assert digest(P/k)==H['sha256'][k]
idx=json.loads((P/'rejection_cdr.json').read_bytes())
assert idx['sha256']==H['sha256']['rejection_cdr.zip'] and idx['count']==783
T=list(map(json.loads,(P/'trajectory.jsonl').read_bytes().splitlines()))
assert len(T)==784
keys=((31,360),(45,418))
proof=T[721]['source_status']['probe_proof']
assert proof['missing_reader']==[31,360,6] and proof['predicted_first_unknown']==[[45,418]]
def grid(b):
    delta,lx,ly,x,y,z,qx,qy,qz,qw=struct.unpack_from('<10d',b,20)
    assert delta==.04 and abs(lx-241*delta)<1e-6 and lx==ly and (qx,qy,qz,qw)==(0,0,0,1)
    cx,cy=round(x/delta),round(y/delta)
    assert math.hypot(x-delta*cx,y-delta*cy)<1e-7
    pos=100
    def u():
        nonlocal pos
        value,=struct.unpack_from('<I',b,pos);pos+=4
        return value
    def string():
        nonlocal pos
        n=u()
        assert b[pos+n-1]==0
        s=b[pos:pos+n-1].decode()
        pos=(pos+n+3)&~3
        return s
    layers=[string() for i in range(u())]
    assert layers==['h','ph','me','v','ob','hard','fresh','expired']+['s'+str(k) for k in range(8)]
    assert [string() for i in range(u())]==['h'] and u()==len(layers)
    out={k:{} for k in keys}
    for layer in layers:
        assert u()==2 and string()=='column_index' and u()==241 and u()==241**2
        assert string()=='row_index' and u()==241 and u()==241 and u()==0 and u()==241**2
        for k in keys:
            i,j=cx+120-k[0],cy+120-k[1]
            assert 0<=i<241 and 0<=j<241
            v,=struct.unpack_from('<f',b,pos+4*(j*241+i))
            if layer in ('ph','me','v','ob','hard','fresh','expired'):
                assert v in (0,1)
                v=bool(v)
            out[k][layer]=v if math.isfinite(v) else None
        pos+=4*241**2
    assert pos+4==len(b) and b[pos:]==bytes(4)
    for k,s in out.items():
        s['scored']=s['v'] and s['ph'] and not s['ob']
        s['finite_scores']=sum(s['s'+str(i)] is not None for i in range(8))
    return out
samples={k:{} for k in keys}
with zipfile.ZipFile(P/'rejection_cdr.zip') as z:
    for v in range(721,784):
        t=v*10**8
        q,nxt=T[v-1:v+1]
        n=nxt['source_status']
        assert n['version']==v and q['stamp_ns']==n['stamp_ns']==nxt['nav_ack_ns']==t
        assert n['status']==('verified_prefix' if v==721 else 'revalidated' if v<776 else 'no_verified_prefix')
        if v>=776:
            assert not n['ok'] and nxt['signed_m']==nxt['turn_rad']==0 and q['odom_xyyaw']==nxt['odom_xyyaw']
        def read(topic):
            info=idx['frames'][str(t)]['/scout/'+topic]
            b=z.read(info['name'])
            assert len(b)==info['bytes'] and hashlib.sha256(b).hexdigest()==info['sha256']
            assert b[:4]==bytes([0,1,0,0]) and b[4:20]==struct.pack('<iII4s',*divmod(t,10**9),4,b'map\0')
            return b
        pose=struct.unpack_from('<7d',read('odom'),44)
        assert math.dist([pose[0],pose[1],2*math.atan2(pose[5],pose[6])],q['odom_xyyaw'])<1e-7
        ht=grid(read('ht'))
        for k in keys:samples[k][v]=ht[k]

results=[]
for k,obs in samples.items():
    groups={}
    for field in ('me','fresh','v','ph','ob','hard','expired','scored','finite_scores','s6'):
        groups[field]=[(value,a[0],a[-1]) for value,g in groupby(obs,key=lambda v:obs[v][field]) for a in [list(g)]]
    results.append(dict(key=k, intervals=groups, fresh_versions=[v for v,z in obs.items() if z['fresh']]))
print(json.dumps(dict(archive=H['sha256']['rejection_cdr.zip'],versions=[721,783],samples=results,
                   tail_distinct_cloud_sha256=len({q['cloud_sha256'] for q in T[775:783]}),
                   unpaired=H['unpaired'],interval_format=['value','first_version','last_version']),indent=2))
