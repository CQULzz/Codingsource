"""Pure CPU, prefix-only inputs. Import pinned numerical functions, never the ROS node."""
import os
for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):os.environ[k]='1'
import ast, hashlib, io, json, math, struct, sys, zipfile
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
WS=HERE.parents[1]
OUT=WS/'evidence/garage/planar_reference_01'
FROZEN=WS/'evidence/navigation/four77/source'
DATA=Path('/mnt/data/scout_research_20261219')
REAL=DATA/'real86.3mx6dmo1'
REG=WS/'evidence/perception/registered'
SEAL=FROZEN.parent/'seal.json'
SIM={'t119':(DATA/'sim77_four/t119_baseline_first01','2d60c33cff9266c63f9fa3f1ceb0ce240c30f8045ead5f371a161d5ac5e4e1bd'),
     'tunnel193':(DATA/'sim77_four_v32/tunnel193_baseline_pair01','0f2bdf901bd5f17c331cd48ebe2bfd6b2b102cd255b6e7e461005ff3c45ad12a')}
CASES={'real164020':((35,36,37),(1.92,1.92,math.atan2(1,2))),
       'real163858':((198,),(-10.6,-6.72,math.atan2(2,1))),
       'tunnel193':((131,),(-7.68,2.88,-math.pi/4)),
       't119':((54,),(3.2,0.,0.))}
def sha(b):return hashlib.sha256(b).hexdigest()
def bind(p,h):
    raw=p.read_bytes()
    if sha(raw)!=h:raise ValueError('input seal changed: '+str(p))
    return raw
def compact(row):return json.dumps(row,separators=(',',':'),sort_keys=True,allow_nan=False).encode()
if not __debug__:raise ValueError('assertions required')
bind(OUT/'REGISTERED.md','65a6360026f2e2b4fb45b9d383bdba509f8cc2eb5ee37e2c3d97ca1acf6c05ac')
source=json.loads(bind(SEAL,'9c82c02019bfe6523ad79db86a8c74ae61fce9b264161f59742daa6e286ada91'))['source']
NAV=FROZEN/'src/scout_navigation'
SCRIPT=FROZEN/'src/scout_sim/scripts/execute_path.py'
PINS={}
for f in [*(NAV/'scout_navigation').glob('*.py'),NAV/'test/readers.py',SCRIPT]:
    k=str(f.relative_to(FROZEN))
    bind(f,source[k])
    PINS[k]=source[k]
sys.path[:0]=[str(NAV),str(NAV/'test')]
from scout_navigation import lattice as T
from scout_navigation.audit import load_packet
from scout_navigation.engine import quantize
from scout_navigation.terrain import Mission
from scout_navigation.work import MeteredLayer
from readers import enumerate_readers
assert Path(T.__file__).resolve().is_relative_to(NAV)
assert not ({'rclpy','cupy','torch'}&set(sys.modules))
# Only these two pure functions are extracted. Never initialize the actuator class.
tree=ast.parse(SCRIPT.read_text())
ns={'math':math}
functions=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in ('wrap','next_motion')]
assert len(functions)==2
exec(compile(ast.Module(body=functions,type_ignores=[]),str(SCRIPT),'exec'),ns)
next_motion=ns['next_motion']
class Reader:
    def __init__(self,data):
        assert data[:4]==b'\0\1\0\0'
        self.i=4
        self.data=data
    def take(self,f):
        self.i+=(-(self.i-4))%min(8,struct.calcsize('<'+f[-1]))
        a=struct.unpack_from('<'+f,self.data,self.i)
        self.i+=struct.calcsize('<'+f)
        return a
    def word(self):return self.take('I')[0]
    def text(self):
        n=self.word()
        self.i+=n
        assert 0<n<=80 and self.data[self.i-1]==0
        return self.data[self.i-n:self.i-1].decode()
    def header(self,ts):
        s,n=self.take('iI')
        assert s*10**9+n==ts and n<10**9 and self.text()=='map'
    def grid(self,ts):
        self.header(ts)
        res,lx,ly,x,y,z,a,b,c,d=self.take('10d')
        assert (res,lx,ly,z,a,b,c,d)==(.04,9.64,9.64,0.,0.,0.,0.,1.)
        names=[self.text() for _ in range(self.word())]
        keys=['h','ph','me','v','ob','hard','fresh']
        scores=['s%d'%k for k in range(8)]
        assert names in [keys+scores,keys+['expired']+scores]
        assert self.word()==1 and self.text()=='h' and self.word()==len(names)
        out=dict(ns=ts,xy=(x,y,res))
        for name in names:
            assert self.word()==2 and self.text()=='column_index' and self.take('II')==(241,241**2)
            assert self.text()=='row_index' and self.take('II')==(241,241) and self.word()==0 and self.word()==241**2
            v=np.frombuffer(self.data,offset=self.i,count=241**2,dtype='<f4').reshape(241,241).T
            self.i+=241**2*4
            if name!='h' and name not in scores:
                assert np.all((v==0)|(v==1))
                v=v.astype(bool)
            out[name]=v
        assert self.take('HH')==(0,0) and self.i==len(self.data)
        out['s']=np.stack([out.pop(k) for k in scores])
        return out
    def odom(self,ts):
        self.header(ts)
        assert self.text()=='base_footprint'
        x,y,z,i,j,k,w=self.take('7d')
        assert all(math.isfinite(t) for t in (x,y,z,i,j,k,w))
        assert abs(i*i+j*j+k*k+w*w-1.)<=1.e-3
        v=self.take('78d')[36]
        assert self.i==len(self.data)
        return (x,y,math.atan2(2*(w*k+i*j),1-2*(j*j+k*k))),((1 if v>0 else -1) if math.isfinite(v) and abs(v)>.025 else None)
def decode(ht,od,ts):
    data=Reader(ht).grid(ts)
    p,g=Reader(od).odom(ts)
    return data,p,g,dict(ns=ts,ht=sha(ht),odom=sha(od))
def packets(case,n):
    """No navigation messages, stored decisions, path, mesh or post-query sensors."""
    if case=='real164020':
        ref=bind(WS/'evidence/navigation/search_audit_refined.jsonl','2dcbc01c4f148e39fbf695c04e488311eebbc2a54eb032ed0f41ea05e9352624')
        # Only the file hash list from the summary is used.
        hashes=json.loads(ref.splitlines()[-1])['inputs'][:n]
        for i,h in enumerate(hashes,1):
            f=REG/f'frame_{i:04}.npz'
            a,p=load_packet(io.BytesIO(bind(f,h)))
            yield a,tuple(map(float,p)),None,dict(ns=int(a['ns']),npz=h)
    elif case=='real163858':
        index=bind(REAL/'frames.jsonl','f9f8360b775bf79205445090e8c847e2537d50e21f779245b5fab53565d8ef08')
        for i,l in enumerate(index.splitlines()[:n],1):
            row=json.loads(l)
            assert row['frame']==i
            files=[bind(REAL/'frames'/f'{i:04}'/(k+'.cdr'),row['sha256'][k]) for k in ['ht','odom']]
            yield decode(*files,row['ns'])
    else:
        folder,digest=SIM[case]
        idx=json.loads(bind(folder/'rejection_cdr.json',digest))['frames']
        with zipfile.ZipFile(folder/'rejection_cdr.zip') as z:
            for i in range(1,n+1):
                ts=i*10**8
                files=[]
                for k in ('ht','odom'):
                    e=idx[str(ts)]['/scout/'+k]
                    assert e['name']==str(ts)+'/'+k+'.cdr'
                    b=z.read(e['name'])
                    assert len(b)==e['bytes'] and sha(b)==e['sha256']
                    files.append(b)
                yield decode(*files,ts)
def states(case):
    versions,goal=CASES[case]
    sim=case in SIM
    previous=None
    evidence=[]
    for i,(packet,p,gear,binding) in enumerate(packets(case,max(versions)),1):
        stamp=int(packet['ns'])
        assert math.dist(p[:2],packet['xy'][:2])<=math.sqrt(2)*(.02+1.e-5)
        assert all(abs(x-y)<=.02+1.e-5 for x,y in zip(packet['xy'],p[:2]))
        source='twist'
        if gear is None:
            gear,source=0,'unknown'
            if previous is not None:
                dt=(stamp-mission.ns)*1.e-9
                delta=(p[0]-previous[0])*math.cos(p[2])+(p[1]-previous[1])*math.sin(p[2])
                if dt>0 and abs(delta)>max(.003,.025*dt):
                    gear,source=(1 if delta>0 else -1),'displacement'
        root=(*quantize(p),gear)
        if i==1:
            # Storage is the frozen implementation. No layer/graph search on history pages.
            mission=Mission(case,root,sim_prior=sim,start_xy=(0.,0.) if sim else p[:2],layer_factory=lambda m:None)
        mission.ingest_ht(packet,task=case,parent=i-1,root=root)
        previous=p
        evidence.append(binding)
        if i in versions:
            assert mission.version==i and mission.ns==stamp and len(mission.prior)==(17393 if sim else 0)
            yield mission,(*p,gear),goal,dict(case=case,v=i,ns=stamp,measured=(*p,gear),gear_source=source,
                goal=goal,terminal_gear=None,sim_prior=sim,direct=len(mission.direct),hard=len(mission.hard),
                veto=len(mission.veto),prior=len(mission.prior),scored=len(mission.scores),
                prefix_sha256=sha(compact(evidence)),current_binding=binding),list(evidence)
    assert i==max(versions)
