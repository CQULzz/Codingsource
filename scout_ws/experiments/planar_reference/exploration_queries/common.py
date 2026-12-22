"""Frozen CPU-only imports, ledger and numerical state hand-off, no global workspace imports."""
from inputs_only import *
from time import thread_time_ns,process_time_ns,perf_counter_ns
import importlib.util
import re
from copy import copy
from collections import defaultdict
from scipy import __version__ as scipy_version

EXPECTED='d782353064a31f2e56c1d6da8c357253acd4b485e54d25cf71d2a3f904c19172'
assert sha((OUT/'inputs.json').read_bytes())==EXPECTED
assert bindings()['unchanged_modules']==['roadmap','lattice','motion','connect','refine','storage']
assert not any(k.startswith(('scout_navigation','scout_exploration')) for k in sys.modules)
sys.path[:0]=[str(BUILD/'src'/k) for k in ('scout_navigation','scout_exploration')]
from scout_navigation import engine as E, terrain, storage, lattice as T
from scout_navigation.trial_order import state
from scout_navigation.roadmap import Roadmap
from scout_navigation.connect import hit, lower
from scout_exploration import policy,study_record,path_value as PV


def extend(k):
    f=OLD/'source/src/scout_navigation/scout_navigation'/(k+'.py')
    spec=importlib.util.spec_from_file_location('scout_navigation.'+k,f)
    m=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=m
    spec.loader.exec_module(m)
    return m


work=extend('work')
direct=extend('direct')
assert direct.turn_bound.__module__=='scout_navigation.refine'
assert direct.Roadmap is Roadmap and work.MeteredLayer.__bases__==(terrain.Layer,)
Reader=decode_reader()
SPEED=.6
RATE=1.2
LIMITS=dict(max_edges=12,max_hybrid=1,hybrid_cap=120,astar_cap=600)
CAP=16384
PAGE=200000
METHODS=('roadmap','driven_only','full_grid','direct_hybrid')
DENIALS=('direction','unknown','direction_veto','latched_low','no_score','unpaid_score','obstacle')


def dump(path,data):
    with path.open('xb') as f:
        f.write(canonical(data)+b'\n')


def read(path):
    return json.loads(path.read_bytes())


def digest(obj):
    return sha(canonical(obj))


def clocks():
    return process_time_ns(),thread_time_ns(),perf_counter_ns()


def time_since(before):
    return dict(zip(('cpu_ns','thread_ns','wall_ns'),(b-a for a,b in zip(before,clocks()))))


def charge(l):
    return l.requests,l.fresh,l.forced


def start(l):
    return charge(l),clocks()


def end(l,token):
    cost=time_since(token[1])
    q,f,u=(a-b for a,b in zip(charge(l),token[0]))
    assert q>=f>=u>=0
    return dict(cost,requests=q,fresh=f,forced=u,cache_hits=q-f)


def total(rows):
    t=Counter()
    for r in rows:
        t.update(r)
    return dict(t)


class Count(work.MeteredLayer):
    forced=0
    def _check(self,p,c):
        # MeteredLayer._check outside check() is a forced bypass replay.
        old=self.fresh
        try:
            return super()._check(p,c)
        finally:
            if not self.depth and self.fresh>old:
                self.forced+=1


def safe():
    assert os.nice(0)>=15 and len(list(Path('/proc/self/task').iterdir()))==1
    assert not ({'rclpy','launch','launch_ros','cupy','torch','gazebo_msgs'}&set(sys.modules))
    for k,m in list(sys.modules.items()):
        if k.split('.')[0] in ('scout_navigation','scout_exploration'):
            assert Path(m.__file__).resolve().is_relative_to(OLD/'source' if m in (work,direct) else BUILD)


def capture_map(folder,e,batches,digest_terrain):
    """Output only numeric current-page fields. Never serialize a planner, edge, original solution or raw path."""
    m=e.mission
    assert PV.evidence_digest(m)==digest_terrain
    assert all(not any(b['previous_edges'].values()) for b in batches)
    assert all(not b['ports'] for b in batches[:-1])
    data=dict(start=m.start,root=m.root,version=m.version,ns=m.ns,measured=e.measured,bridge=e.bridge,
              prior_center=m.prior_center,visited=sorted(m.visited),pending=sorted(m.pending),
              risk_keys=sorted(m.risk_keys),expired=sorted(m.expired),addresses=list(m.tiles),
              driven=list(e.driven_tiles),evidence=digest_terrain,ordered=batches[-1]['ports'],
              bootstrap=batches[-1]['bootstrap'],cache_sha=batches[-1]['input_cache_sha'])
    # Scores outside the original scored mask can contain uninitialized bytes.
    a={k:np.stack([t[k] for t in m.tiles.values()]) for k in ('direct','hard','veto','measured_seen','seen','scored')}
    a['scores']=np.concatenate([t['scores'][t['scored']] for t in m.tiles.values()])
    a['driven']=np.stack(list(e.driven_tiles.values()))
    a['low_keys']=np.array(sorted(m.low),dtype='<i8').reshape(-1,3)
    a['low_values']=np.array([m.low[tuple(k)] for k in a['low_keys']],dtype='<f8')
    a['spec']=np.frombuffer(canonical(data),dtype='u1')
    f=folder/('map_'+str(m.version)+'.npz')
    with f.open('xb') as fp:
        np.savez_compressed(fp,**a)
    return dict(name=f.name,sha256=sha(f.read_bytes()),bytes=f.stat().st_size)


def cache_hash(layer):
    return digest(sorted(layer.cache.items()))


def restore(f):
    with np.load(f,allow_pickle=False) as z:
        d=json.loads(z['spec'].tobytes())
        m=terrain.Mission('scout',tuple(d['start']),sim_prior=True,start_xy=tuple(d['prior_center']))
        m.version,m.ns,m.root=d['version'],d['ns'],tuple(d['root'])
        m.low={tuple(map(int,k)):float(v) for k,v in zip(z['low_keys'],z['low_values'])}
        for k in ('pending','risk_keys','expired','visited'):
            setattr(m,k,set(map(tuple,d[k])))
        planes=('direct','hard','veto','measured_seen','seen','scored')
        fields={k:z[k] for k in planes}
        scores=z['scores']
        index=0
        for i,xy in enumerate(d['addresses']):
            tile={k:fields[k][i] for k in planes}
            nr=int(tile['scored'].sum())
            tile['scores']=np.zeros((128,128,8),dtype=scores.dtype)
            tile['scores'][tile['scored']]=scores[index:index+nr]
            m.tiles[tuple(xy)]=tile
            index+=nr
        assert index==len(scores)
        for k in planes:
            if k!='scored':setattr(m,k,storage.Cells(m.tiles,k))
        m.scores=storage.Values(m.tiles,'scored')
        driven=dict(zip(map(tuple,d['driven']),z['driven']))
    storage.update_undriven(m.tiles,driven)
    m.layer=Count(m)
    assert PV.evidence_digest(m)==d['evidence']
    return m,d,driven


def controller():
    src=pin(BUILD/'src/scout_sim/scripts/execute_path.py','f48ea50be7f801b682dd3ca24b186753cb161950246c93bca2eed4a40a69825d')
    tree=ast.parse(src)
    defs=[t for t in tree.body if isinstance(t,ast.FunctionDef) and t.name in ('wrap','next_motion')]
    scope={'math':math}
    assert len(defs)==2
    exec(compile(ast.Module(body=defs,type_ignores=[]),'<original tracker pure functions>','exec'),scope)
    return scope['next_motion']


step=controller()


def motion(pose,pts):
    route=[(x,y,math.remainder(2*math.atan2(math.sin(h/2),math.cos(h/2)),math.tau)) for x,y,h in pts]
    return step(pose,route,int(len(pts)>1),SPEED,RATE)[1:] if pts else (0.,0.)


def pack(plan):
    return {k:plan[k] for k in ('ok','status','why','ns','word','start','end','goal','margin','prior_checks','waypoints','stats') if k in plan}
