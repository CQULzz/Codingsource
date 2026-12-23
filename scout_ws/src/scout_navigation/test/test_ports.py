"""Profile integration using registered observations. Does not create any node or simulator."""
from pathlib import Path
import os
import numpy as np
import pytest

from scout_navigation.engine import Engine
from scout_navigation.audit import load_packet
from scout_navigation.roadmap import Roadmap
from scout_navigation.terrain import Mission
from scout_navigation.motion import template

HERE=Path(__file__).resolve().parent
DATA=Path(os.environ.get("SCOUT_PORT_INPUT_DIR", HERE.parents[2]/"evidence/perception/registered"))


def packet(n):
    file=DATA/f"frame_{n:04d}.npz"
    if not file.exists():
        pytest.skip("requires original registered 16_40_20 GPU observations")
    return load_packet(file)


def compare(ga,gb):
    assert list(ga.sites.items()) == list(gb.sites.items())
    for k in ("throats","bins","unvisited","feedback","previous","solution","edges","neighbors"):
        assert getattr(ga,k) == getattr(gb,k),k
    assert type(gb.layer.cache) is dict
    assert all(ga.layer.cache.get(k)==v for k,v in gb.layer.cache.items())


@pytest.mark.parametrize("goal",["auto","0.08,4.36,1.5707963267948966",""])
@pytest.mark.parametrize("search",["baseline","repair"])
def test_actual_route(goal,search):
    engines=[Engine(goal,update_profile=p,search_profile=search) for p in ("full","ports")]
    for i in (48,52,53,54):
        pair=packet(i)
        rows=[]
        for e in engines:
            e.ingest(*pair)
            row=e.plan()
            if e.update_profile=="ports":
                assert row.pop("update_profile")=="ports"
                assert row.pop("update_checks")["logical_port_tests"]>0
            rows.append({k:v for k,v in row.items() if k not in ("planner_ms","map_ms")})
        assert rows[0]==rows[1]
        compare(*(e.graph for e in engines))
        for k in ("target","goal","path","hubs","word","result","measured"):
            assert getattr(engines[0],k)==getattr(engines[1],k)


def test_station_and_direction_thresholds():
    raw,_=packet(48)
    root=(-128,-128,4,-1)
    raw["xy"]=raw["xy"].copy()
    raw["xy"][:2]+=np.array([root[0]-9,root[1]-66])*.04
    def at(xy):return tuple(round(t/.04)+120-x for t,x in zip(raw["xy"][:2],xy))
    engines=[Mission("seam",root) for _ in range(2)]
    u=(-120,-120,1)
    xy=u[:2]
    c=template(u[2],"+")[1][0]
    q=xy[0]+c[0],xy[1]+c[1],c[2],c[3]
    denials=((-110,-111,1,50),(-113,-112,1,50),(-108,-120,0,65))
    versions=[.651,.6501,np.nextafter(np.float32(.65),np.float32(1.)),np.float32(.65),.31,.78]
    graphs=[]
    for n,score in enumerate(versions,1):
        page={k:np.copy(v) for k,v in raw.items()}
        page['ns']=int(raw['ns'])+n
        index=q[2],*at(q[:2])
        page['s'][index]=score
        legal=float(page['s'][index])>=.65
        for j,m in enumerate(engines):
            m.ingest_ht(page,task=m.task,parent=m.version,root=root)
            m.risk_keys.update(denials)
            if n==1:
                graphs.append(Roadmap(m,update_profile=('full','ports')[j]))
            else:
                graphs[j].refresh()
        compare(*graphs)
        assert (u[2] in graphs[1].sites[xy][1])==legal
        values=[g.layer.check(u,'+') for g in graphs]
        assert values[0]==values[1] and (values[1][0]=='ok')==legal
        if legal:assert values[1][2]==pytest.approx(float(page['s'][index])-.65)
        if n==2:assert graphs[1].port_index.stats['port_reuse']>0
        if n in (4,6):assert graphs[1].port_index.stats['gate_invalidated']>0


def test_scope_and_versions():
    for invalid in ('port','unknown'):
        with pytest.raises(ValueError):
            Engine("auto",update_profile=invalid)
    old,_=packet(48)
    m=Mission("skip",(9,66,4,0))
    def add(n):
        page={k:np.copy(v) for k,v in old.items()}
        page["ns"]=int(old["ns"])+n
        m.ingest_ht(page,task=m.task,parent=m.version,root=m.root)
    add(1)
    g=Roadmap(m,update_profile="ports")
    idx=g.port_index
    add(2)
    with pytest.raises(ValueError,match='superseded'):
        idx.heads((9,66))
    add(3)
    g.refresh()
    assert not idx.stats["rank_reuse"] and not idx.stats["port_reuse"]
    m.layer.charge=lambda:None
    with pytest.raises(ValueError,match="unmetered"):
        idx.begin(m.layer)


def test_active_path_rejection_witness_and_visit():
    raw,_=packet(48)
    root=(-128,-128,4,-1)
    raw['xy']=raw['xy'].copy()
    raw['xy'][:2]+=np.array([root[0]-9,root[1]-66])*.04
    engines=[Mission("seam",root,sim_prior=True,start_xy=(0.,0.)) for _ in range(2)]
    graphs=[]
    dx,dy,k,z=template(4,'F')[1][0]
    cell=root[0]+dx,root[1]+dy
    ix=tuple(round(t/.04)+120-x for t,x in zip(raw['xy'][:2],cell))
    for n,score in enumerate((.81,.59,.49,.95),1):
        p={k:np.copy(v) for k,v in raw.items()}
        p['ns']=int(raw['ns'])+n
        p['s'][(k,*ix)]=score
        for j,m in enumerate(engines):
            visits=[(-121,-119,4,-1)] if n==2 else []
            m.ingest_ht(p,task=m.task,parent=m.version,root=root,readbacks=visits)
            if n==1:
                graphs.append(Roadmap(m,update_profile=('full','ports')[j]))
            else:
                graphs[j].refresh()
            g=graphs[j]
            proof=m.layer.replay(root,'F',audit=True)
            if n<=2:
                assert proof['ok']
                g.edges[root,proof['end']]=dict(word='F',ok=True,version=n)
            else:
                assert not proof['ok'] and proof['reason']=='latched_low'
                if n==3:assert g.feedback[0]['status']=='withdrawn'
        compare(*graphs)
    assert graphs[1].port_index.visited==engines[1].visited

@pytest.mark.parametrize("policy", ["pair", "gain", "rate"])
def test_exploration_reuses_same_graph(policy):
    engines = [Engine(mode="exploration", policy=policy, update_profile=p) for p in ("full", "ports")]
    for i in (48, 52):
        pair = packet(i)
        rows = []
        for e in engines:
            e.ingest(*pair)
            row = e.plan()
            rows.append({k:v for k,v in row.items() if k not in
                         ("planner_ms", "map_ms", "update_profile", "update_checks")})
        assert rows[0] == rows[1]
        compare(*(e.graph for e in engines))
        # Session IDs are independently allocated by design. The elapsed wall
        # duration is also outside the exploration decision itself.
        da, db = (e.decision for e in engines)
        if da is not None:
            assert db is not None and da["session"] != db["session"]
            assert all(d["decision_ms"] >= 0 for d in (da, db))
            assert {k:v for k,v in da.items() if k not in ("decision_ms","session")} == {
                k:v for k,v in db.items() if k not in ("decision_ms","session")}
        else:
            assert db is None
        assert engines[0].path == engines[1].path


def test_profile_is_opt_in():
    assert Engine().update_profile == "full"
    assert Engine(update_profile="incremental").update_profile == "incremental"
    assert Engine(update_profile="ports").update_profile == "ports"
    with pytest.raises(ValueError):
        Engine(update_profile="port")
