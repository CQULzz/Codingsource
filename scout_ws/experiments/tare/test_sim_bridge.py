"""No DDS or GPU. Use the native receipts and the matched AEDE archive as fixtures."""
from contextlib import closing
from io import StringIO
from math import pi
import json
from pathlib import Path
import runpy
from types import SimpleNamespace

import pytest
import rclpy.utilities
from std_msgs.msg import Header

from scout_navigation.node import Planner
from scout_navigation.messages import stamp_ns
from sim_bridge import SimBridge, TareEngine, offline_step
from sim_cpu import SIM, triples
from sim_native import DATA, commands
from sim_planner import TarePlanner, physical_feedback, pose_error
from sim_stream import DT, ENV, SCENES, SimStream
from waypoint_adapter import GROUP_TOPICS


@pytest.fixture(autouse=True)
def no_dds_initialization(monkeypatch):
    # A previous test may have called rclpy.ok(), which creates an inactive
    # Context in Humble. Keep that exact object and forbid any initialization.
    previous = rclpy.utilities.g_default_context
    assert previous is None or not previous.ok()

    def forbidden(*args, **kwargs):
        pytest.fail("offline TARE fixture tried to initialize DDS")

    monkeypatch.setattr(rclpy, "init", forbidden)
    monkeypatch.setattr(rclpy.utilities.Context, "init", forbidden)
    yield
    assert rclpy.utilities.g_default_context is previous
    assert previous is None or not previous.ok()


def require_files(*paths):
    for path in paths:
        if not path.exists():
            pytest.skip(f"Requires external TARE fixture {path.parent.name}/{path.name}")


@pytest.fixture
def indoor_recording():
    scene = ENV / SCENES["indoor"] / "scenario"
    require_files(DATA / "sim_cpu02/native.jsonl", SIM / "tare_wire/triples.json",
                  SIM / "indoor_farwirecmu01/observations/observations_0.db3",
                  scene / "setup.json", scene / "rays.bin")


class Receipts:
    def __init__(self):
        self.original = list(map(json.loads,(DATA/'sim_cpu02/native.jsonl').read_text().splitlines()))
        self.resets = []

    def scan(self, od, points, row):
        events = [e for e in self.original if e['index']==row['index']]
        src = events[0]
        assert stamp_ns(od.header)==stamp_ns(points.header)==src['source_ns']
        assert all(row[k]==src[k] for k in ('F','wire','cloud_sha256','registered_sha256'))
        return {e['event']:e for e in events if e['event'] in GROUP_TOPICS}

    def reset(self, reason):
        self.resets.append(reason)


def test_held_and_reselected_with_real_grid(indoor_recording):
    r = Receipts()
    engine = TareEngine(SimBridge(SimStream('indoor'),r))
    mission = graph = None
    with closing(triples('indoor_farwirecmu01',10)) as stream:
        for n,(cloud,odom,grid,_) in enumerate(stream,1):
            row = offline_step(engine,cloud,odom,grid)
            info = row['tare']
            if n==1:
                mission,graph = engine.mission,engine.graph
            assert engine.mission is mission and engine.graph is graph
            assert row['stamp_ns']==n*DT and row['version']==n
            if n==5:
                assert row['ok'] and info['state']=='new'
                # Deliberate protocol fault, never counted as observed execution.
                engine.issued_ns,engine.issued_version = n*DT,n
                receipt = dict(scene='indoor',sync_nav=True,state='rejected',stamp_ns=6*DT,
                               source_version=n,path_stamp_ns=n*DT,nav_ack_ns=n*DT)
                for field,bad in [('source_version',4),('path_stamp_ns',4*DT),('stamp_ns',5*DT),('nav_ack_ns',4*DT)]:
                    stale = {**receipt,field:bad}
                    assert not physical_feedback(stale,engine.previous_feedback,'indoor')
                    assert not engine.execution_feedback(stale)
                    assert engine.path
                assert physical_feedback(receipt,engine.previous_feedback,'indoor')
                assert engine.execution_feedback(receipt) and not engine.path
            elif n==10:
                assert info['state']=='new' and info['source_frame']==10 and row['ok']
            else:
                assert info['state']==('await_first' if n<5 else 'wait_reselection')
                assert not row['ok'] and engine.path==[] and engine.goal==''
    assert len(r.resets)==1 and r.resets[0]['source_frame']==5


def test_no_future_scan_after_missing_group(indoor_recording):
    archive = Receipts()
    archive.original = [e for e in archive.original if e['event']!='runtime']
    bridge = SimBridge(SimStream('indoor'),archive)
    with closing(triples('indoor_farwirecmu01',6)) as stream:
        for _ in range(4):
            bridge.submit(*next(stream)[:2])
        with pytest.raises(ValueError,match='incorrect output group'):
            bridge.submit(*next(stream)[:2])
        with pytest.raises(ValueError,match='invalidated bridge'):
            bridge.submit(*next(stream)[:2])
    assert not bridge.active


def test_wrong_scan_is_terminal(indoor_recording):
    bridge = SimBridge(SimStream('indoor'),Receipts())
    with closing(triples('indoor_farwirecmu01',2)) as stream:
        next(stream)
        with pytest.raises(ValueError,match='missing, stale'):
            bridge.submit(*next(stream)[:2])
    assert not bridge.active


def test_angle_boundary_and_tolerance():
    a,b = (1.,0.,pi-1.e-9),(1.,0.,-pi+1.e-9)
    assert pose_error(a,b)<2.e-7
    assert pose_error(a,(1.+2.1e-7,0.,b[2]))>2.e-7
    assert pose_error(a,(1.,0.,b[2]+2.1e-7))>2.e-7


def test_launch_description_only():
    cfg = runpy.run_path(str(Path(__file__).with_name('sim_tare.launch.py')))
    args = cfg['generate_launch_description']().get_launch_arguments()
    assert {'label','record','scene','sim_nav_timeout'}<={p.name for p in args}
    from replay import NATIVE, PLANNERS, TARE
    require_files(TARE / "build" / PLANNERS["upstream"][0])
    for pkg, binary in (("terrain_analysis", "terrainAnalysis"),
                        ("terrain_analysis_ext", "terrainAnalysisExt")):
        require_files(NATIVE / "lib" / pkg / binary, NATIVE / "share" / pkg / "launch" / (pkg + ".launch"))
    for scene in ('indoor','tunnel'):
        require_files(TARE / "src/config" / (scene + ".yaml"))
        cmd = commands(scene)
        assert len(cmd)==3 and scene+'.yaml' in cmd['native'][3]
        assert all('cmd_vel' not in str(c) and 'planar_trajectory' not in str(c) for c in cmd.values())


def test_planner_serializes_real_outputs_without_dds(indoor_recording):
    # Exercise upstream publish(), including markers and empty paths, without ROS transport.
    engine = TareEngine(SimBridge(SimStream('indoor'),Receipts()))
    out = {}
    keys = ('path','global_path','trajectory','observed','untraversed','roadmap','goal',
            'exploration_targets','actions','navigation_status')
    h = Header(frame_id='map')
    owner = SimpleNamespace(e=engine,sim=True,header=h,z=0.,issue_header=lambda:h,
                            get_logger=lambda:SimpleNamespace(info=lambda *_:None),
                            out={k:SimpleNamespace(publish=lambda msg,k=k:out.update({k:msg})) for k in keys})
    from scout_navigation.messages import decode_grid, xytheta
    with closing(triples('indoor_farwirecmu01',6)) as stream:
        for i,(cloud,odom,grid,_) in enumerate(stream,1):
            h.stamp = grid.header.stamp
            owner.last = stamp_ns(h)
            engine.prepare(cloud,odom)
            engine.ingest(decode_grid(grid),xytheta(odom.pose.pose))
            Planner.publish(owner)
            nav = json.loads(out['navigation_status'].data)
            assert nav['plan_ns']==nav['stamp_ns']==stamp_ns(out['path'].header)==i*DT
            assert bool(out['path'].poses)==nav['ok']==(i>=5)
            assert nav['tare']['source_frame']==(5 if i>=5 else None)
            assert 'replay_revision' not in nav and 'handoff' not in nav
            assert nav['prior_sweep_marked']==nav['swept_prior_cells']


def test_terminal_lock_requires_real_controller_trace():
    from sim_live_check import validate
    require_files(DATA / "sim_reset10_01/request.json")
    with pytest.raises(ValueError,match='not a live simulation'):
        validate(DATA/'sim_reset10_01',DATA/'sim_reset10_01/summary.json')


def test_raw_subscription_barrier_without_dds(staged):
    from rclpy.serialization import serialize_message
    from sim_planner import BridgeJournal
    from sim_live_check import check_journal
    from types import MethodType
    from pathlib import Path
    import hashlib
    engine = TareEngine(SimBridge(SimStream('indoor'),Receipts()))
    writer = StringIO()
    data = SimpleNamespace(e=engine,hashes={},data={},readback=None,deadline=None,last=0,terminal=False,
                           receipts=writer,decisions=StringIO(),count_publishers=lambda *_:1,
                           out_folder=Path('.'),log_order=BridgeJournal(writer))
    data.try_frame = MethodType(TarePlanner.try_frame,data)
    data.take = MethodType(TarePlanner.take,data)
    data.publish = MethodType(staged['Planner'].publish,data)
    data.issue_header = lambda:data.header
    data.get_logger = lambda:SimpleNamespace(info=lambda *_:None)
    data.out = {k:SimpleNamespace(publish=lambda *_:None) for k in
        ('path','global_path','trajectory','observed','untraversed','roadmap','goal',
         'exploration_targets','actions','navigation_status')}
    with closing(triples('indoor_farwirecmu01',1)) as stream:
        cloud,odom,grid,_ = next(stream)
        for key,msg in [('ht',grid),('points',cloud),('odom',odom)]:
            buf = serialize_message(msg)
            data.take(key,buf,type(msg))
            if key!='odom':
                assert not data.decisions.getvalue()
            else:
                decision = json.loads(data.decisions.getvalue())
                assert decision['cdr_sha256']['/scout/odom']==hashlib.sha256(buf).hexdigest()
                assert decision['index']==1 and not decision['path']
        entries = list(map(json.loads,writer.getvalue().splitlines()))
        assert [e['kind'] for e in entries]==['ht','points','odom','join','staged_before_publish','issued']
        check_journal(entries,[decision],'indoor')
        for k in range(len(entries)):
            with pytest.raises(ValueError):
                check_journal(entries[:k]+entries[k+1:],[decision],'indoor')
        with pytest.raises(ValueError):
            check_journal(entries[:-1]+[dict(entries[-1],version=True)],[decision],'indoor')


@pytest.fixture
def staged(monkeypatch, tmp_path, indoor_recording):
    import sys
    from types import ModuleType
    from sim_native import ROOT
    addons = ROOT/'evidence/sim/tunnel_120_capture'
    planner = 'src/scout_navigation/scout_navigation/node.py'
    executor = 'src/scout_sim/scripts/execute_path.py'
    sealed = ROOT / 'evidence/exploration/tunnel120_study/build_frozen'
    require_files(addons / 'stage.py', addons / 'budget.py', addons / 'trial_order.py',
                  addons / 'stage_planner.py', sealed / planner, sealed / executor)
    hooks = ModuleType('scout_navigation.trial_order')
    exec((addons/'trial_order.py').read_bytes(),vars(hooks))
    monkeypatch.setitem(sys.modules,'scout_navigation.trial_order',hooks)
    staged = dict(__name__='scout_navigation.staged_test',__package__='scout_navigation')
    # Both historical instruments pin their sources. Render the exact Git
    # inputs and check that the current sources are rejected if they differ.
    import subprocess
    revision = "e02d034a8ebeba1418e193d57a8fade798ea6d51"
    if not any((folder / ".git").exists() for folder in (ROOT, *ROOT.parents)):
        pytest.skip("Requires the research Git history for the frozen controller and planner")
    check = subprocess.check_output(["git", "cat-file", "--batch-check"], cwd=ROOT,
                                    input=(revision + "\n").encode())
    if check.strip() == (revision + " missing").encode():
        pytest.skip("Requires the original e02d034 controller and planner commit")
    original = tmp_path/'execute_path.py'
    original.write_bytes(subprocess.check_output(
        ['git', 'show', revision+':'+executor], cwd=ROOT))
    instrument = runpy.run_path(str(addons/'stage.py'))['render']
    if (ROOT/executor).read_bytes() != original.read_bytes():
        with pytest.raises(ValueError, match='review new executor source'):
            instrument(ROOT/executor)
    ctl = instrument(original)
    assert b'SCOUT_SIM_OBSERVATION_LIMIT' in ctl and b'locked' in ctl
    assert ctl == (sealed / executor).read_bytes()
    frozen = tmp_path/'node.py'
    frozen.write_bytes(subprocess.check_output(
        ['git', 'show', revision+':'+planner], cwd=ROOT))
    render = runpy.run_path(str(addons/'stage_planner.py'))['render']
    if (ROOT/planner).read_bytes() != frozen.read_bytes():
        with pytest.raises(ValueError, match='review the planner source'):
            render(ROOT/planner)
    src = render(frozen)
    assert src == (sealed / planner).read_bytes()
    exec(src,staged)
    return staged


def test_frozen_hooks_offline(staged):
    """Render controller in memory, then use the actual staged publish() with the TARE journal."""
    from sim_planner import BridgeJournal
    journal = StringIO()
    owner = SimpleNamespace(e=TareEngine(SimBridge(SimStream('indoor'),Receipts())),
                            z=0.,log_order=BridgeJournal(journal),
                            get_logger=lambda:SimpleNamespace(info=lambda *_:None),
                            out={k:SimpleNamespace(publish=lambda *_:None) for k in
                                 ('path','global_path','trajectory','observed','untraversed','roadmap','goal',
                                  'exploration_targets','actions','navigation_status')})
    owner.issue_header = lambda:owner.header
    from scout_navigation.messages import decode_grid, xytheta
    with closing(triples('indoor_farwirecmu01',5)) as stream:
        for cloud,odom,grid,_ in stream:
            owner.header = grid.header
            owner.last = stamp_ns(grid.header)
            owner.e.prepare(cloud,odom)
            owner.e.ingest(decode_grid(grid),xytheta(odom.pose.pose))
            staged['Planner'].publish(owner)
    entries = list(map(json.loads,journal.getvalue().splitlines()))
    assert [e['source_frame'] for e in entries]==[None,None,None,None,5] and owner.e.path
