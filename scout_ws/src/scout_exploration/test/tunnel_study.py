"""Protocol, source packaging and independent installation checks. Never starts ROS.

Only the new archive receives the simulator owner's pinned instrumentation.
A manifest check must be run again inside that installation.
Do not overwrite the Indoor snapshot or the default workspace installation.
"""
from argparse import ArgumentParser
from hashlib import sha256
from importlib.util import find_spec, module_from_spec, spec_from_file_location
from io import BytesIO
import json
from pathlib import Path
import tarfile

from compare_closed_loop import archive, check, sha, TICK
from path_ticks_study import PACKAGES, ASSETS, save

ROOT=Path(__file__).resolve().parents[3]
PRIMARY=("rate_path_ticks","approx_path_ticks","pair_path_ticks")
SYSTEM="frontier_nearest_ticks"
ORDER=PRIMARY+(SYSTEM,)
OBSERVATIONS=1201
MESH="80881a47c99a53126daa58214df365dac238c19de806ac5100d0451240ba59c8"
WORLD=ASSETS/"Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env/longthrough_tu_a1/scenario"
LAUNCH=["ros2","launch","scout_bringup","exploration.launch.py","scene:=tunnel","use_sim_time:=true",
        "domain_id:=77","rviz:=false","variance_profile:=cmu","terrain_profile:=flat",
        "search_profile:=baseline","update_profile:=full","sim_step_period:=0.1","sim_nav_timeout:=120.0"]
PROTOCOL=dict(study="tunnel_120",schema=1,order=list(ORDER),primary_arms=list(PRIMARY),
              independent_system_arm=SYSTEM,launch=LAUNCH,scene="tunnel",start_xyyaw=[0.,0.,0.],
              prior_radius_m=3.,tick_ns=TICK,observations=OBSERVATIONS,intervals=OBSERVATIONS-1,
              terminal_observation_only=True,coverage_origin=1,coverage_last=OBSERVATIONS,
              primary="direct_measured_world_xy_trapezoid_m2_s",area_levels_m2=list(range(25,201,25)),
              contrasts=["pair-rate","pair-approx"],system_contrast="pair-frontier",
              limits=dict(max_edges=12,max_hybrid=1,hybrid_cap=120,astar_cap=600),
              horizon_ticks=150,shortlist=4,heading_options=2,max_continuations=6,
              frontier_min_edge_cells=19,ray_count=96,ray_range_cells=60,
              speed_m_s=.6,turn_rate_rad_s=1.2,source_receipts=True,consumption_journal=True,
              no_restart=True,stop_for_stagnation=False,stop_for_refusal=False,mesh_sha256=MESH)


def assets():
    sources=[WORLD/n for n in ("setup.json","scout.world","rays.bin","gazebo_mesh.f64")]
    sources+=[ASSETS/"ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth",
              ASSETS/"TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh/tunnel/meshes/tunnel.dae"]
    result={str(p.relative_to(ASSETS)):sha(p) for p in sources}
    check(result[str((WORLD/"gazebo_mesh.f64").relative_to(ASSETS))]==MESH,"different Tunnel mesh")
    return result


# Offline research and future experiment scripts are deliberately excluded.
# This whitelist contains the two readers, analysis dependencies and their own checks.
STUDY_TESTS=frozenset("""
compare_closed_loop compare_study study_motion path_ticks_study receipt_audit frontier_study
sim_snapshots preflight_study route_factorial audit_capture registered_install indoor391_compare
tunnel_study tunnel_metrics tunnel_compare tunnel_observations tunnel_wire tunnel_preflight
test_tunnel_compare test_tunnel_metrics test_tunnel_observations test_tunnel_wire test_indoor391
""".split())


def listing(root,tools):
    """Package only project sources, including study checks; never archive assets or build products."""
    for package in PACKAGES:
        folder=root/"src"/package
        check((folder/"package.xml").is_file(),"missing package "+package)
        for p in sorted(folder.rglob("*")):
            sub=p.relative_to(folder)
            if (not p.is_file() or any(a.startswith(".") or a=="__pycache__" for a in sub.parts)
                    or ("test" in sub.parts and (package!="scout_exploration" or p.stem not in STUDY_TESTS))):
                continue
            check(not p.is_symlink() and p.stat().st_size<500_000,"unexpected source "+str(p))
            yield p,str(p.relative_to(root))
    for p in sorted(tools.rglob("*")):
        if p.is_file() and p.suffix in (".py",".bash",".sh",".md") and "__pycache__" not in p.parts:
            check(not p.is_symlink() and p.stat().st_size<500_000,"unexpected recorder file")
            yield p,"instrumentation/"+str(p.relative_to(tools))


def rendered(root,tools):
    """Never write changes, even temporarily, to the input tree."""
    def render(name,path):
        spec=spec_from_file_location("scout_capture_"+name,tools/(name+".py"))
        module=module_from_spec(spec)
        spec.loader.exec_module(module)
        return module.render(root/path)
    plan="src/scout_navigation/scout_navigation/node.py"
    controller="src/scout_sim/scripts/execute_path.py"
    journal="src/scout_navigation/scout_navigation/trial_order.py"
    overlay={plan:render("stage_planner",plan),controller:render("stage",controller),
             journal:(tools/"trial_order.py").read_bytes()}
    check(not (root/journal).exists(),"refusing to replace a planner journal")
    return overlay,{k:sha(root/k) for k in (plan,controller)}


def inspect(root,tools):
    inventory={key:sha(p) for p,key in listing(root,tools)}
    overlay,base=rendered(root,tools)
    inventory.update({k:sha256(v).hexdigest() for k,v in overlay.items()})
    paths={"budget":"src/scout_sim/scripts/execute_path.py",
           "recorder":"src/scout_exploration/scout_exploration/study_record.py",
           "scorer":"src/scout_exploration/test/tunnel_compare.py",
           "wire":"src/scout_exploration/test/tunnel_wire.py",
           "metrics":"src/scout_exploration/test/tunnel_metrics.py",
           "observation":"src/scout_exploration/test/tunnel_observations.py",
           "planner":"src/scout_navigation/scout_navigation/node.py",
           "capture":"instrumentation/packet_store.py","supervisor":"instrumentation/supervisor.py",
           "tare":"instrumentation/tare_control.py","indoor":"instrumentation/indoor391.py",
           "reference":"src/scout_exploration/test/registered_install.py",
           "indoor_scorer":"src/scout_exploration/test/indoor391_compare.py"}
    missing=[name for name,path in paths.items() if path not in inventory]
    staged=b"SCOUT_SIM_OBSERVATION_LIMIT" in overlay[paths["budget"]]
    ordered=b"study_record" in overlay["src/scout_navigation/scout_navigation/trial_order.py"]
    return dict(protocol=PROTOCOL,assets=assets(),files=len(inventory),missing=missing,
                base=base,controller_staged=staged,planner_staged=ordered,
                ready_for_packaging=staged and ordered and not missing,
                inventory_sha256=sha256(json.dumps(inventory,sort_keys=True).encode()).hexdigest())


def freeze(folder,root,tools):
    proof=inspect(root,tools)
    check(proof["ready_for_packaging"],"required instruments missing")
    overlay,_=rendered(root,tools)
    folder.mkdir(parents=True,exist_ok=False)
    with (folder/"sources.sha256").open("x") as f, tarfile.open(folder/"src.tar.gz","x:gz") as tar:
        for p,key in listing(root,tools):
            if key in overlay:
                continue
            f.write(sha(p)+"  "+key+"\n")
            tar.add(p,arcname=key,recursive=False)
        for key,contents in overlay.items():
            info=tarfile.TarInfo(key)
            info.mode=0o755 if key.endswith("execute_path.py") else 0o644
            info.size=len(contents)
            f.write(sha256(contents).hexdigest()+"  "+key+"\n")
            tar.addfile(info,BytesIO(contents))
    manifest={line.split(None,1)[1]:line.split(None,1)[0] for line in
              (folder/"sources.sha256").read_text().splitlines()}
    check(sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()==proof["inventory_sha256"],
          "source changed while packaging")
    proof.update(sources_manifest_sha256=archive(folder),archive_sha256=sha(folder/"src.tar.gz"))
    save(folder/"study.json",proof)
    return proof


def identity(folder):
    info=json.loads((folder/"study.json").read_bytes())
    check(info["protocol"]==PROTOCOL and info["ready_for_packaging"] and
          info["archive_sha256"]==sha(folder/"src.tar.gz") and info["sources_manifest_sha256"]==archive(folder)
          and info["assets"]==assets(),"unbound recipe, assets or source archive")
    return dict(study_sha256=sha(folder/"study.json"),sources_manifest_sha256=info["sources_manifest_sha256"],
                frame_budget=OBSERVATIONS,sim_tick_ns=TICK)


def verify(folder,*,installed=False):
    result=identity(folder)
    manifest={line.split(None,1)[1]:line.split(None,1)[0] for line in
              (folder/"sources.sha256").read_text().splitlines()}
    actual={k:sha(p) for p,k in listing(ROOT,ROOT/"instrumentation")}
    check(actual==manifest,"unpacked source tree different from study archive")
    if not installed:
        return result
    from ament_index_python.packages import get_package_prefix
    for name in PACKAGES:
        prefix=ROOT/"install"/name
        check(Path(get_package_prefix(name)).resolve()==prefix,"wrong installed prefix "+name)
        if name!="scout_sim":
            mod=Path(find_spec(name).origin).resolve()
            check(mod.is_relative_to(prefix),"wrong module "+name)
            for p in (ROOT/"src"/name/name).glob("*.py"):
                check(sha(p)==sha(mod.parent/p.name),"stale installed module "+str(p))
        for p in (ROOT/"src"/name/"launch").glob("*.py"):
            check(sha(p)==sha(prefix/"share"/name/"launch"/p.name),"stale launch file "+str(p))
    sim=ROOT/"install/scout_sim/lib"
    for script in ("execute_path.py","check_sweep.py","verify_sim.py"):
        check(sha(sim/"scout_sim"/script)==sha(ROOT/"src/scout_sim/scripts"/script),"stale "+script)
    install={str(p.relative_to(ROOT)):sha(p) for p in sorted((ROOT/"install").rglob("*"))
             if p.is_file() and "__pycache__" not in p.parts}
    check(install and not any((ROOT/k).is_symlink() for k in install if k.endswith(".py")),
          "study needs an isolated non-symlink install")
    result.update(install_sha256=sha256(json.dumps(install,sort_keys=True).encode()).hexdigest(),
                  plugin_sha256=sha(sim/"libscout_aede.so"))
    return result


def command(policy,folder):
    check(policy in ORDER,"unexpected study arm")
    return [*LAUNCH,"policy:="+policy,"record:="+str((folder/"audit.jsonl").resolve())]


if __name__=="__main__":
    cli=ArgumentParser(description=__doc__)
    p=cli.add_subparsers(dest="mode",required=True)
    for mode in ("inspect","freeze","verify","check-install"):
        c=p.add_parser(mode)
        if mode!="inspect":
            c.add_argument("study",type=Path)
        if mode in ("inspect","freeze"):
            c.add_argument("--root",type=Path,default=ROOT)
            c.add_argument("--tools",type=Path,default=ROOT/"evidence/sim/tunnel_120_capture")
    args=cli.parse_args()
    if args.mode=="inspect":
        out=inspect(args.root,args.tools)
    elif args.mode=="freeze":
        out=freeze(args.study,args.root,args.tools)
    else:
        out=verify(args.study,installed=args.mode=="check-install")
    print(json.dumps(out,allow_nan=False,indent=2))
