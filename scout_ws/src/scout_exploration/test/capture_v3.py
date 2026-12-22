"""Stage a new, source-only registration from the immutable Tunnel reference.

No ROS, installation or run. The previous experiment remains readable by its
own scorer. Only the new experiment requires the two independent raw archives.
"""
from argparse import ArgumentParser
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
from importlib.util import spec_from_file_location, module_from_spec

from compare_closed_loop import check, archive, sha

WS = Path(__file__).resolve().parents[3]
ROOT = WS/"evidence/exploration"
OLD = ROOT/"tunnel120_study"
TOOLS = WS/"evidence/sim/capture_v3_1"
TEST = "src/scout_exploration/test/"
NAV = "src/scout_navigation/scout_navigation/"
SINK = NAV+"planner_sink.py"
JOURNAL = NAV+"trial_order.py"
BASE = {"study.json":"8033e80c83f5cf2ab0450ec011aee0b1b003a287966c2a01e865ac26964e88fe",
        "sources.sha256":"56a1536273c7e44b7013bfde9ab77e7763ea64742345e87d6fc3e78c3e4cb1ac",
        "src.tar.gz":"adacf3d52a37e322af0642d407dceac54e7afd152865080033b60666f8b9b6ee"}
PERCEPTION = "src/scout_perception/scout_perception/node.py"
CONTRACT = dict(version="3.1",ht_publisher_depth=8,receiver_depth=24,latency_warning_only=True,observation_sources=["rejection_cdr","consumer_cdr"],
                independent_decoding=True,matching_raw_sha256=True,patch_missing=False,
                require_both_complete=True,receiver_channels=6,queue_capacity=8,
                max_enqueue_ns=100000000,max_queue_ns=3000000000)


def load_module(path):
    spec=spec_from_file_location("registered_"+path.stem,path)
    lib=module_from_spec(spec)
    spec.loader.exec_module(lib)
    return lib


def patch_once(data,before,after):
    check(data.count(before)==1,"wrong source for overlay "+before[:72])
    return data.replace(before,after)


def readers(files):
    """The installed, frozen readers require the v3 seal unconditionally."""
    for name in ("consumer_archive","test_consumer_archive"):
        files[TEST+name+".py"]=(WS/(TEST+name+".py")).read_bytes()
    for name in ("tunnel_compare","indoor391_compare"):
        key=TEST+name+".py"
        data=files[key].decode()
        data=patch_once(data,"from argparse import ArgumentParser",
                        "from argparse import ArgumentParser\nfrom consumer_archive import audit_consumer")
        if name=="tunnel_compare":
            data=patch_once(data,'        seal=read(feedback/"seal.json")',
                '        seal=read(feedback/"seal.json")\n'
                '        report["consumer_archive"]=audit_consumer(folder,track,instrument,seal)')
        else:
            data=patch_once(data,'    seal=read(fb/"seal.json")',
                '    seal=read(fb/"seal.json")\n    joined=audit_consumer(folder,track,ht,seal)')
            data=patch_once(data,'    return dict(policy=policy,controller=details,closure=closure,',
                            '    return dict(policy=policy,controller=details,consumer_archive=joined,closure=closure,')
            data=patch_once(data,'from argparse import ArgumentParser','from argparse import ArgumentParser\nfrom zipfile import BadZipFile')
            data=patch_once(data,'except (OSError,ValueError,KeyError,TypeError,AssertionError,IndexError) as exc:',
                            'except (OSError,ValueError,KeyError,TypeError,AssertionError,IndexError,BadZipFile) as exc:')
        files[key]=data.encode()
    key=TEST+"tunnel_study.py"
    data=files[key].decode()
    data=patch_once(data,'test_tunnel_compare test_tunnel_metrics',
                    'consumer_archive test_consumer_archive test_tunnel_compare test_tunnel_metrics')
    data=patch_once(data,'    check(not (root/journal).exists()',
        '    overlay["'+SINK+'"]=(tools/"planner_sink.py").read_bytes()\n'
        '    overlay["'+PERCEPTION+'"]=render("stage_perception","'+PERCEPTION+'")\n'
        '    check(not (root/journal).exists()')
    data=patch_once(data,'    check(info["protocol"]==PROTOCOL and info["ready_for_packaging"] and',
        '    check(info["capture"]=='+repr(CONTRACT)+', "wrong capture contract")\n'
        '    check(info["protocol"]==PROTOCOL and info["ready_for_packaging"] and')
    data=patch_once(data,'    return dict(protocol=PROTOCOL,assets=assets(),files=len(inventory),missing=missing,',
        '    return dict(protocol=PROTOCOL,capture='+repr(CONTRACT)+',assets=assets(),files=len(inventory),missing=missing,')
    data=patch_once(data,'for k in (plan,controller)}','for k in (plan,controller,"'+PERCEPTION+'")}')
    files[key]=data.encode()


def sources():
    check(all(sha(OLD/name)==digest for name,digest in BASE.items())
          and archive(OLD)==BASE["sources.sha256"],"parent registration mismatch")
    spec=json.loads((OLD/"study.json").read_bytes())
    with tarfile.open(OLD/"src.tar.gz") as t:
        parent={item.name:t.extractfile(item).read() for item in t}
    files={k:v for k,v in parent.items() if k.startswith("src/")}
    for p in sorted(TOOLS.rglob("*")):
        if p.is_file() and p.suffix in (".py",".bash",".sh",".md") and "__pycache__" not in p.parts:
            check(not p.is_symlink() and p.stat().st_size<500000,"unexpected instrument")
            files["instrumentation/"+str(p.relative_to(TOOLS))]=p.read_bytes()
    for module, path in (("stage_planner", NAV+"node.py"),("stage","src/scout_sim/scripts/execute_path.py")):
        # Both hooks take the original, pre-instrumentation bytes. Require the exact registered inputs.
        source=WS/path
        check(sha(source)==spec["base"][path],"changed input to "+module)
        files[path]=load_module(TOOLS/(module+".py")).render(source)
    files[JOURNAL]=files["instrumentation/trial_order.py"]
    files[SINK]=files["instrumentation/planner_sink.py"]
    check(b"SCOUT_CONSUMER_DIR" in files["instrumentation/supervisor.py"]
          and b"verify_consumer(root,count,frames)" in files["instrumentation/supervisor.py"]
          and b"self.archive.push(ns,grid,odom)" in files[JOURNAL]
          and b"self.archive.finish()" in files[JOURNAL], "missing consumer hooks")
    path=OLD/"build_frozen"/PERCEPTION
    check(sha256(files[PERCEPTION]).hexdigest()==sha(path),"different perception reference")
    files[PERCEPTION]=load_module(TOOLS/"stage_perception.py").render(path)
    check(b"if self.source=='sim' or (self.source=='bag' and self.sync_nav)" in files[PERCEPTION]
          and b"depth=24" in files["instrumentation/supervisor.py"]
          and b"timing_warning_versions" in files[SINK],"unreviewed transport changes")
    sim=json.loads((ROOT/"capture_v3_1/staged_v31.json").read_bytes())
    check(sim["tools"]=={k.split("/",1)[1]:sha256(v).hexdigest() for k,v in files.items()
                         if k.startswith("instrumentation/")} and
          sim["staged_planner"]==sha256(files[NAV+"node.py"]).hexdigest() and
          sim["original_lock"]==str(WS/"evidence/tare/.domain81.lock"),"unconfirmed simulation source list")
    readers(files)
    for key,data in files.items():
        if key.endswith(".py"):
            compile(data,key,"exec")
    def manifest(seq):
        return {key:sha256(data).hexdigest() for key,data in sorted(seq.items())}
    prior, current = manifest(parent),manifest(files)
    changed={k:dict(before=prior.get(k),after=current.get(k)) for k in sorted(set(prior)|set(current))
             if prior.get(k)!=current.get(k)}
    runtime=[k for k in changed if k.startswith("src/") and "/test/" not in k]
    check(set(runtime)=={NAV+"node.py",JOURNAL,SINK,PERCEPTION},
          "unexpected application or controller drift")
    check(all(not k.startswith("src/") or k in current for k in prior),"lost registered source")
    return files,spec,dict(parent_sha256=BASE,unchanged_files=sum(current.get(k)==v for k,v in prior.items()),
         capture=CONTRACT,policies=spec["protocol"]["order"],observations=spec["protocol"]["observations"],
         runtime_delta=runtime,files=current,changed=changed)


def stage(folder):
    files,base,changes=sources()
    base["base"][PERCEPTION]=changes["changed"][PERCEPTION]["before"]
    folder.mkdir(parents=True,exist_ok=False)
    # Stable headers allow byte comparisons across two independent source-only rehearsals.
    import gzip
    with (folder/"sources.sha256").open("x") as manifest,(folder/"src.tar.gz").open("xb") as out:
        with gzip.GzipFile(filename="",mode="wb",fileobj=out,mtime=0) as compressed:
            with tarfile.open(fileobj=compressed,mode="w") as t:
                for key,data in sorted(files.items()):
                    check(not Path(key).is_absolute() and ".." not in Path(key).parts,"bad source name")
                    item=tarfile.TarInfo(key)
                    item.mode=0o755 if key.endswith(("execute_path.py","check_sweep.py","verify_sim.py",".bash",".sh")) else 0o644
                    item.size=len(data)
                    t.addfile(item,BytesIO(data))
                    manifest.write(changes["files"][key]+"  "+key+"\n")
    spec=dict(base,capture=CONTRACT,files=len(files),sources_manifest_sha256=archive(folder),
              archive_sha256=sha(folder/"src.tar.gz"),
              inventory_sha256=sha256(json.dumps(changes["files"],sort_keys=True).encode()).hexdigest(),
              parent_study_sha256=BASE["study.json"])
    for name,data in (("study.json",spec),("changes.json",changes)):
        with (folder/name).open("x") as f:
            print(json.dumps(data,indent=2,allow_nan=False),file=f)
    build=folder/"build_frozen"
    with tarfile.open(folder/"src.tar.gz") as t:
        for item in t:
            path=build/item.name
            check(item.isfile() and path.resolve().is_relative_to(build),"bad package member")
            path.parent.mkdir(parents=True,exist_ok=True)
            with path.open("xb") as f:
                f.write(t.extractfile(item).read())
            path.chmod(item.mode)
    command=[sys.executable,"-B",str(build/(TEST+"tunnel_study.py")),"verify",str(folder)]
    result=json.loads(subprocess.check_output(command))
    check(spec["protocol"]==base["protocol"] and result["study_sha256"]==sha(folder/"study.json")
          and result["frame_budget"]==1201 and result["sim_tick_ns"]==100000000,"staged identity")
    return dict(source_only=True,identity=result,archive=spec["archive_sha256"],changed=list(changes["changed"]),
                runtime_delta=changes["runtime_delta"],files=len(files),changes_sha256=sha(folder/"changes.json"))


if __name__=="__main__":
    cli=ArgumentParser(description=__doc__)
    cli.add_argument("mode",choices=("inspect","rehearse","freeze"))
    cli.add_argument("--output",type=Path)
    args=cli.parse_args()
    if args.mode=="inspect":
        data=sources()[2]
    elif args.mode=="freeze":
        check(args.output and args.output.resolve().parent==ROOT and args.output.name.startswith("tunnel120_v3_1")
              and not args.output.is_symlink(),"use a new independent registration folder")
        data=stage(args.output.resolve())
    else:
        with tempfile.TemporaryDirectory(prefix="scout_capture_check_") as temp:
            data=stage(Path(temp)/"rehearsal")
    print(json.dumps(data,indent=2,allow_nan=False))
