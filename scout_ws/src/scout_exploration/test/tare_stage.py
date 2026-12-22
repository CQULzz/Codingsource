"""Render a separate, named eight-file TARE adapter. Never launch or install it."""
from argparse import ArgumentParser
import ast
from hashlib import sha256
import json
from pathlib import Path
import sys
import tempfile

from capture_v3 import OLD, ROOT, WS, TEST, load_module, patch_once, check, sha
from tare_handoff import MODES

STUDY=ROOT/"tunnel120_v3_1"
BUILD=STUDY/"build_frozen"
TOOLS=BUILD/"instrumentation"
TARE=WS/"experiments/tare"


def file_set(mode):
    check(mode in MODES,"explicit adapter mode required")
    check(sha(STUDY/"study.json")=="eacd11bd60ff674ceb7ef1d58e413d10fb15d34389b289a59d10a840b7e714b3"
          and sha(STUDY/"sources.sha256")=="ba65c2b7d32c93610438080d7af2ed55664e66ac76eb01af9c5744277e88afed",
          "wrong shared study")
    base=json.loads((OLD/"tare_indoor.json").read_bytes())
    check(sha(OLD/"tare_indoor.json")=="0b89bbbc1532b0d9ced5185b33db4f1c6016d172c2ce026adf5b05f55f934ae7",
          "unbound adapter baseline")
    expected=base["tare"]["adapters"]
    check(len(expected)==8 and all(sha(TARE/k)==h for k,h in expected.items()),"original TARE adapter drift")
    pins={n:d for d,n in (r.split(None,1) for r in (STUDY/"sources.sha256").read_text().splitlines())}
    for path in ("instrumentation/stage_tare.py", TEST+"tunnel_wire.py"):
        check(sha(BUILD/path)==pins[path],"different reference "+path)
    data={k:(TARE/k).read_bytes() for k in expected}
    # Bind the exact legacy first-motion helper without importing the whole reader inside the runtime.
    wire=(BUILD/(TEST+"tunnel_wire.py")).read_text()
    functions=[f for f in ast.parse(wire).body if isinstance(f,ast.FunctionDef) and f.name=="first_motion"]
    check(len(functions)==1,"missing registered controller model")
    helper="import math\n"+ast.get_source_segment(wire,functions[0])+"\n"
    for dst,src in (("sim_bridge.py","tare_handoff.py"),("sim_live_check.py","tare_handoff_check.py")):
        addon=Path(__file__).with_name(src).read_text()
        addon=patch_once(addon,"from tunnel_wire import first_motion",helper)
        data[dst]+=("\n\n"+addon+"\n").encode()
    s=load_module(TOOLS/"stage_tare.py").render(TARE/"sim_planner.py").decode()
    s=patch_once(s,"from sim_bridge import SimBridge, TareEngine","from sim_bridge import SimBridge, make_engine")
    s=patch_once(s,"TareEngine(SimBridge(stream,native))","make_engine(SimBridge(stream,native),"+repr(mode)+")")
    s=patch_once(s,"source='live_aede',pid=os.getpid()","source='live_aede',dispatch="+repr(mode)+",pid=os.getpid()")
    data["sim_planner.py"]=s.encode()
    src=data["sim_live_check.py"].decode()
    src=patch_once(src,"    check_journal(received,plans,request['scene'])",
        "    check_journal(received,plans,request['scene'])\n"
        "    check(request['dispatch']=="+repr(mode)+",'unexpected dispatch experiment')\n"
        "    handoffs=verify_handoffs(plans,tr,request['dispatch'],native=native)")
    src=patch_once(src,"    return dict(scene=request['scene'],observations=N,",
                   "    return dict(handoffs=handoffs,scene=request['scene'],observations=N,")
    # Keep the original script entry point after the independent checker definition.
    mark=next(x for x in src.splitlines() if x.replace(" ","").startswith("if__name__=="))
    before,main=src.split(mark,1)
    entry,helpercode=main.split('"""Verify live dispatch proofs',1)
    data["sim_live_check.py"]=(before+'"""Verify live dispatch proofs'+helpercode+"\n"+mark+entry).encode()
    for k,b in data.items():
        compile(b,k,"exec")
    return data,base["tare"]


def stage(mode,dest):
    check(not dest.exists(),"never overwrite an existing adapter")
    data,prior=file_set(mode)
    folder=dest/"experiments/tare"
    folder.mkdir(parents=True)
    (dest/"COLCON_IGNORE").touch(exist_ok=False)
    for k,raw in data.items():
        with (folder/k).open("xb") as f:
            f.write(raw)
    sys.path.insert(0,str(TOOLS))
    ctl=load_module(TOOLS/"tare_control.py")
    actual=ctl.inspect(dest,"indoor")
    check({k:v for k,v in actual.items() if k!="adapters"}=={k:v for k,v in prior.items() if k!="adapters"}
          and set(actual["adapters"])==set(prior["adapters"]),"different scenario or assets")
    changed=[k for k,h in actual["adapters"].items() if h!=prior["adapters"][k]]
    check(set(changed)=={"sim_planner.py","sim_bridge.py","sim_live_check.py"},"unexpected TARE drift")
    audit=load_module(folder/"sim_live_check.py")
    check(callable(audit.verify_bridge) and callable(audit.verify_handoffs),"missing independent audit")
    result=dict(mode=mode,source_only=True,study_sha256=sha(STUDY/"study.json"),changed=changed,tare=actual,
                original_adapters=prior["adapters"],experiment_sha256={n:sha(Path(__file__).with_name(n)) for n in
                    ("tare_handoff.py","tare_handoff_check.py","tare_stage.py")})
    with (dest/"source.json").open("x") as f:
        print(json.dumps(result,indent=2,allow_nan=False),file=f)
    return result


if __name__=="__main__":
    cli=ArgumentParser(description=__doc__)
    cli.add_argument("mode",choices=MODES)
    cli.add_argument("--stage",type=Path)
    args=cli.parse_args()
    if args.stage:
        d=args.stage.resolve()
        check(d.parent==ROOT and d.name.startswith("tare_v31b_") and not args.stage.is_symlink(),
              "new isolated adapter folder required")
        out=stage(args.mode,d)
    else:
        with tempfile.TemporaryDirectory(prefix="tare_contract_") as temp:
            out=stage(args.mode,Path(temp)/"preflight")
    print(json.dumps(out,allow_nan=False,indent=2))
