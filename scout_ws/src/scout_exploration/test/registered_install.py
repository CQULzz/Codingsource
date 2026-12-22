"""Check the runtime references before packaging. Read-only except explicit 'bind'."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

from tunnel_study import ROOT, PACKAGES, listing, check, identity, save, sha
from indoor391_compare import PROTOCOL, SCOUT, SETTINGS, N, MESH

COMMON="a18a82753fec53a3d133c39ec1d137037f6a0dbe"
NAV="8429d33f83f33af18fa243dbb25cc006afff216a"
HOOK="src/scout_exploration/scout_exploration/study_record.py"
TOOLS=ROOT/"evidence/sim/tunnel_120_capture"


def git(*args):
    return subprocess.check_output(["git",*args],cwd=ROOT)


def runtime(name):
    p=Path(name)
    return p.parts[0]=="src" and p.parts[1] in PACKAGES and "test" not in p.parts and p.suffix!=".md"


def preflight():
    """Read tracked reference bytes directly. No checkout or Git index writes."""
    sys.path.insert(0,str(TOOLS))
    import indoor391, tare_control
    current={name:sha(p) for p,name in listing(ROOT,TOOLS) if runtime(name)}
    check(git("rev-parse",COMMON).decode().strip()==COMMON and git("rev-parse",NAV).decode().strip()==NAV,
          "reference revisions")
    ref=[name for name in git("ls-tree","-r","--name-only",COMMON,"--","src").decode().splitlines()
         if runtime(name)]
    check(set(ref)|{HOOK}==set(current),"different runtime module set")
    for name in ref:
        check(current[name]==sha256(git("show",COMMON+":"+name)).hexdigest(),"different runtime module "+name)
        if name.startswith("src/scout_navigation/"):
            check(current[name]==sha256(git("show",NAV+":"+name)).hexdigest(),"different navigation "+name)
    tare=tare_control.inspect(ROOT,"indoor")
    check(tare==json.loads((TOOLS/"tare_indoor_rev2.json").read_bytes()),"adapter or Indoor asset drift")
    check(indoor391.LAUNCH==SETTINGS and indoor391.POLICY==SCOUT and indoor391.COUNT==N
          and indoor391.MESH==MESH and tare["observations"]==N and len(tare["adapters"])==8,
          "different Indoor study")
    check((ROOT/"evidence/tare/.domain81.lock").is_file(),"missing original upstream lock")
    return dict(common=COMMON,navigation=NAV,runtime=current,hook=HOOK,protocol=PROTOCOL,tare=tare)


def bind(study):
    report=preflight()
    build=json.loads((study/"checked.json").read_bytes())
    spec=json.loads((study/"study.json").read_bytes())
    check(all(build[k]==v for k,v in identity(study).items()) and build["plugin_sha256"]==
          sha(study/"build_frozen/install/scout_sim/lib/libscout_aede.so"),"wrong checked installation")
    source={n:d for d,n in (line.split(None,1) for line in (study/"sources.sha256").read_text().splitlines())}
    check(all(spec["base"].get(k,source[k])==h for k,h in report["runtime"].items()),
          "runtime is unrelated to signed sources")
    for p,k in listing(ROOT,TOOLS):
        if k.startswith("instrumentation/"):
            check(source[k]==sha(p),"changed collection script "+k)
    report.update(checked=build,overlays={k:source[k] for k in (*spec["base"],
                   "src/scout_navigation/scout_navigation/trial_order.py")})
    save(study/"tare_indoor.json",report)
    return dict(checked=build,indoor_manifest_sha256=sha(study/"tare_indoor.json"),
                runtime_modules=len(report["runtime"]),tare_adapters=len(report["tare"]["adapters"]))


if __name__=="__main__":
    p=ArgumentParser(description=__doc__)
    p.add_argument("action",choices=["inspect","bind"])
    p.add_argument("--study",type=Path)
    opt=p.parse_args()
    if opt.action=="bind":
        check(opt.study,"study path required")
        result=bind(opt.study.resolve())
    else:
        result=preflight()
    print(json.dumps(result,indent=2,allow_nan=False))
