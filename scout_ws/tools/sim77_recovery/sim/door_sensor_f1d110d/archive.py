"""Keep bulky evidence and live feedback on the approved volume, and only small summaries here."""
from pathlib import Path
import json
import re
import shutil

HERE=Path(__file__).resolve().parent
DATA=Path('/mnt/data/scout_research_20261219')
DEFAULT=DATA/'sim77'
KEEP=('installed.json','cmd.json','launch_args.txt','sources.json','released.json','release_check_error.txt',
      'result.json','sweep.json','controller.json','integrity.json','verdict.json','gate_review.json',
      'first_rejection.json','history.json','comparison.json','passage.json','continuous_overlap.json',
      'finite_overlap.json','execution_cost.json','decisions.json','decision_window.json','observed_probes.json','wire.json','wire_review.json','wire_error.txt')


def output_parent(value):
    root=Path(value)
    if (not DATA.is_dir() or DATA.resolve()!=DATA or root.parent!=DATA or root.resolve()!=root
            or not re.fullmatch('sim77(?:_[A-Za-z0-9]+)?',root.name)):
        raise ValueError('Select a dedicated sim77 subdirectory of '+str(DATA))
    if shutil.disk_usage(DATA).free<2*2**30:
        raise ValueError('Insufficient free disk space')
    return root


def candidates(root,label):
    if not re.fullmatch('sensor[0-9A-Za-z]+',label):
        raise ValueError('Expected sensor and an unused alphanumeric suffix')
    root=output_parent(root)
    tag='indoor_door_'+label
    return root/tag,root/(tag+'.runner'),HERE.parent/tag


def small_file(path,raw):
    if path.is_file() and path.read_bytes()==raw:
        return
    with path.open('xb') as handle:
        handle.write(raw)


def record_paths(dst,run,small):
    info=dict(archive=str(dst),work=str(run),mesh=str(run/'feedback/gazebo_mesh.f64'),
              trial=dst.name,reference='indoor_door_probe01',domain=77,source_snapshot=str(HERE/'frozen.json'))
    raw=(json.dumps(info,indent=2)+'\n').encode()
    for folder in (small,dst):
        small_file(folder/'location.json',raw)


def mirror(folder):
    dst=Path(folder).resolve(strict=True)
    a,b,small=candidates(dst.parent,dst.name.removeprefix('indoor_door_'))
    if dst!=a or not small.is_dir() or small.resolve()!=small:
        raise ValueError('Missing or mismatched simulation receipt directory')
    loc=json.loads((small/'location.json').read_text())
    if loc['archive']!=str(dst) or loc['work']!=str(b):
        raise ValueError('Incorrect output location')
    for name in KEEP:
        src=dst/name
        if src.is_file() and src.stat().st_size<1024*1024:
            small_file(small/name,src.read_bytes())


if __name__=='__main__':
    import sys
    mirror(sys.argv[1])
