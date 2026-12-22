#!/usr/bin/env python3
"""Restore only pinned source files. No ROS, build, process control or trial data."""
from argparse import ArgumentParser
import hashlib
import json
from pathlib import Path
import re

KIT=Path(__file__).resolve().parent


def inventory(folder,manifest):
    files={}
    for line in manifest.read_text().splitlines():
        digest,name=line.split('  ',1)
        parts=Path(name).parts
        if (not re.fullmatch('[0-9a-f]{64}',digest) or not parts or Path(name).is_absolute()
            or '..' in parts or name in files or str(Path(name))!=name
            or Path(name).suffix not in ('.py','.bash','.md')):
            raise ValueError(f'Unrecognized source record {name}')
        p=folder/name
        if p.resolve()!=p or not p.is_file():
            raise FileNotFoundError(f'Missing or linked source {p}')
        data=p.read_bytes()
        if hashlib.sha256(data).hexdigest()!=digest:
            raise ValueError(f'Changed source {p}')
        files[name]=data
    return files


def restore(kit,shared,workspace,install=False,source_only=False):
    files=inventory(kit/'sim',kit/'sources.sha256')
    reuse=inventory(shared,kit/'shared.sha256')
    expected={p.relative_to(kit/'sim').as_posix() for p in (kit/'sim').rglob('*') if p.is_file()}
    if set(files)!=expected or len(files)!=43 or len(reuse)!=14 or set(files)&set(reuse):
        raise ValueError('Unexpected capture, historical or shared source set')
    if sum(name.startswith('tunnel_120_capture/') for name in files)!=17:
        raise ValueError('Incorrect frozen instrumentation count')
    files.update(reuse)
    result=dict(new_sources=len(files)-len(reuse),shared_sources=len(reuse),checked=0,copied=0)
    if source_only:
        return result
    base=workspace/'evidence/sim'
    pending=[]
    for k,data in files.items():
        dst=base/k
        if dst.resolve()!=dst or dst.is_symlink():
            raise ValueError(f'Symlink in destination {dst}')
        for ancestor in (dst.parent,base,base.parent):
            if ancestor.exists() and not ancestor.is_dir():
                raise FileExistsError(ancestor)
        if dst.exists():
            if not dst.is_file() or dst.read_bytes()!=data:
                raise FileExistsError(f'Local source differs at {dst}. Nothing copied.')
            result['checked']+=1
        else:
            pending.append((dst,data))
    if pending and not install:
        raise FileNotFoundError(f'{len(pending)} sources missing. Use --install for missing files only.')
    for p,b in pending:
        p.parent.mkdir(parents=True,exist_ok=True)
        with p.open('xb') as f:
            f.write(b)
        result['copied']+=1
    return result


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--sources-only',action='store_true',help='Check the source tree without trial data')
    mode.add_argument('--install',action='store_true',help='Populate missing evidence/sim source files only')
    args=parser.parse_args()
    if KIT.parent.name!='tools':
        raise RuntimeError('Use the reviewed copy under scout_ws/tools')
    print(json.dumps(restore(KIT,KIT.parent/'door_recovery/sim',KIT.parents[1],
                             args.install,args.sources_only),indent=2))
