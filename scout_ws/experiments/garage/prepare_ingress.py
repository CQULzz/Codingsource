#!/usr/bin/env python3
"""Prepare or check the second, isolated two-direction Garage ingress study.

This command never launches a node. The optional extra recorder is a separate
read-only participant. No change is made to the first study, workspace or index.
"""
import argparse
import difflib
import json
from pathlib import Path
import shlex

from check_protocol import EVIDENCE, HERE, WS, check, deployed, digest, private_shell, require, verify_overlay
from study_release import exclusive_json

BASE=EVIDENCE/'probe_protocol_01'
CANDIDATE=WS/'evidence/navigation/grade_candidate/stable'
KEY='src/scout_navigation/scout_navigation/engine.py'
OLD='84e3a665a8ac843c40c4f9625f4e04d31eb8439529aa36f56c37ca03c2c08a41'
NEW='c6cd4d60f500d9e595ea99c30be6ac277901c906485df174351c5f1ac5d332f0'
PATCH='321ebcd4e2044ef13d4f5469859884431e6d08f4021faa59c30c897a5b9d82a9'


def read(path):
    return json.loads(path.read_bytes())


def prepare(folder):
    frozen=BASE/'pinned'
    verify_overlay(frozen,False)
    manifest=read(BASE/'manifest.json')
    require(check(BASE,frozen)==manifest,'baseline drift')
    source=deployed(KEY,frozen)
    candidate=CANDIDATE/'engine.py'
    patch=CANDIDATE/'ingress.patch'
    require(digest(source)==OLD and digest(candidate)==NEW and digest(patch)==PATCH,
            'wrong ingress revision')
    diff=''.join(difflib.unified_diff(source.read_text().splitlines(keepends=True),
                                      candidate.read_text().splitlines(keepends=True),
                                      'a/scout_navigation/engine.py','b/scout_navigation/engine.py'))
    require(diff==patch.read_text(),'candidate differs from accepted patch')
    overlay=folder/'pinned'
    if not folder.exists():
        require(folder.parent==EVIDENCE,'private directory must be inside Garage evidence')
        overlay.mkdir(parents=True,exist_ok=False)
        for name in read(frozen/'identity.json')['files']:
            target=overlay/name
            target.parent.mkdir(exist_ok=True)
            with target.open('xb') as out:
                out.write((candidate if target==deployed(KEY,overlay) else frozen/name).read_bytes())
        script=private_shell().replace('check_protocol.py" "$protocol" --pinned --imports',
                                       'prepare_ingress.py" "$protocol" --imports --sealed')
        require('prepare_ingress.py' in script,'wrong launch guard')
        (overlay/'run.sh').write_text(script)
    actual = {str(p.relative_to(overlay)):digest(p) for p in overlay.glob('scout_*/*') if p.is_file()}
    expected = read(frozen/'identity.json')['files']
    expected['scout_navigation/engine.py']=NEW
    require(actual==expected,'unintended Python module change')
    expected = dict(manifest['runtime_files_sha256'])
    expected[KEY]=NEW
    checked = {k:digest(deployed(k,overlay)) for k in expected}
    require(checked==expected and len(checked)==47,'unintended deployed code change')
    changed = [k for k in checked if manifest['runtime_files_sha256'][k]!=checked[k]]
    require(changed==[KEY],'not an isolated ingress change')
    proposed = {}
    for d in ('down','up'):
        original=read(BASE/(d+'_probe.json'))
        trial=read(BASE/'four_arm_plan.json')['arms'][1 if d=='down' else 3]
        name=f'grade10_{d}_ingress_01'
        args=shlex.split(trial['command'])
        args[args.index('GARAGE_RUN_NAME='+trial['run'])]='GARAGE_RUN_NAME='+name
        args[args.index(str((frozen/'run.sh').relative_to(WS)))]=str((overlay/'run.sh').relative_to(WS))
        require(args[-1]=='prefix_profile:=probe' and args[-2]=='max_frames:=320','changed study limits')
        proposed[d]=dict(run=name,command=shlex.join(args),arguments=original['arguments'],
                         planner_parameters=original['planner_parameters'])
    return dict(protocol_sha256=digest(BASE/'manifest.json'),pinned_revision=read(frozen/'identity.json')['revision'],
                changed_files=changed,patch_sha256=PATCH,old_engine_sha256=OLD,new_engine_sha256=NEW,
                assets_sha256=manifest['assets_sha256'],launcher_sha256=digest(overlay/'run.sh'),
                runtime_sha256={str(deployed(k,overlay).relative_to(WS)):v for k,v in checked.items()},
                proposed=proposed,mapper_sha256=actual['scout_perception/mapper.json'])


def verify(folder, imports=False, sealed=False):
    overlay=folder/'pinned'
    info=prepare(folder)
    if imports:
        from importlib.util import find_spec
        for pkg in ('scout_navigation','scout_perception','scout_bringup'):
            require(Path(find_spec(pkg).origin).resolve()==overlay/pkg/'__init__.py','wrong module '+pkg)
    if sealed:
        require(read(BASE/'released.json')['GPU_use_released'] is True,'previous study is not closed')
        require(read(folder/'preflight.json')==preflight(folder,info),'sealed preflight drift')
    return info


def preflight(folder, info):
    results={}
    for d in ('down','up'):
        before=read(BASE/(d+'_probe.json'))
        now=read(folder/(d+'_probe.json'))
        require(now==dict(before,source_sha256=info['runtime_sha256']),
                f'changed configuration besides engine in {d}')
        results[d]=digest(folder/(d+'_probe.json'))
    observer=HERE/'capture_ingress.py'
    require(observer.is_file(),'missing read-only recorder')
    return dict(protocol=info,prepared_sha256=results,observer_sha256=digest(observer),
                guard_sha256=digest(Path(__file__)),baseline_release_sha256=digest(BASE/'released.json'),
                scope='CPU preparation only. In addition to one modified planner module, a read-only '
                      'recorder is intended to collect raw CDR from five existing topics at v167 through v173. '
                      'No route, command, score or sensor feedback has been generated during preparation.')


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('--imports',action='store_true')
    choice=cli.add_mutually_exclusive_group()
    choice.add_argument('--seal',action='store_true')
    choice.add_argument('--sealed',action='store_true')
    args=cli.parse_args()
    folder=args.folder.resolve()
    data=verify(folder,args.imports,args.sealed)
    if args.seal:
        require(read(BASE/'released.json')['GPU_use_released'] is True,'previous study is not closed')
        exclusive_json(folder/'preflight.json',preflight(folder,data))
    print(json.dumps(dict(changed=data['changed_files'],arms=list(data['proposed']),
                          source_files=len(data['runtime_sha256']),engine_sha256=data['new_engine_sha256'],
                          sealed=args.sealed or args.seal),indent=2))
