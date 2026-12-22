#!/usr/bin/env python3
"""Pin or recheck the four offline Garage launch preparations, without launching them."""
import argparse
import getpass
import gzip
import hashlib
import json
from pathlib import Path
import shlex
import subprocess


HERE = Path(__file__).resolve().parent
WS = HERE.parents[1]
EVIDENCE = WS/'evidence/garage'
ARCHIVE = Path('/mnt/data/lzz/Scout_project/home/lzz')
SCENARIO = ARCHIVE/'Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env/qcap_in_q2/scenario'
GARAGE = ARCHIVE/'TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh/garage'
ASSETS = dict(garage_dae=GARAGE/'meshes/garage.dae', scout_world=SCENARIO/'scout.world',
              rays=SCENARIO/'rays.bin')
EXTRAS = dict(garage_sdf=GARAGE/'model.sdf', scenario_setup=SCENARIO/'setup.json',
              weights=ARCHIVE/'ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth',
              perception_launch=WS/'install/scout_perception/share/scout_perception/launch/perception.launch.py',
              checker=HERE/'check_direction_launch.py', default_checker=HERE/'check_display.py')
DIRECTIONS = ('down', 'up')
PROFILES = ('progress', 'probe')


def require(condition, description):
    if not condition:
        raise ValueError(description)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def mismatch(a, b):
    return sorted(k for k in a.keys() | b.keys() if k not in a or k not in b or a[k] != b[k])


def command(direction, args):
    opts = ['spawn_xyz', 'spawn_yaw', 'goal', 'direction_audit', 'max_frames', 'prefix_profile']
    return shlex.join(['env', '-i', f'HOME={Path.home()}', f'USER={getpass.getuser()}', 'PATH=/usr/local/bin:/usr/bin:/bin',
                       'LANG=C.UTF-8', f'GARAGE_RUN_NAME=grade10_{direction}_probe_01',
                       'experiments/garage/run.sh', 'navigation', 'slope'] +
                      [f'{k}:={args[k]}' for k in opts])


PACKAGES = ('scout_navigation', 'scout_perception', 'scout_bringup')


def deployed(name, overlay):
    path = Path(name)
    if overlay and len(path.parts)==4 and path.parts[0]=='src' and path.parts[1] in PACKAGES:
        require(path.parts[1]==path.parts[2], 'unexpected package structure')
        return overlay/path.parts[2]/path.name
    return WS/path


def private_shell():
    # Use the normal runner, changing only the location of this private copy
    # and putting the pinned packages before the editable installation.
    script = (HERE/'run.sh').read_text()
    original = 'here="$(cd "$(dirname "$0")" && pwd)"'
    setup = 'source install/setup.bash'
    require(script.count(original)==script.count(setup)==1, 'unrecognized run.sh')
    return script.replace(original, '''protocol="$(cd "$(dirname "$0")/.." && pwd)"
here="$(cd "$protocol/../../../experiments/garage" && pwd)"''').replace(setup, setup+'''
export PYTHONPATH="$protocol/pinned:$PYTHONPATH"
python3 -B "$here/check_protocol.py" "$protocol" --pinned --imports''')


def export(folder, revision):
    revision = subprocess.check_output(['git','rev-parse','--verify',revision+'^{commit}'],cwd=WS,text=True).strip()
    root = folder/'pinned'
    manifest = json.loads((folder/'manifest.json').read_bytes())
    expected = dict(manifest['runtime_files_sha256'])
    expected['src/scout_perception/scout_perception/mapper.json'] = (
        '00dc38c5c963f14606a64afd436822d97adac7065105d8cfd89ea34bf98d7e63')
    files = {}
    for name, sha in expected.items():
        if name.endswith('.so'):
            require(digest(WS/name)==sha, 'plugin changed')
            continue
        blob = subprocess.check_output(['git','show',revision+':'+name],cwd=WS)
        require(hashlib.sha256(blob).hexdigest()==sha, 'commit differs from preflight: '+name)
        target = deployed(name,root)
        if target.is_relative_to(root):
            files[target] = blob
        else:
            require(digest(target)==sha,'non-overlay file changed: '+name)
    root.mkdir(exist_ok=False)
    for target,blob in files.items():
        target.parent.mkdir(exist_ok=True)
        with target.open('xb') as stream:
            stream.write(blob)
    (root/'run.sh').write_text(private_shell())
    data = dict(revision=revision, source_manifest_sha256=digest(folder/'manifest.json'),
                files={str(f.relative_to(root)):digest(f) for f in sorted(files)},
                launcher_sha256=digest(root/'run.sh'))
    (root/'identity.json').write_text(json.dumps(data,indent=2)+'\n')


def verify_overlay(root, imports):
    identity = json.loads((root/'identity.json').read_bytes())
    require(digest(root.parent/'manifest.json')==identity['source_manifest_sha256'] and
            digest(root/'run.sh')==identity['launcher_sha256'] and
            (root/'run.sh').read_text()==private_shell(), 'changed private launch script')
    actual = {str(f.relative_to(root)):digest(f) for pkg in PACKAGES for f in (root/pkg).iterdir() if f.is_file()}
    require(actual==identity['files'] and actual['scout_perception/mapper.json']==
            '00dc38c5c963f14606a64afd436822d97adac7065105d8cfd89ea34bf98d7e63', 'overlay file drift')
    if imports:
        from importlib.util import find_spec
        for pkg in PACKAGES:
            require(Path(find_spec(pkg).origin).resolve()==root/pkg/'__init__.py', 'unexpected import: '+pkg)


def check(folder, overlay=None):
    paths = {f'{d}_{p}': folder/f'{d}_{p}.json' for d in DIRECTIONS for p in PROFILES}
    cases = {name:json.loads(path.read_bytes()) for name, path in paths.items()}
    first = cases['down_progress']
    sources = first['source_sha256']
    active = {name:digest(deployed(name,overlay)) for name in sources}
    require(active == sources, f'workspace drift: {mismatch(active, sources)}')
    for pkg in PACKAGES:
        directory = overlay/pkg if overlay else WS/'src'/pkg/pkg
        modules = (f'src/{pkg}/{pkg}/{p.name}' for p in directory.glob('*.py'))
        missing = [f for f in modules if f not in sources]
        require(not missing, f'unregistered modules: {missing}')
    assets = {k:digest(path) for k,path in ASSETS.items()}
    extras = {k:digest(path) for k,path in EXTRAS.items()}
    require(EXTRAS['perception_launch'].resolve() ==
            (WS/'src/scout_perception/launch/perception.launch.py').resolve(), 'unexpected perception overlay')
    paths.update(default_display=folder/'default_display.json',
                 previous_pair=EVIDENCE/'pair10_frozen/manifest.json',
                 previous_report=EVIDENCE/'pair10_report.json')
    baseline = json.loads(paths['previous_pair'].read_bytes())
    require(baseline['recorded_assets'] == assets, 'different assets from original arms')
    display = json.loads(paths['default_display'].read_bytes())
    require(display['ok'] and display['second_session_rejected'] and display['domain'] == 79 and
            display['private_loopback'] and display['frames'] == 91 and display['mesh_poses'] == 1183 and
            display['navigation_sha256'] == digest(EVIDENCE/'main_entry_20261219_011246/navigation.jsonl') and
            display['implementation_sha256'].items() <= sources.items() and
            assets.items() <= display['assets_sha256'].items(), 'display regression')
    cdrs = first['real_cdr_checks']
    for run, items in cdrs.items():
        for item in items:
            raw = gzip.decompress((EVIDENCE/run/f"ht_{item['stamp_ns']}.cdr.gz").read_bytes())
            require(hashlib.sha256(raw).hexdigest() == item['ht_sha256'], 'retained CDR changed')
    commands = {}
    for d in DIRECTIONS:
        old = EVIDENCE/f'grade10_{d}_01/run.json'
        paths[d+'_original'] = old
        original = json.loads(old.read_bytes())
        for p in PROFILES:
            case = cases[d+'_'+p]
            args = case['arguments']
            require(case['ok'] and case['domain'] == 79 and case['direction'] == d and
                    case['source_sha256'] == active and case['assets_sha256'] == assets and
                    case['real_cdr_checks'] == cdrs and case['fixed_start_prior_cells'] == 17393 and
                    case['shared_segments_excluding_both_start_disks'] == 64 and case['swept_cells'] == 494,
                    f'inconsistent preparation: {d} {p}')
            require(args == dict(original['arguments'], prefix_profile=p) and
                    case['planner_parameters'] == dict(mode='navigation', frame_id='map', policy='pair',
                        sim_prior=True, use_sim_time=True, goal_topic='/goal_pose', prefix_profile=p,
                        default_goal=args['goal']), f'planner/fixture mismatch: {d} {p}')
        commands[d] = command(d, cases[d+'_probe']['arguments'])
    for p in PROFILES:
        a,b = (cases[d+'_'+p] for d in DIRECTIONS)
        require(mismatch(a['arguments'],b['arguments']) == ['goal','spawn_xyz','spawn_yaw'] and
                mismatch(a['planner_parameters'],b['planner_parameters']) == ['default_goal'],
                'direction mismatch')
    previous = baseline['frozen_navigation_modules']
    current = {Path(k).name:v for k,v in sources.items() if k.startswith('src/scout_navigation/')}
    return dict(ok=True, preparations={name:digest(path) for name,path in paths.items()},
                runtime_files_sha256=active, assets_sha256=assets, supplemental_sha256=extras,
                checked_cdr_count=sum(map(len,cdrs.values())), working_directory='scout_ws',
                proposed_commands=commands, previous_revision=baseline['revision'],
                changed_or_added_navigation_modules=mismatch(previous,current),
                scope='CPU protocol only. Historical progress and current probe differ in code. '
                      'Opposed arms are separate closed loops. The commands are proposals, not results.')


def check_run(folder, run, overlay=None):
    actual = json.loads((run/'run.json').read_bytes())
    opts = actual['arguments']
    profile = opts['prefix_profile']
    direction = 'down' if float(opts['goal'].split(',')[1]) > 0 else 'up'
    require(profile in PROFILES, 'unexpected prefix')
    case = json.loads((folder/f'{direction}_{profile}.json').read_bytes())
    expected = {str(deployed(k,overlay).relative_to(WS)):h for k,h in case['source_sha256'].items()}
    require(actual['domain_id'] == 79 and actual['localhost_only'] and actual['mode']=='navigation' and
            opts == case['arguments'] and actual['code_sha256'] == expected and
            actual['assets_sha256'] == case['assets_sha256'], 'runtime differs from dry preparation')
    messages = [json.loads(line) for line in (run/'navigation.jsonl').read_bytes().splitlines()]
    statuses = [e['result'] for e in messages if e['topic']=='navigation_status']
    finished = json.loads((run/'finish.log').read_text().split('GARAGE_DONE ')[-1])
    require(0 < len(statuses) == finished['frames'] <= case['max_frames'] and
            finished['stamp_ns'] == finished['nav_ack_ns'] == len(statuses)*100000000,
            'incomplete status series')
    for i, status in enumerate(statuses,1):
        require(status['version'] == i and status['stamp_ns'] == i*100000000 and
                status['prefix_profile'] == profile and status['search_profile'] == 'baseline' and
                status.get('update_profile','full') == 'full' and
                status['requested_goal'] == list(map(float,opts['goal'].split(','))) and
                status['prior_cells'] == case['fixed_start_prior_cells'], f'unexpected status v{i}')
    return dict(run=run.name, direction=direction, prefix_profile=profile, frames=len(statuses),
                matches_preparation=True, run_sha256=digest(run/'run.json'),
                navigation_sha256=digest(run/'navigation.jsonl'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('protocol', type=Path)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--pin', action='store_true', help='create a new manifest, never overwrite')
    group.add_argument('--run', type=Path, help='also verify a closed run against the preparation')
    group.add_argument('--export', metavar='COMMIT', help='save only the three verified local Python packages')
    parser.add_argument('--pinned', action='store_true', help='check the private Python overlay')
    parser.add_argument('--imports', action='store_true', help='verify imports after sourcing the overlay')
    cli = parser.parse_args()
    cli.protocol = cli.protocol.resolve()
    path = cli.protocol/'manifest.json'
    require(not cli.imports or cli.pinned, '--imports requires --pinned')
    if cli.export:
        export(cli.protocol,cli.export)
        cli.pinned = True
    overlay = cli.protocol/'pinned' if cli.pinned else None
    if overlay:
        verify_overlay(overlay,cli.imports)
    report = check(cli.protocol,overlay)
    if cli.pin:
        with path.open('x') as stream:
            json.dump(report,stream,indent=2,allow_nan=False)
            stream.write('\n')
    else:
        pinned = json.loads(path.read_bytes())
        require(pinned == report, f'changed protocol: {mismatch(pinned,report)}')
    commands = report['proposed_commands']
    if overlay:
        launcher = '/bin/bash '+shlex.quote(str((overlay/'run.sh').relative_to(WS)))
        commands = {k:v.replace('experiments/garage/run.sh',launcher) for k,v in commands.items()}
    print(json.dumps(check_run(cli.protocol, cli.run,overlay) if cli.run else dict(
        ok=True, manifest_sha256=digest(path), files=len(report['runtime_files_sha256']),
        changed_navigation=report['changed_or_added_navigation_modules'],
        pinned=bool(overlay), commands=commands), indent=2))
