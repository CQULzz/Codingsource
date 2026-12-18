"""Stage the verified AEDE input packages. Never dereference archived links."""
from pathlib import Path
import gzip
import hashlib
import json
import os
import shutil
import stat

root = Path(__file__).resolve().parent
assert root == Path(os.environ['SCOUT_WORK']) / 'indoor_arm64'
archive = Path(os.environ['SCOUT_ARCHIVE'])
manifest = archive.parents[1] / 'checks/files.jsonl.gz'
prefix = 'cmu_sim_20261110/src/'
review = 'Documents/Codex/2026-12-13/a-b-top1-top6-3/outputs/coverage_lab/platform_review/'
packages = ['local_planner', 'sensor_scan_generation', 'terrain_analysis',
            'terrain_analysis_ext', 'vehicle_simulator',
            'velodyne_simulator/velodyne_description',
            'velodyne_simulator/velodyne_gazebo_plugins']
trees = {prefix + p + '/': 'src/' + p.rsplit('/', 1)[-1] + '/' for p in packages}
trees['TARE_maps/gazebo_models/sun/'] = 'models/sun/'
single = {review + 'tare_native_r1/tests/sdf_a1/indoor_no_rotors.world': 'reference/indoor_no_rotors.world',
          review + 'indoor_supervisor_r1/inputs.json': 'reference/inputs.json',
          review + 'tare_native_r1/recipe_b1/camera_body.urdf': 'reference/camera_body.urdf'}
def digest(f):
    h = hashlib.sha256()
    with f.open('rb') as src:
        for chunk in iter(lambda: src.read(1048576), b''):
            h.update(chunk)
    return h.hexdigest()

if digest(manifest) != '4769915c286b61b30994be2ed9132561fd68673013670a8da227913c5331e2a6':
    raise SystemExit('Unexpected transfer manifest')
mapped = {}
with gzip.open(manifest, 'rt') as f:
    for line in f:
        if not any(s in line for s in (prefix, 'TARE_maps/gazebo_models/sun/', review)):
            continue
        row = json.loads(line)
        p = row['p']
        dest = single.get(p)
        if not dest:
            for base, target in trees.items():
                if p.startswith(base):
                    dest = target + p[len(base):]
                    break
        if not dest or row['t'] == 'd':
            continue
        if row['t'] != 'f' or dest in mapped or '..' in Path(dest).parts:
            raise ValueError(p)
        mapped[dest] = row
for key in trees.values():
    if not any(k.startswith(key) for k in mapped):
        raise ValueError('Empty input: ' + key)
for key in single.values():
    if key not in mapped:
        raise ValueError('Missing input: ' + key)
for key, row in sorted(mapped.items()):
    src, out = archive / row['p'], root / key
    for f in (src, out):
        if f.resolve() != f:
            raise ValueError('Unexpected symlink: ' + str(f))
    if not stat.S_ISREG(src.lstat().st_mode) or digest(src) != row['sha256']:
        raise ValueError('Archive differs from transfer manifest: ' + str(src))
    with src.open('rb') as stream:
        if stream.read(4) == b'\x7fELF':
            raise ValueError('An archived binary cannot be staged: ' + key)
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        with src.open('rb') as stream, out.open('xb') as fp:
            shutil.copyfileobj(stream, fp)
        out.chmod(0o700 if row['mode'] & 0o111 else 0o600)
    if not out.is_file() or digest(out) != row['sha256']:
        raise ValueError('Local input differs, left untouched: ' + str(out))
for tree in ('src', 'models', 'reference'):
    for f in (root / tree).rglob('*'):
        if f.is_symlink() or not f.is_dir() and str(f.relative_to(root)) not in mapped:
            raise ValueError('Untracked project input: ' + str(f))
assert digest(root / 'reference/inputs.json') == 'ab752e8b413717dbbf2dac512da89ff402710406e1cae3e2aa370d75d109a672'
frozen = json.loads((root / 'reference/inputs.json').read_text())
matched = {}
for path, expected in frozen.items():
    if '/share/' in path:
        key = 'src/' + path.partition('/share/')[2]
    elif '/gazebo_models/sun/' in path:
        key = 'models/sun/' + Path(path).name
    elif Path(path).name in ('indoor_no_rotors.world', 'camera_body.urdf'):
        key = 'reference/' + Path(path).name
    else:
        continue
    if key in mapped:
        if mapped[key]['sha256'] != expected:
            raise ValueError('Different from Indoor frozen input: ' + key)
        matched[key] = expected
for group in ('src/local_planner/paths/', 'src/vehicle_simulator/mesh/indoor/', 'models/sun/',
              'src/velodyne_description/meshes/', 'reference/'):
    if not any(k.startswith(group) for k in matched):
        raise ValueError('Missing historical reference: ' + group)
(root / 'checks/inputs.sha256').write_text(''.join(f"{v['sha256']}  {k}\n" for k, v in sorted(mapped.items())))
report = dict(packages=packages, files=len(mapped), bytes=sum(v['size'] for v in mapped.values()),
              frozen_inputs=len(frozen), matching_project_inputs=matched, archive_mapping={k:v['p'] for k,v in sorted(mapped.items())})
(root / 'checks/staging.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
print(f'{len(mapped)} data/source files checked against manifest, {len(matched)} matched Indoor frozen inputs, {len(packages)} packages')
