"""Read-only deployment check. Never import a GPU library or start a ROS node."""
import argparse
from contextlib import closing
from hashlib import sha256
from importlib.machinery import PathFinder
from pathlib import Path
import os
import sqlite3
import sys

from . import runtime as rt, upstream as pins


def check_file(path, expected=None, *, direct=False):
    if not path.is_file():
        raise ValueError(f'missing file {path}')
    if direct and path.resolve() != path:
        raise ValueError(f'upstream source is redirected: {path}')
    if expected:
        digest = sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(2**20), b''):
                digest.update(chunk)
        if digest.hexdigest() != expected:
            raise ValueError(f'wrong SHA256 for {path}, expected {expected}')
    return str(path)


def check_bag(path, october, metadata_only):
    if (path.name == rt.OCTOBER_BAG.name) != october:
        raise ValueError('use --recording october only for ' + rt.OCTOBER_BAG.name)
    check_file(path/'metadata.yaml', rt.OCTOBER_METADATA_SHA256 if october else None)
    files = list(path.glob('*.db3'))
    if len(files) != 1:
        raise ValueError(f'expected one SQLite .db3 in {path}, found {len(files)}')
    topics = {'/rslidar_points': 'sensor_msgs/msg/PointCloud2',
              '/fixposition/odometry_enu': 'nav_msgs/msg/Odometry',
              '/tf_static': 'tf2_msgs/msg/TFMessage'}
    if october:
        topics['/robot_description'] = 'std_msgs/msg/String'
        if not metadata_only:
            check_file(files[0], rt.OCTOBER_DB_SHA256)
    uri = files[0].resolve().as_uri() + '?mode=ro&immutable=1'
    with closing(sqlite3.connect(uri, uri=True)) as db:
        rows = db.execute('SELECT name,type,serialization_format FROM topics').fetchall()
        for name, typ in topics.items():
            if [r[1:] for r in rows if r[0] == name] != [(typ, 'cdr')]:
                raise ValueError(f'missing or incompatible calibration/input topic {name} in {path}')
    note = 'October DB hash skipped' if october and metadata_only else 'topic schema checked'
    return f'{files[0]} ({note})'


def check_cmu(path):
    check_file(path)
    import yaml
    try:
        cfg = yaml.safe_load(path.read_text())
    except yaml.YAMLError as exc:
        raise ValueError(f'invalid YAML in {path}') from exc
    if not isinstance(cfg, dict) or (cfg.get('time_variance'), cfg.get('update_variance_fps')) != (.0001, 5.):
        raise ValueError(f'expected CMU time_variance=0.0001 and update_variance_fps=5.0 in {path}')
    return str(path)


def dependencies(env):
    # Search like the launched child without executing third-party Python or calling dlopen.
    search = [p for p in env['PYTHONPATH'].split(':') if p] + sys.path
    cuda = Path(env['CUDA_PATH'])
    libs = [Path(p) for p in env['LD_LIBRARY_PATH'].split(':') if p]
    libs += [cuda/'lib64', Path('/usr/lib/aarch64-linux-gnu'), Path('/usr/local/lib')]
    for name in ('rclpy', 'launch', 'launch_ros', 'grid_map_msgs', 'geometry_msgs', 'tf2_msgs',
                 'tf2_ros', 'std_msgs', 'nav_msgs', 'sensor_msgs', 'std_srvs', 'rosgraph_msgs',
                 'numpy', 'scipy', 'yaml', 'cupy', 'cupyx', 'torch'):
        spec = PathFinder.find_spec(name, search)
        origin = spec.origin if spec else None
        if name == 'torch' and origin:
            libs.append(Path(origin).parent/'lib')
        yield 'Python ' + name, origin
    for lib in ('libcuda.so.1', 'libcudart.so.12', 'libnvrtc.so.12', 'libtorch_cuda.so',
                'libcudnn.so.8', 'libcusparseLt.so.0'):
        yield lib, next((str(p/lib) for p in libs if (p/lib).is_file()), None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=('bag', 'sim'), default='bag')
    parser.add_argument('--recording', choices=('september', 'october'), default='september')
    parser.add_argument('--bag', type=Path)
    parser.add_argument('--weights', type=Path, default=rt.WEIGHTS)
    parser.add_argument('--variance-profile', choices=('auto', 't119', 'cmu'), default='auto')
    parser.add_argument('--metadata-only', action='store_true', help='skip the large October DB hash')
    args = parser.parse_args(argv)
    sim = args.source == 'sim'
    october = args.recording == 'october'
    if sim and (october or args.bag):
        parser.error('use --source bag for recordings')
    try:
        profile = rt.resolve_variance_profile(sim, args.variance_profile)
    except ValueError as exc:
        parser.error(str(exc))

    issues = []
    def check(label, func, *params, **options):
        try:
            result = func(*params, **options)
        except (ValueError, OSError, ImportError, sqlite3.Error) as exc:
            issues.append(f'{label}: {exc}')
        else:
            print(f'OK {label}: {result}')

    root = rt.RAW.resolve()
    env = rt.gpu_env()
    print(f'SCOUT_ASSETS={root}\nSCOUT_GPU_ENV={rt.GPU}\nCUDA_PATH={env["CUDA_PATH"]}')
    for key, expected in pins.PINS.items():
        check('SCOUT_ASSETS', check_file, root/key, expected, direct=True)
    check('installed mapper profile', check_file, Path(__file__).with_name('mapper.json'), pins.PROFILE)
    check('SCOUT_MAPPER_WEIGHTS', check_file, rt.mapper_weights(rt.RAW), pins.AUX)
    check('--weights', check_file, args.weights.expanduser(), pins.WEIGHT)
    if profile == 'cmu':
        check('CMU calibration', check_cmu, root/pins.BASE/'../../config/core/core_param.yaml')
    if not sim:
        bag = args.bag or (rt.OCTOBER_BAG if october else rt.BAG)
        check('--bag', check_bag, bag.expanduser(), october, args.metadata_only)
    if sys.version_info[:2] != (3, 10):
        issues.append('the Humble deployment targets Python 3.10')
    if not Path(env['CUDA_PATH']).is_dir():
        issues.append('CUDA_PATH: CUDA toolkit directory missing')
    if 'SCOUT_GPU_ENV' in os.environ and not rt.gpu_site().is_dir():
        issues.append(f'SCOUT_GPU_ENV: no Python 3.10 venv at {rt.GPU} or {rt.GPU}/env')
    for label, found in dependencies(env):
        if found:
            print(f'FOUND {label}: {found}')
        else:
            issues.append(f'{label} not found in the configured ROS, Python or Jetson library paths')
    for problem in issues:
        print('FAIL ' + problem, file=sys.stderr)
    print(f'{len(issues)} issue(s). Static checks only. GPU execution, ABI and frame calibration are untested.')
    return int(bool(issues))


if __name__ == '__main__':
    raise SystemExit(main())
