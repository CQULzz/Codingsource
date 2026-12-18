"""No node execution. Inspect original resources, install tree and native loader maps."""
from pathlib import Path
import os, sys, json, hashlib, subprocess, re, xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_prefix

root = Path(os.environ['INDOOR_ARM64'])
prefix = Path(os.environ['INDOOR_PREFIX'])
mode = sys.argv[1]
if mode not in ('base', 'gazebo') or root != Path.cwd() or os.uname().machine != 'aarch64':
    raise SystemExit('Unexpected workspace, mode or host')
def require(test, msg):
    if not test:
        raise SystemExit(msg)
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def run(args):
    return subprocess.check_output(args, text=True, env=dict(os.environ, LC_ALL='C'))
def xml_tuple(node):
    return node.tag, sorted(node.attrib.items()), (node.text or '').strip(), [xml_tuple(c) for c in node]

report = {'mode': mode, 'started_simulation': False, 'started_ros_nodes': False, 'architecture': 'aarch64'}
programs = ['local_planner/localPlanner', 'local_planner/pathFollower', 'sensor_scan_generation/sensorScanGeneration',
            'terrain_analysis/terrainAnalysis', 'terrain_analysis_ext/terrainAnalysisExt']
packages = [s.split('/')[0] for s in programs] + ['velodyne_description']
if mode == 'gazebo':
    packages.extend(['velodyne_gazebo_plugins', 'vehicle_simulator'])
    programs.extend(['vehicle_simulator/vehicleSimulator', 'libgazebo_ros_velodyne_laser.so'])
packages = sorted(set(packages))
for package in packages:
    require(Path(get_package_prefix(package)) == prefix, 'Wrong package prefix for ' + package)
report['packages'] = packages
staging = json.loads((root/'checks/staging.json').read_text())
report['staged_files'] = staging['files']
installed = []
for name, expected in staging['matching_project_inputs'].items():
    rel = Path(name)
    if rel.parts[0] == 'src' and rel.parts[1] in packages:
        target = prefix / 'share' / rel.relative_to('src')
        require(target.is_file() and digest(target) == expected, 'Install resource differs: ' + name)
        installed.append(name)
report['installed_matches_frozen'] = installed
vehicle = (prefix/'share' if mode == 'gazebo' else root/'src') / 'vehicle_simulator'
world = ET.parse(vehicle/'world/indoor.world').getroot()
diagnostic = ET.parse(root/'reference/indoor_no_rotors.world').getroot()
rotors = world.find("./world/plugin[@filename='librotors_gazebo_ros_interface_plugin.so']")
require(rotors is not None, 'Unexpected original world')
world.find('world').remove(rotors)  # only compare parsed XML in memory
require(xml_tuple(world) == xml_tuple(diagnostic), 'Original and diagnostic differ beyond RotorS')
require(world.find("./world/plugin[@filename='libgazebo_ros_state.so']") is not None, 'Missing gazebo_ros_state reference')
report['worlds'] = {'original_sha256': digest(vehicle/'world/indoor.world'), 'diagnostic_sha256': digest(root/'reference/indoor_no_rotors.world'),
                    'only_xml_difference': 'RotorS plugin', 'world_selected': False, 'gravity_runtime_measured': False}
for name, base in [('sun', root/'models'), ('indoor', vehicle/'mesh')]:
    model = base / name
    require(world.findtext(f"./world/include[uri='model://{name}']/uri") == 'model://' + name, 'No model: ' + name)
    for sdf in ET.parse(model/'model.config').findall('sdf'):
        ET.parse(model/sdf.text)
model_sdf = ET.parse(vehicle/'mesh/indoor/model.sdf')
mesh_refs = model_sdf.findall('.//mesh/uri')
require(len(mesh_refs) == 2 and all(r.text == 'model://indoor/meshes/indoor.dae' for r in mesh_refs), 'Indoor mesh references')
meshes = vehicle/'mesh/indoor/meshes'
textures = [r.text for r in ET.parse(meshes/'indoor.dae').findall('.//{*}library_images/{*}image/{*}init_from')]
require(len(textures) == 3 and all((meshes/image).is_file() for image in textures), 'Unresolved Indoor textures')
report['indoor_textures'] = textures
lidar = run(['xacro', str(vehicle/'urdf/lidar.urdf.xacro')])
sensor = ET.fromstring(lidar).find('.//sensor')
require(sensor is not None and sensor.get('type') == 'ray', 'No CPU VLP-16 ray')
laser = dict(hz=float(sensor.findtext('update_rate')), horizontal=int(sensor.findtext('ray/scan/horizontal/samples')),
             vertical=int(sensor.findtext('ray/scan/vertical/samples')), plugin=sensor.find('plugin').get('filename'),
             remap=sensor.findtext('plugin/ros/remapping'))
require(laser == {'hz':6.3,'horizontal':350,'vertical':16,'plugin':'libgazebo_ros_velodyne_laser.so',
                  'remap':'~/out:=/velodyne_points'}, 'Mismatch in laser description')
for m in ET.fromstring(lidar).findall('.//mesh'):
    rel = m.get('filename').removeprefix('package://')
    require((prefix/'share'/rel).is_file(), 'Missing laser mesh: ' + rel)
report['lidar'] = laser
report['programs'] = {}
for name in programs:
    path = prefix / 'lib' / name
    elf = run(['readelf', '-h', path])
    require('AArch64' in elf and 'ELF64' in elf, 'Non-ARM64 binary: ' + name)
    deps = run(['/lib/ld-linux-aarch64.so.1', '--list', path])
    require(not any(s in deps for s in ['not found', '/home/lzz/', 'x86_64', '/Scout_project/']), 'Invalid linkage: ' + name)
    links = sorted({l.split('=>',1)[-1].strip().split(' (',1)[0] for l in deps.splitlines() if '=>' in l})
    report['programs'][name] = {'sha256':digest(path),'maps': links}
if mode == 'gazebo':
    report['gazebo_ros_prefixes'] = {p:get_package_prefix(p) for p in ('gazebo_msgs','gazebo_dev','gazebo_ros')}
    sim = root.parent/'sim_arm64'
    overlay = sim/'ros_overlay/install'
    for package, location in report['gazebo_ros_prefixes'].items():
        require(Path(location)==overlay/package, 'Unexpected Gazebo package: '+package)
        require(ET.parse(Path(location)/'share'/package/'package.xml').findtext('version')=='3.9.0', 'ROS interface drift')
    require((overlay/'gazebo_ros/lib/gazebo_ros/spawn_entity.py').is_file(), 'Missing spawn tool')
    require((overlay/'gazebo_ros/share/gazebo_ros/launch/gazebo.launch.py').is_file(), 'Missing launch description')
    require(os.environ.get('GAZEBO_MODEL_DATABASE_URI')==(sim/'offline_models').as_uri()+'/', 'Not offline')
    require((sim/'offline_models/database.config').is_file(), 'Missing local database description')
    def find_first(var, rel):
        return next((Path(folder)/rel for folder in os.environ[var].split(':') if folder and (Path(folder)/rel).is_file()),None)
    require(find_first('GAZEBO_MODEL_PATH','indoor/model.sdf')==vehicle/'mesh/indoor/model.sdf','Indoor shadowed')
    require(find_first('GAZEBO_MODEL_PATH','sun/model.sdf')==root/'models/sun/model.sdf','Sun shadowed')
    require(digest(vehicle/'world/indoor.world')==digest(root/'src/vehicle_simulator/world/indoor.world'),'Installed world drift')
    report['ros_plugins'] = {}
    plugin_targets = ['init','factory','force_system','state','velodyne_laser']
    if (overlay/'gazebo_plugins/lib/libgazebo_ros_camera.so').is_file():
        plugin_targets.append('camera')
    for plugin in plugin_targets:
        name = f'libgazebo_ros_{plugin}.so'
        expected_prefix = {'velodyne_laser':prefix, 'camera':overlay/'gazebo_plugins'}.get(plugin,overlay/'gazebo_ros')
        path = expected_prefix/'lib'/name
        require(find_first('GAZEBO_PLUGIN_PATH',name)==path, 'Plugin absent or shadowed: '+name)
        require('AArch64' in run(['readelf','-h',path]),'Plugin architecture: '+name)
        symbols = run(['readelf','--dyn-syms','--wide',path])
        require(re.search(r'FUNC\s+GLOBAL\s+DEFAULT\s+\d+\s+RegisterPlugin$',symbols,re.M), 'No exported RegisterPlugin: '+name)
        result = subprocess.run(['/usr/bin/ldd','-r',path], env=dict(os.environ,LC_ALL='C'),
                        text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,check=True)
        require(not any(s in result.stdout for s in ['not found','undefined symbol','/home/lzz/','x86_64','/Scout_project/']), 'Unresolved symbols: '+name)
        report['ros_plugins'][name] = dict(path=str(path),sha256=digest(path),registration_export=True,relocations_ok=True)
    vehicle_exe = prefix/'lib/vehicle_simulator/vehicleSimulator'
    relocation = subprocess.run(['/usr/bin/ldd','-r',vehicle_exe],env=dict(os.environ,LC_ALL='C'),text=True,
                                stdout=subprocess.PIPE,stderr=subprocess.STDOUT,check=True)
    require('undefined symbol' not in relocation.stdout and 'not found' not in relocation.stdout, 'Unresolved vehicle symbols')
    report['vehicle_relocations_ok'] = True
    report['plugin_runtime_exercised'] = False
    report['database'] = os.environ['GAZEBO_MODEL_DATABASE_URI']
    report['extra_plugin_lookup'] = {n:str(f) if (f:=find_first('GAZEBO_PLUGIN_PATH',n)) else None
                                      for n in ('librotors_gazebo_ros_interface_plugin.so','libgazebo_ros_camera.so')}
    linked = report['programs']['libgazebo_ros_velodyne_laser.so']['maps']
    for lib, expected in [('libgazebo_ros_node.so',overlay/'gazebo_ros/lib'),('libgazebo_transport.so.11',sim/'prefix/lib'),
                          ('libsdformat9.so.9',sim/'sysroot/usr/lib/aarch64-linux-gnu')]:
        require(str(expected/lib) in linked, 'Unexpected plugin dependency: '+lib)
report['ok'] = True
(root/'checks'/f'{mode}.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
print(f"{mode}: {len(packages)} packages, {len(programs)} ARM64 loader maps, {len(installed)} installed frozen files, Indoor assets and laser description OK. No ROS nodes or simulator started.")
