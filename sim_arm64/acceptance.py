"""Offline check of ARM64 Gazebo core and its sensor plugin dependencies."""
import ctypes as ct, datetime as dt, hashlib, json, os, pathlib, subprocess, sys
from pathlib import Path
base=Path(__file__).resolve().parent
os.chdir(base)
prefix=base/'prefix'
def read(command, **kwargs):
 p=subprocess.run(command,text=True,capture_output=True,timeout=90,**kwargs)
 if p.returncode:raise RuntimeError((command,p.returncode,p.stdout[-650:],p.stderr[-650:]))
 return p.stdout
if not (Path(os.environ['SCOUT_GZ']).resolve()==prefix and os.uname().machine=='aarch64'):
 raise RuntimeError('source Orin/工作环境.sh --ros and sim_arm64/setup.bash on Orin')
def binary(p):
 p=p.resolve(strict=True)
 data=p.read_bytes()
 if data[:6]!=b'\x7fELF\x02\x01' or int.from_bytes(data[18:20],'little')!=183:raise RuntimeError(str(p)+' is not ELF64 AArch64')
 diag=read(['ldd','-r',str(p)])
 bad=[l for l in diag.splitlines() if any(w in l for w in ('not found','undefined symbol:','/home/lzz/','x86_64','/Scout_project/'))]
 if bad:raise RuntimeError((p,bad))
 name=p.relative_to(prefix).as_posix()
 (base/'logs'/'ldd'/(p.name+'.txt')).write_text(diag)
 return {'name':name,'sha256':hashlib.sha256(data).hexdigest(),'ldd_r':'clean','architecture':'aarch64'}
(base/'logs'/'ldd').mkdir(exist_ok=True)
expected=['gazebo','gazebo_client','gazebo_common','gazebo_gimpact','gazebo_msgs','gazebo_ode','gazebo_opcode','gazebo_opende_ou','gazebo_physics','gazebo_rendering','gazebo_sensors','gazebo_transport','gazebo_util']
binaries=[binary(prefix/'bin/gzserver')]
for stem in expected:
 binaries.append(binary(prefix/('lib/lib'+stem+'.so')))
for stem in ('CameraPlugin','DepthCameraPlugin','RayPlugin','GpuRayPlugin','ImuSensorPlugin','ContactPlugin','HarnessPlugin','ElevatorPlugin','WheelSlipPlugin'):
 p=prefix/'lib/gazebo-11/plugins'/('lib'+stem+'.so')
 row=binary(p)
 handle=ct.CDLL(str(p),mode=os.RTLD_NOW|os.RTLD_LOCAL)
 if not handle.RegisterPlugin:raise RuntimeError('no plugin entry '+stem)
 row.update(dlopen='RTLD_NOW',entry='RegisterPlugin')
 binaries.append(row)
v=subprocess.run(['gzserver','--version'],text=True,capture_output=True,timeout=25)
# Gazebo Classic 11.10.2 Server::ParseArgs returns false for --version. server_main returns -1 (255) on false.
if v.returncode not in (0,255) or 'Gazebo multi-robot simulator, version 11.10.2' not in v.stdout or v.stderr.strip():
 raise RuntimeError(('version',v.returncode,v.stdout,v.stderr))
pkg=read(['pkg-config','--modversion','gazebo']).strip()
if pkg!='11.10.2':raise ValueError(pkg)
sdf=read(['build/probe_sdf']).strip()
if not sdf.startswith('SDF 9.7.0'):raise ValueError(sdf)
deps=json.loads(Path('metadata/verified_packages.json').read_text())
if set(deps)!=set(d['package'] for d in json.loads(Path('metadata/dependencies.json').read_text())):raise ValueError('dependency list')
out=dict(checked_at=dt.datetime.now().astimezone().isoformat(),status='verified',scope='Gazebo Classic headless core & nine base plugins on ARM64 only. No ROS control or world run.',version=v.stdout.splitlines()[0],version_cli_status=v.returncode,pkg_config=pkg,sdformat=sdf,ubuntu_package_count=len(deps),elf_checks=binaries)
Path('acceptance.json').write_text(json.dumps(out,indent=2)+'\n')
print(out['version'],sdf,len(binaries),'ARM64 ELF checks passed.')
