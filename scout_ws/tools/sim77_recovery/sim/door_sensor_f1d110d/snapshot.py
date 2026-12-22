"""Offline inventory of the integration team's clean install. No build, DDS or GPU calls."""
from hashlib import sha256
from pathlib import Path
import json
import os
import re
import subprocess

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
BUILD=ROOT/'build/clean_f1d110d'
SOURCE=BUILD/'source'
INSTALL=BUILD/'install'
BASE=HERE.parent/'door_followup'
COMMIT='f1d110d0cdf66c61498789b50f19f1c897f96b7c'
LIB='scout_sim/lib/libscout_aede.so'


def digest(p):
    return sha256(p.read_bytes()).hexdigest()


def dirs(base):
    return {str(p.relative_to(base)):digest(p) for p in sorted(base.rglob('*')) if p.is_file() and '__pycache__' not in p.parts}


def git(*args):
    return subprocess.check_output(['git','-C',str(ROOT),*args])


def probe_lib(p):
    raw=p.read_bytes()
    sec=subprocess.check_output(['readelf','-SW',str(p)],text=True)
    dyn=subprocess.check_output(['readelf','-dW',str(p)],text=True)
    result={}
    for name in ('.text','.nv_fatbin','.rodata'):
        line=next(L.split() for L in sec.splitlines() if ' '+name+' ' in L)
        i=line.index(name)
        offset,size=(int(w,16) for w in line[i+3:i+5])
        section=raw[offset:offset+size]
        assert size==len(section) and size>0
        result[name]=dict(bytes=size,sha256=sha256(section).hexdigest())
    gz=Path('/mnt/data/lzz/Orin/workspace/sim_arm64')
    ros=gz/'ros_overlay/install'
    deps=gz/'sysroot/usr'
    env=dict(os.environ)
    env['LD_LIBRARY_PATH']=':'.join(map(str,[ros/'gazebo_msgs/lib',ros/'gazebo_ros/lib',gz/'prefix/lib/gazebo-11/plugins',
        gz/'prefix/lib',deps/'lib/aarch64-linux-gnu',deps/'lib','/usr/local/cuda/lib64',env.get('LD_LIBRARY_PATH','')]))
    output=subprocess.check_output(['ldd',str(p)],env=env,text=True)
    assert 'not found' not in output
    targets=dict(re.findall(r'^\s*([^ ]+) => (/[^\n]+?) \(0x[0-9a-f]+\)',output,flags=re.MULTILINE))
    assert 'libcudart.so.12' in targets and 'librclcpp.so' in targets
    return dict(path=str(p),sha256=digest(p),sections=result,runpath=[line.strip() for line in dyn.splitlines() if 'RUNPATH' in line],
      dependencies=len(targets),dependencies_sha256=sha256(json.dumps(targets,sort_keys=True).encode()).hexdigest())


def capture():
    files={}
    for line in git('ls-tree','-r',COMMIT,'src').decode().splitlines():
        mode,kind,obj,name=line.split(None,3)
        file=SOURCE/name
        assert kind=='blob' and file.is_file() and not file.is_symlink()
        raw=file.read_bytes()
        from hashlib import sha1
        assert sha1(b'blob '+str(len(raw)).encode()+b'\0'+raw).hexdigest()==obj,name
        files[name]=sha256(raw).hexdigest()
    assert files=={f'src/{k}':v for k,v in dirs(SOURCE/'src').items()}
    assert not any(q.is_symlink() for q in INSTALL.rglob('*') if q.is_file())
    installed=dirs(INSTALL)
    external=json.loads((ROOT/'evidence/replay/clean_modules_f1d110d.json').read_text())
    assert len(external)==40
    for name,digest_ in external.items():
        assert files[name]==digest_,name
    sim={k:digest(BASE/'frozen'/k)==v for k,v in files.items() if k.startswith('src/scout_sim/') and (BASE/'frozen'/k).exists()}
    assert len(sim)>=6 and all(sim.values())
    old=probe_lib(BASE/'frozen/install'/LIB)
    now=probe_lib(INSTALL/LIB)
    assert now['sha256']=='bad64afa179345ee661d9c4ae896671042726020383d5ac9de3e9524586937a1'
    assert old['sha256']=='40e3034f5419c9a02a347d9a182a89aeb60092cbfabadab205a45e0e2e3a2c9a'
    return dict(commit=COMMIT,source=str(SOURCE),install=str(INSTALL),source_count=len(files),
        installed_count=len(installed),crosschecked_modules=len(external),source_sha256=files,
        installed_sha256=installed,simulator_source_matches=sim,probe_plugin=old,selected_plugin=now,
        same_binary=old['sha256']==now['sha256'],section_matches={k:v==old['sections'][k] for k,v in now['sections'].items()},
        same_resolved_dependencies=old['dependencies_sha256']==now['dependencies_sha256'])


if __name__=='__main__':
    obj=capture()
    print(json.dumps(obj,indent=2,allow_nan=False))
