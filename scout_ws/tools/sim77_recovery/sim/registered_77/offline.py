"""Verify source or installed collection entry points without ROS or device access."""
from pathlib import Path
import hashlib, json, sys
from shutil import disk_usage

WS=Path(__file__).resolve().parents[3]
mode=sys.argv[1]
assert mode in ('source','installed')
STUDY=Path(sys.argv[2]).resolve()
BUILD=STUDY/'build_frozen'
FILES=BUILD/'instrumentation'
sys.path[:0]=[str(FILES),str(BUILD/'src/scout_exploration/test')]
import supervisor,indoor391,tare_control,tunnel_study,indoor391_compare

def read(path):
    return json.loads(path.read_bytes())

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

assert FILES==supervisor.HERE and BUILD==tunnel_study.ROOT
identity=tunnel_study.verify(STUDY,installed=False)
assert identity==read(STUDY/'verified.json')
ref=read(WS/'evidence/exploration/tunnel120/reference_inputs.json')
assert ref['common'].startswith('a18a827') and ref['navigation'].startswith('8429d33')
manifest=read(STUDY/'study.json')
pins={name:key for key,name in (line.split(None,1) for line in (STUDY/'sources.sha256').read_text().splitlines())}
tools={name:key for name,key in pins.items() if name.startswith('instrumentation/')}
for name,key in tools.items():
    assert key==sha(WS/'evidence/sim/tunnel_120_capture'/Path(name).name)==sha(BUILD/name)
for name,key in ref['runtime'].items():
    assert manifest['base'].get(name,pins[name])==key
assert tare_control.inspect(WS,'indoor')==ref['tare']
assert indoor391_compare.PROTOCOL==ref['protocol']
assert tuple(indoor391_compare.ORDER)==('tare',indoor391.POLICY)
assert indoor391.COUNT==391 and indoor391.LAUNCH==indoor391_compare.SETTINGS
assert tunnel_study.OBSERVATIONS==1201 and len(tunnel_study.ORDER)==4
assert (WS/'evidence/tare/.domain81.lock').is_file()
assert supervisor.VOLUME.is_dir() and supervisor.VOLUME.resolve()==supervisor.VOLUME
assert disk_usage(supervisor.VOLUME).free>=12*2**30
if mode=='installed':
    _,identity=supervisor.study(STUDY)
    bound=read(STUDY/'tare_indoor.json')
    assert identity==bound['checked'] and all(bound[k]==v for k,v in ref.items())
out=dict(mode=mode,identity=identity,source_files=len(pins),recorder_files=len(tools),runtime=len(ref['runtime']),
         common=ref['common'],navigation=ref['navigation'],adapters=ref['tare']['adapters'],records=str(supervisor.VOLUME),
         indoor=dict(order=indoor391_compare.ORDER,observations=391,actions=390,scout_launch=indoor391.LAUNCH),
         tunnel=dict(order=tunnel_study.ORDER,observations=1201,actions=1200),
         installation_verified=mode=='installed',started_ros=False,started_simulation=False)
if mode=='installed':
    out['manifest_sha256']=sha(STUDY/'tare_indoor.json')
print(json.dumps(out,allow_nan=False,indent=2))
