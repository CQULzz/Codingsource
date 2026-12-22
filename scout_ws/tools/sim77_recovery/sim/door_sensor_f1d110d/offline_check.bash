#!/usr/bin/env bash
# Compare the archived reference to itself, no new observations or ROS participants.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source ../../../build/clean_f1d110d/install/local_setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python3 -B - <<'PY'
from pathlib import Path
import hashlib,json,subprocess,sys,ast
from archive import candidates,DEFAULT
for f in Path('.').glob('*.py'):
    ast.parse(f.read_text())
for f in Path('.').glob('*.bash'):
    subprocess.run(['bash','-n',str(f)],check=True)
args=('sensor01',)
a,b,c=candidates(DEFAULT,*args)
assert a.name==c.name=='indoor_door_sensor01' and b.name==a.name+'.runner'
for root,label in ((Path('/tmp'),args[0]),(DEFAULT,'probe01'),(DEFAULT,'sensor01/invalid'),(DEFAULT,'sensor../')):
    try:
        candidates(root,label)
    except ValueError:
        continue
    raise ValueError('Unexpectedly accepted a malformed destination')
ref=Path('../indoor_door_probe01').resolve()
def run(script,*args):
    return json.loads(subprocess.check_output([sys.executable,'-B',str(script),str(ref),*args]))
same=run('compare.py')
assert same['first_differences']=={} and same['same_decisions_through_720']
assert same['compared_commands']==same['continuous_identical_raw_pairs']==946
assert same['recorded_entities']==947 and len(same['probes'])==1
proposals=run('observed_probes.py')['probes']
assert len(proposals)==1 and proposals[0]['version']==719 and proposals[0]['next_choice']==721
assert proposals[0]['first_entity_at_target'] is None and proposals[0]['travelled_m']==0 and abs(proposals[0]['rotated_rad']-.24)<1.e-8
gate=run('../door_followup/gate_review.py')
assert gate==json.loads((ref/'gate_review.json').read_text())
window=run('decision_window.py')['runs'][ref.name]['rows']
assert not any(r.get('missing') for r in window) and all(i in [r['frame'] for r in window] for i in (719,720,721))
data=next(r for r in window if r['frame']==721)
sample=next(r for r in data['reader_samples'] if r['key']==[32,354,6])
assert abs(sample['score']-.49961236)<1.e-7
print(json.dumps(dict(scope='Offline reference-only diagnostics. No sensor run or new planning.',reference=ref.name,
  self_pairs=same['continuous_identical_raw_pairs'],self_entities=same['recorded_entities'],
  archived_probes=proposals,archival_gate_reproduced=True,checked_window=[window[0]['frame'],window[-1]['frame']],v721_sample=sample,
  reserved_paths=list(map(str,(a,b,c))),fresh_paths=not any(d.exists() for d in (a,b,c)),
  files_digest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(Path('.').iterdir())
      if p.suffix in ('.py','.bash')}),indent=2))
PY
