"""Pin the simulator used on detour02 in our own isolated installation only."""
from hashlib import sha256
from pathlib import Path
import json
import shutil

here=Path(__file__).resolve().parent
ws=here.parents[2]
trial=here/'frozen'
old=json.loads((here.parent/'door_launch/preflight.json').read_text())['assets']['simulator']
source=Path(old['path'])
target=trial/'install/scout_sim/lib/libscout_aede.so'
archive=here/'rebuilt_libscout_aede.so'
assert source.resolve()==(ws/'build/scout_sim/libscout_aede.so').resolve()
assert target.resolve()==target and target.is_file() and source.is_file()
def digest(path):
    return sha256(path.read_bytes()).hexdigest()
assert digest(source)==old['sha256']
prior=json.loads((here.parent/'indoor_door_detour02/sources.json').read_text())
matches={k:digest(trial/k)==v for k,v in prior.items() if k.startswith('src/scout_sim/')}
assert all(matches.values()) and len(matches)>=6
if not archive.exists():
    shutil.copy2(target,archive)
if digest(target)!=old['sha256']:
    assert digest(archive)==digest(target)
    shutil.copy2(source,target)
assert digest(target)==old['sha256']
print(json.dumps(dict(frozen_source_matches=matches,old_plugin=str(source),selected_sha256=digest(target),
                      independently_rebuilt_sha256=digest(archive),old_preflight_matches=True,
                      scope='Private install only. Preserve the original independently rebuilt library beside this report.'),
                 indent=2))
