"""Stage private runtime sources from a named Git tree. Never launch a participant."""
import ast
import difflib
import hashlib
import json
import os
from pathlib import Path
import subprocess
from instrument import edit
from substeps import HERE,WS,G,P,sha,need

REV='c740e0d25372f1fef7e20a6e6f08c3e76f7876ce'
STAGE=HERE/'.build/active'
ISO=HERE/'.build/isolated/libgarage_aede.so'
PACKAGES=('scout_navigation','scout_perception','scout_bringup')
NAME='grade_crest7_01'
RUN=WS/'evidence/garage'/NAME
CAP=Path('/mnt/data/scout_research_20261219/garage')/NAME
GOAL='0,-7,-1.5707963267948966'
ARGS=dict(mode='navigation',spawn='slope',spawn_xyz='40,41,3.012074813035552',spawn_yaw='-1.5707963267948966',
          goal=GOAL,max_frames='320',record_frames='0',prefix_profile='progress',
          direction_audit='false',hold='false',show_vehicle='false',policy='pair',
          sim_speed='0.6',sim_turn_rate='1.2',sim_step_period='0.1',
          max_pitch_deg='25',max_roll_deg='20',max_support_error_m='0.02')
def git(*args):
    return subprocess.check_output(['git','--no-optional-locks',*args],cwd=WS)
def src(name):
    return git('show',REV+':'+name)
def pin(module):
    return src('experiments/garage/'+module).decode()
def rendered():
    launch=pin('garage.launch.py')
    launch=edit(launch,'import secrets','import secrets\nimport re')
    launch=edit(launch,"lock = (HERE / '.build/session.lock').open('a')",
                "lock = (HERE.parents[2] / '.build/session.lock').open('r')")
    launch=edit(launch,"private = '/scout_sim/run_' + secrets.token_hex(8)",
        """private = env.pop('SCOUT_CREST_SESSION', '')
    if not re.fullmatch('/scout_sim/run_[0-9a-f]{16}', private):
        raise ValueError('invalid private session')
    fixed = """+repr(ARGS)+"""
    if any(cfg(k) != value for k,value in fixed.items()) or not cfg('sim_record_dir'):
        raise ValueError('transition parameters differ from registration')""")
    launch=edit(launch,"plugin = HERE / '.build/libgarage_aede.so'",
        """plugin = HERE.parent / 'isolated/libgarage_aede.so'
    (record / 'commands').mkdir(mode=0o700)
    env['SCOUT_TRANSITION_TRACE'] = str(record / 'entity_ms.bin')""")
    tracker=pin('tracker.py')
    tracker=edit(tracker,"HERE.parents[1] / 'src/scout_sim/scripts/execute_path.py'","HERE / 'execute_path.py'")
    tracker=edit(tracker,'        self.step.publish(cmd)',"""        self.step.publish(cmd)
        # Exactly one actuation subscriber. Persist the submitted ROS message without attaching another reader.
        from rclpy.serialization import serialize_message
        with (Path(self.trace.name).parent / 'commands' / f'{target//STEP:06d}.cdr').open('xb') as stream:
            stream.write(serialize_message(cmd))""")
    tracker=edit(tracker,"    def run(self):",'''    def observer_ready(self):
        topics = ['/scout/'+k for k in ('points','odom','ht','path','navigation_status','execution_status')]
        topics.append(self.get_namespace()+'/refusal')
        return all(sum(1 for info in self.get_subscriptions_info_by_topic(topic)
                       if info.node_name == 'garage_transition_capture' and info.node_namespace == '/') == 1
                   for topic in topics)

    def run(self):''')
    tracker=edit(tracker,"        self.actual = unpack(self.physical(0))",
        """        self.wait(self.observer_ready, 120., 'passive recorder discovery')
        self.actual = unpack(self.physical(0))""")
    metadata=pin('metadata.py')
    a=metadata.index('    ws = ');b=metadata.index('    hashes = ')
    metadata=metadata[:a]+'''    ws = here.parents[4]
    sources = sorted(here.glob('*.py')) + sorted(here.glob('scout_*/*.py'))
    sources += [here/'scout_perception/mapper.json',here.parent/'isolated/libgarage_aede.so']
'''+metadata[b:]
    files={'garage.launch.py':launch,'tracker.py':tracker,'metadata.py':metadata,
           'observe.py':pin('observe.py'),'lane.py':pin('lane.py'),'display.py':pin('display.py')}
    diff=''.join(''.join(difflib.unified_diff(pin(n).splitlines(True),s.splitlines(True),
                  fromfile=n,tofile='private/'+n)) for n,s in files.items())
    return files,diff

def main():
    files,diff=rendered()
    plan={name:data.encode() for name,data in files.items()}
    plan['observer.patch']=diff.encode()
    plan['execute_path.py']=src('src/scout_sim/scripts/execute_path.py')
    for pkg in PACKAGES:
        folder='src/'+pkg+'/'+pkg+'/'
        for file in git('ls-tree','-r','--name-only',REV,'--',folder).decode().splitlines():
            if file.endswith(('.py','/mapper.json')):
                need(Path(file).parent==Path(folder),'unexpected nested runtime path')
                plan[pkg+'/'+Path(file).name]=src(file)
    need(ISO.is_file(),'missing isolated plugin')
    need(sha(G/'world.cpp')==hashlib.sha256(src('experiments/garage/world.cpp')).hexdigest(),'plugin base changed')
    for name,content in sorted(plan.items()):
        if name.endswith('.py'):ast.parse(content)
        p=STAGE/name
        p.parent.mkdir(exist_ok=True,parents=True)
        if not p.exists():
            with p.open('xb') as out:out.write(content)
        need(p.read_bytes()==content,'existing overlay drift '+name)
    need(set(plan)=={str(p.relative_to(STAGE)) for p in STAGE.rglob('*') if p.is_file()},'extra runtime files')
    return {'git':REV,'sha256':{k:sha(STAGE/k) for k in sorted(plan)},'plugin_sha256':sha(ISO)}
if __name__=='__main__':print(json.dumps(main(),indent=2))
