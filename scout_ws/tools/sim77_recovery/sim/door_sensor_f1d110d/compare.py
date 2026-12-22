"""Use the actual observation before each issued command and retain the subsequent pose and cloud."""
import json
from pathlib import Path
from argparse import ArgumentParser
from math import dist,remainder,tau

PARENT=Path(__file__).resolve().parents[1]
BASE=PARENT/'indoor_door_probe01'
TICK=100_000_000


def read(folder,name):
    return json.loads((folder/(name+'.json')).read_text())


def records(folder):
    path=folder/'trajectory.jsonl'
    assert path.is_file()
    trace=[json.loads(line) for line in path.read_bytes().split(b'\n')[:-1]]
    for i,q in enumerate(trace,1):
        assert q['stamp_ns']==i*TICK
    return trace


def gpu(folder):
    line=next(line for line in (folder/'launch.log').read_text().splitlines() if '"weight_sha256"' in line)
    return json.loads(line[line.index('{'):])


def profile(cmd):
    names=[token.split(':=',1)[1] for token in cmd if token.startswith('prefix_profile:=')]
    assert len(names)==1
    return names[0]


def fixed(cmd):
    return [token for token in cmd if not token.startswith(('prefix_profile:=','record:='))]


def event(r):
    return {k:r.get(k) for k in ('version','stamp_ns','status','ok','measured_pose','remaining_goal_m','at_final_goal',
        'word','terminal_word','ingress','intermediate_target','prefix_source','why','scanner_profile','probe_proof','sensor_proof','detour_proof','terminal_reason')}


def main(folder):
    old,new=read(BASE,'cmd'),read(folder,'cmd')
    assert fixed(new)==fixed(old) and profile(old)=='probe'
    if folder.resolve()!=BASE:
        assert profile(new)=='sensor' and not any(x.startswith('update_profile:=') for x in new)
    base,trial=records(BASE),records(folder)
    refs=[q.get('source_status') for q in base[1:]]
    nav=[q.get('source_status') for q in trial[1:]]
    assert len(nav)>0
    missing=[]
    for i,r in enumerate(nav,1):
        if not r or not (r['version']==i and r['stamp_ns']==r['map_ns']==r['plan_ns']==i*TICK):
            missing.append(i)
            continue
        if profile(new)=='sensor':
            assert r['scanner_profile']=='aede_planar_helios'
        assert r['requested_goal']==refs[0]['requested_goal']==r['final_goal']
        assert r['prefix_profile']==profile(new) and r['search_profile']=='baseline' and r.get('update_profile','full')=='full' and 'update_checks' not in r
    n=min(len(refs),len(nav),min(missing,default=len(nav)+1)-1)
    first={}
    def diff(name,a,b,i):
        if a!=b:
            first.setdefault(name,i)
    for i,(p,q) in enumerate(zip(base,trial),1):
        for key in ['odom_xyyaw','signed_m','turn_rad','cloud_sha256','points']:
            diff('entity.'+key,p[key],q[key],i)
    for i,(p,q) in enumerate(zip(refs[:n],nav[:n]),1):
        for key in ('status','ok','ingress','word','terminal_word','prefix_source','intermediate_target','measured_cells','measured_pose'):
            diff('command.'+key,p.get(key),q.get(key),i)
    archives=bool((folder/'rejection_cdr.json').exists())
    common=None
    if archives:
        a,b=[read(where,'rejection_cdr')['frames'] for where in (BASE,folder)]
        common=0
        for i in range(1,n+1):
            t=str(i*TICK)
            if t not in a or t not in b:
                break
            for k in ('/scout/ht','/scout/odom'):
                diff(k+'.cdr',a[t][k]['sha256'],b[t][k]['sha256'],i)
            if common==i-1 and all(a[t][k]['sha256']==b[t][k]['sha256'] for k in ('/scout/ht','/scout/odom')):
                common=i
    choices=[]
    for i,r in enumerate(nav,1):
        if not r or r.get('prefix_source') not in ('direction_probe','sensor_probe') or r.get('status')=='revalidated':
            continue
        q=event(r)
        q['step_after_decision']=trial[i]['odom_xyyaw']
        q['first_post_decision_cloud']=trial[i]['cloud_sha256']
        q['next_choice']=None
        for j in range(i+1,len(nav)+1):
            later=nav[j-1]
            if not later or later['status']=='revalidated':
                continue
            q['next_choice']=event(later)
            actual=trial[j-1]['odom_xyyaw']
            tgt=r['intermediate_target']
            q['at_probe_end_on_next_decision']=bool(tgt and dist(actual[:2],tgt[:2])<1.e-6
                                                   and abs(remainder(actual[2]-tgt[2],tau))<1.e-6)
            break
        choices.append(q)
    one,two=read(BASE,'sources'),read(folder,'sources')
    changed=[k for k in sorted(set(one)|set(two)) if one.get(k)!=two.get(k)]
    divergence=min((v for k,v in first.items() if k.startswith('command.') and
                   k not in ('command.measured_cells','command.measured_pose')),default=None)
    linked=(None if not archives or not divergence else
            bool(common>=divergence and all(first.get('entity.'+k,divergence+1)>divergence
                for k in ['cloud_sha256','odom_xyyaw','turn_rad','signed_m'])))
    decision=([event(log[divergence-1]) for log in [refs,nav]] if divergence else None)
    return dict(reference=BASE.name,trial=folder.name,profile=profile(new),same_command_except_prefix_record=True,
        same_gpu_config=gpu(BASE)==gpu(folder),source_changes=changed,recorded_entities=len(trial),compared_commands=n,
        unmatched_control_versions=missing,first_differences=first,first_choice_divergence=divergence,
        decisions_at_divergence=decision,same_observations_through_divergence=linked,
        same_decisions_through_720=(None if n<720 else not divergence or divergence>720),
        continuous_identical_raw_pairs=common,probes=choices,latest_pose=trial[-1]['odom_xyyaw'],
        latest_stamp_ns=trial[-1]['stamp_ns'],post_shutdown_archive_available=archives,
        scope='Step k consumes observation k and leads to entity k+1. Raw comparison stops at the first input gap. '
              'The planned inverse is not counted as an executed return.')


if __name__=='__main__':
    p=ArgumentParser()
    p.add_argument('folder',type=Path)
    print(json.dumps(main(p.parse_args().folder),indent=2,allow_nan=False))
