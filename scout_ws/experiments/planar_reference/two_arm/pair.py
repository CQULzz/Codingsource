"""One-arm-at-a-time driver. 'inspect' is a passive CPU check and grants no right to start."""
from pathlib import Path
from collections import Counter
import argparse
import json
import os
import re
import sys
from admission import (ARMS,HERE,OUT,WS,SIM,PROTOCOL,OUTPUT,guard,authorize,check,static,
                       ticket,seal,reviewer,REVIEW,snapshot,free_paths)
from deploy import folders,load,keep,digest,compact
from costs import collect


def start(arm):
    data=check()
    state=authorize(arm,data)
    assert not any(os.getenv(k) for k in ('ROS_DISCOVERY_SERVER','CYCLONEDDS_URI','ROS_STATIC_PEERS',
            'COLCON_CURRENT_PREFIX','COLCON_PYTHON_EXECUTABLE','AMENT_CURRENT_PREFIX','COLCON_PREFIX_PATH'))
    assert not any(k.startswith('SCOUT_') and v for k,v in os.environ.items())
    assert set(os.environ.get('AMENT_PREFIX_PATH','').split(':'))<={'','/opt/ros/humble'}
    runtime=guard.ptystatus()
    host=guard.host_free()
    assert runtime['owner']==guard.ptystatus()['owner'] and free_paths(arm)
    keep(ticket(arm,'before'),dict(arm=arm,binding=digest(PROTOCOL),runtime=runtime,host=host,
         snapshot=state,when=guard.now(),binding_case=data['folders'][arm]))
    print('Foreground handoff',arm,runtime['owner'],flush=True)
    os.execv('/bin/bash',['/bin/bash',str(HERE/'arm.bash'),arm])


def signal_audit(folder):
    log,=(folder/'logs').glob('*/launch.log')
    lines=log.read_text().splitlines()
    interrupts=[float(x.split()[0]) for x in lines if 'user interrupted with ctrl-c (SIGINT)' in x]
    assert len(interrupts)==1
    forwarded=[re.search(r"to process\[([\w.]+)-\d+\]",x).group(1)
               for x in lines if "sending signal 'SIGINT'" in x]
    assert sorted(forwarded)==sorted(['gzserver','execute_path.py','perception','planner','audit'])
    assert not any("sending signal 'SIGTERM'" in x or "sending signal 'SIGKILL'" in x for x in lines)
    trace=[json.loads(line) for line in (folder/'trajectory.jsonl').read_bytes().splitlines()]
    return dict(log=str(log.relative_to(folder)),sha256=digest(log),sigint=interrupts[0],
                forwarded=forwarded,post_sigint_reports=[r['source_version'] for r in trace[1:]
                                                        if r['wall_ns']/1.e9>interrupts[0]])


def ledger(folder,arm,data,ends):
    """Read existing validated evidence. A missing original is never reconstructed."""
    spec=data['folders'][arm]
    assert str(folder)==spec['main']
    assert load(folder/'cmd.json')==spec['launch']
    locked=load(folder/'protocol.json')
    for k in ('capture','storage','goal','mission_origin'):
        assert locked[k]==data[k]
    assert locked['resolved']==data['cases']['tunnel193/'+arm] and locked['consumer']==spec['consumer']
    verified=load(folder/'validated.json')
    assert verified['arm']==arm and verified['case']=='tunnel193' and verified['directory']==str(folder)
    assert verified['consumer']==spec['consumer']
    released=load(folder/'released.json')
    for k in ('confirmed_pids','process_exits','GPU_use_released','domain'):
        assert ends[k]==released[k]
    assert len(set(ends['confirmed_pids'].values()))==5
    scope={'__name__':'planar_evaluator','__file__':str(REVIEW)}
    exec(compile(reviewer(),'<planar_close>','exec'),scope)
    scope.update(D=OUTPUT,DRIVER=OUT,PIN=digest(PROTOCOL),ARMS=ARMS,CASES=('tunnel193',))
    report,_=scope['verified']('tunnel193',arm)
    assert report['reports']>0 and report['reason']==verified['reason']
    assert report['confirmed']==verified['success']
    rows=[json.loads(x)['result'] for x in (folder/'receipts.jsonl').read_bytes().splitlines()]
    amounts=collect(rows,arm)
    assert len(rows)==report['reports'] and amounts['totals']['admitted']==verified['queries']
    report['absent_legacy_ms']={k:[r['version'] for r in rows if k not in r] for k in ('map_ms','planner_ms')}
    report['counted_totals']=amounts['totals']
    report['maintenance_interrupted_at']=[r['version'] for r in rows if r['planar_account']['plan'] is None]
    report['accounting_scope']=('Use counted_totals for maintenance. The parent search_work has no snapshot '
                                'if maintenance itself stopped at the frame limit.')
    report['query_reasons']=Counter(q.get('reason',q['status']) for r in rows
                                    for q in r.get('direct_search',{}).get('queries',[]))
    report['wire_extra_ns']=load(folder/'wire_check.json')['extra_ns']
    return report


def close(arm):
    data=check()
    before=load(ticket(arm,'before'))
    assert before['arm']==arm and before['binding']==digest(PROTOCOL)
    assert not any(os.path.lexists(ticket(arm,k)) for k in ('after','rejected'))
    owner=before['runtime']['details']['me']['pid']
    assert not Path('/proc',str(owner)).exists(), 'supervisor has not exited'
    folder,consumer=folders(arm)
    sys.path.insert(0,str(SIM/'door_followup'))
    from release import confirm
    # Missing proof of safe release is never converted to acceptance.
    host=guard.host_free()
    outcome=dict(arm=arm,when=guard.now(),binding=digest(PROTOCOL),host=host,
                 before_sha256=digest(ticket(arm,'before')),supervisor_absent=owner,
                 accepted=False,lock_released=host['lock_released'],GPU_use_released=None)
    try:
        ends=confirm(folder)
        outcome.update(launch=ends,signals=signal_audit(folder))
        finished=load(ticket(arm,'driver_ok'))
        assert finished['arm']==arm and finished['binding']==before['binding'] and finished['pid']==owner
        assert finished['validated']==digest(folder/'validated.json')
        outcome.update(driver_sha256=digest(ticket(arm,'driver_ok')))
        outcome['verified']=ledger(folder,arm,data,ends)
        files={}
        for root in (folder,consumer):
            assert root.resolve()==root and root.is_dir()
            for f in sorted(root.rglob('*')):
                assert not f.is_symlink()
                if f.is_file():
                    files[str(f.relative_to(OUTPUT))]=digest(f)
        host_end=guard.host_free()
        outcome.update(files=files,host_end=host_end,accepted=True,GPU_use_released=True,when=guard.now())
    except Exception as exc:
        outcome.update(reason=repr(exc),accepted=False)
        keep(ticket(arm,'rejected'),outcome)
        raise
    keep(ticket(arm,'after'),outcome)
    return dict(arm=arm,accepted=True,confirmed=outcome['verified']['confirmed'],
                reason=outcome['verified']['reason'],reports=outcome['verified']['reports'],
                post_sigint=outcome['signals']['post_sigint_reports'],GPU_use_released=True,
                after=str(ticket(arm,'after')))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('seal','inspect','start','close'),default='inspect',nargs='?')
    parser.add_argument('arm',choices=ARMS,nargs='?')
    args=parser.parse_args()
    if (args.action in ('start','close'))!=(args.arm is not None):
        parser.error('only start and close take exactly one profile')
    if args.action=='start':
        start(args.arm)
    else:
        result=close(args.arm) if args.action=='close' else seal() if args.action=='seal' else static()
        print(json.dumps(result,indent=2,ensure_ascii=False))


if __name__=='__main__':
    main()
