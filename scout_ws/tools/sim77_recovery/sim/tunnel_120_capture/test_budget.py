"""Only CPU reads of real historical reports, commands and poses. No ROS context."""
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from hashlib import sha256
import json
from budget import Budget, TICK, save_once, file_hash
from stage import render
from stage_planner import render as render_planner

HERE=Path(__file__).resolve().parent
SIM=HERE.parent
BASE=HERE.parents[2]/'src'
OLD=SIM/'indoor_door_probe01/trajectory.jsonl'
TICKS=SIM/'path_ticks.AQnGQM55/pair_path_ticks/feedback/trajectory.jsonl'


def denied(call):
    try:
        call()
    except (RuntimeError,FileExistsError):
        return True
    raise AssertionError('unauthorized step or archive accepted')


def exercise(trace,count):
    # The next row of a longer historical run carries the actual status received
    # for this row. This is a budget component test, never a new terminal receipt.
    data=trace.read_bytes().splitlines(keepends=True)
    rows=list(map(json.loads,data))
    assert count<len(rows)
    gate=Budget(count)
    counter=Counter()
    for i,q in enumerate(rows[:count],1):
        d,a=q['signed_m'],q['turn_rad']
        gate.authorize((i-1)*TICK,d,a)
        assert denied(lambda:gate.authorize((i-1)*TICK,d,a))
        gate.readback(q['stamp_ns'])
        next_row=rows[i]
        report=next_row['source_status']
        assert next_row['source_version']==i and next_row['nav_ack_ns']==next_row['source_plan_ns']==i*TICK
        assert denied(lambda:gate.authorize(i*TICK,0.,0.))
        assert denied(lambda:gate.accept(i*TICK,q['odom_xyyaw'],rows[i-1]['source_status'],report['path_poses']))
        assert denied(lambda:gate.accept(i*TICK,q['odom_xyyaw'],report,report['path_poses']+1))
        gate.accept(i*TICK,q['odom_xyyaw'],report,report['path_poses'])
        assert denied(lambda:gate.accept(i*TICK,q['odom_xyyaw'],report,report['path_poses']))
        if not report['ok']:
            assert denied(lambda:gate.authorize(i*TICK,.04,0.))
        assert gate.locked==(i==count)
        counter['accepted' if report['ok'] else 'refused']+=1
        if i>1:
            counter['translate' if d else 'rotate' if a else 'hold']+=1
    assert denied(lambda:gate.authorize(count*TICK,0.,0.))
    assert denied(lambda:gate.authorize(count*TICK,.04,0.))
    assert denied(lambda:gate.readback((count+1)*TICK))
    with TemporaryDirectory(dir='/tmp/scout77dev') as tmp:
        path=Path(tmp)/'component.jsonl'
        path.write_bytes(b''.join(data[:count]))
        signature=gate.terminal(json.dumps(report),q['odom_xyyaw'],[q['x'],q['y'],q['yaw']],
            report['path_poses'],'offline-component-test-only',path)
        assert signature['frames']==count and signature['intervals']==count-1
        assert signature['motion_issued'] is False and signature['trajectory_sha256']==file_hash(path)
        out=Path(tmp)/'test.json'
        save_once(out,signature)
        assert json.loads(out.read_bytes())==signature
        assert denied(lambda:save_once(out,signature))
    return dict(input=str(trace.relative_to(SIM)),sha256=file_hash(trace),existing_rows=len(rows),prefix=count,
                intervals=count-1,post_budget_step_rejected=True,duplicate_and_wrong_ack_rejected=True,
                refused_motion_rejected=True if counter['refused'] else None,counts=counter)


if __name__=='__main__':
    print(json.dumps(dict(scope='Component tests on prefixes of prior real Indoor runs. No new observations, endpoint claims or performance scores.',
        rendered_controller=sha256(render(BASE/'scout_sim/scripts/execute_path.py')).hexdigest(),
        rendered_planner=sha256(render_planner(BASE/'scout_navigation/scout_navigation/node.py')).hexdigest(),
        tunnel_limit=Budget(1201).limit,tare_limit=Budget(391).limit,
        checks=[exercise(OLD,391),exercise(OLD,946),exercise(TICKS,389)]),indent=2))
