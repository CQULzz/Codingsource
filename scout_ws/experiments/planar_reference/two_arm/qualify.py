"""Check actual archived inputs, guard conditions and source bindings. No launch import or execution."""
from pathlib import Path
import ast
import json
import math
import os
import sys
from importlib import metadata
from admission import (ARMS,REF,ref,driver,reviewer,freeze,snapshot,authorize,
                       guard,PACKAGES,PROTOCOL)
from deploy import (cpu,WS,OUT,VAULT,NAV,INSTALL,P,REVIEW,HERE,digest,load,pin,keep,
                    V,OUTPUT,sha,folders,compact)
from pair import signal_audit


def historical():
    archive=cpu.ARM
    assert digest(archive/'validated.json')=='8c859fe13a9c686a178894e2ecbce76fba424e6c962a8dda60ee53fbb5078bcf'
    signals=signal_audit(archive)
    scope={'__name__':'ledger_fixture','__file__':str(REVIEW)}
    exec(compile(reviewer(),'<planar_close>','exec'),scope)
    record,rows=scope['verified']('tunnel193','baseline')
    assert record['seal']==cpu.SEAL and record['reports']==235 and record['confirmed'] and len(rows)==235
    return dict(only_original_completed_baseline=True,assessed_by_original_name=True,
                driver=record['seal'],reports=record['reports'],matched_packets=record['matched_packets'],
                signals=signals,trajectory=record['trajectory_sha'])


def compare():
    ref=VAULT/'price_review/equality.json'
    eq=json.loads(pin(ref,'7793645fca364d00eba4f5ce9bc8f3f199b6d015cffd2691b22ec6446fb38b93'))
    assert eq['all_equal'] and eq['total_labels']==1664 and eq['skipped_with_proof']==3177
    for k,v in eq['source'].items():
        assert digest(P/'price_review'/k)==v
    rows=eq['paired_single_state']+eq['v28_candidates']
    assert sum(q.get('labels_compared',0) for q in rows)==eq['total_labels']
    assert sum(q.get('documented_skips',0) for q in rows)==eq['skipped_with_proof']
    for q in rows:
        if q.get('plan'):
            assert q['xy_sha']==q['plan']['reproduced_xy_sha256']
    sys.path.insert(0,str(NAV))
    from scout_navigation import lattice as T
    assert len(T.V)==16 and T.CMDS=='FR+-'
    categories={cmd:min(T.ns(h,cmd) for h in range(16)) for cmd in T.CMDS}
    assert min(categories.values())>0
    return dict(reference=digest(ref),labels=eq['total_labels'],skipped=eq['skipped_with_proof'],
                min_integer_prices=categories,proof_limit='one fixed XY string, map, step and terminal state only')


def bindings(data):
    assert data['effective_study']==ref['effective_sha256']
    assert data['installed']['scout_sim/lib/libscout_aede.so']==data['plugin']['sha256']
    assert (HERE.parents[2]/'evidence/garage/planar_reference_01/two_arm/install')==INSTALL
    script=(HERE/'arm.bash').read_text()
    original=(REF/'arm.bash').read_text()
    prefix='export ROS_DOMAIN_ID='
    end='source /opt/ros/humble/setup.bash'
    assert script.split(prefix)[1].split(end)[0]==original.split(prefix)[1].split(end)[0]
    assert 'source "$PWD/evidence/garage/planar_reference_01/two_arm/install/local_setup.bash"' in script
    assert 'exec /usr/bin/python3 -B "$here/bound.py" "$@"' in script
    assert not (guard.FG/'preflight.py').exists()
    for package in PACKAGES:
        assert (INSTALL/package/'share/ament_index/resource_index/packages'/package).is_file()
    hook=INSTALL/'scout_navigation/share/scout_navigation/hook/pythonpath.dsv'
    assert hook.read_text().strip()=='prepend-non-duplicate;PYTHONPATH;lib/python3.10/site-packages'
    dist,=metadata.distributions(path=[str(NAV)],name='scout-navigation')
    entry,=[e for e in dist.entry_points if e.name=='planner']
    assert entry.value=='scout_navigation.node:main'
    assert os.access(INSTALL/'scout_navigation/lib/scout_navigation/planner',os.X_OK)
    # Static proof of distribution, direct resolver and single-arm driver connections.
    tree=ast.parse(driver())
    names,=[a.names for a in tree.body if isinstance(a,ast.ImportFrom) and a.module=='preflight']
    needed={x.name for x in names}
    defs=set()
    for node in ast.parse((HERE/'preflight.py').read_bytes()).body:
        if isinstance(node,ast.ImportFrom):
            defs.update(a.asname or a.name for a in node.names)
        if isinstance(node,ast.Assign):
            defs.update(t.id for t in node.targets if isinstance(t,ast.Name))
        if isinstance(node,ast.FunctionDef):
            defs.add(node.name)
    assert needed<=defs,needed-defs
    assert 'all' not in ARMS
    assert snapshot()['unused']==dict.fromkeys(ARMS,True) and not os.path.lexists(OUTPUT)
    authorize(ARMS[0],data)
    try:
        authorize(ARMS[1],data)
    except FileNotFoundError as e:
        assert Path(e.filename)==OUT/(ARMS[0]+'_after.json')
    else:
        raise AssertionError('missing first close was accepted')
    return dict(runtime_entry=entry.value,static_driver_imports=sorted(needed),only_primary_admissible=True,
                assembly_verified_without_ros=True,verified_devnull_driver=ref['effective_sha256'])


if __name__=='__main__':
    assert not PROTOCOL.exists()
    spec=freeze()
    result=dict(bindings=bindings(spec),archive_fixture=historical(),proof=compare(),
                deployment=digest(OUT/'deployment.json'),order=ARMS,launch_resolved=False,online_run=False,
                process_probe=False,lock_acquired=False,other_arm_started=False)
    assert not ({'rclpy','launch','launch_ros','gazebo_msgs','cupy','torch'}&set(sys.modules))
    keep(OUT/'qualification.json',result)
    print(json.dumps(result,indent=2))
