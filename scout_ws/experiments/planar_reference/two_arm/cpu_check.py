"""Identical frozen replay gate, using only the counted installation until first control divergence."""
import argparse
import inspect
import re
import sys
from deploy import HERE,OUT,NAV,INSTALL,BUNDLE,VAULT,ARMS,check_deployment,cpu,sha,compact,load,keep,digest


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',required=True)
    label=parser.parse_args().out
    assert re.fullmatch('[A-Za-z0-9_]+',label) and label.startswith('cpu_')
    dest=OUT/label
    assert not dest.exists()
    deploy=check_deployment()
    old=load(BUNDLE/'frozen/seal.json')
    assert not any(k.startswith(('planar_reference','scout_navigation')) for k in sys.modules)
    sys.path.insert(0,str(NAV))
    from planar_reference.measurement import Engine, InstrumentedSearch, AccountingLayer
    from planar_reference.price_review.bounded import Engine as Parent, RankedSearch
    from planar_reference.four77_adapter.adapter import PATCH
    from scout_navigation.work import BudgetExhausted,CandidateBudget
    assert sha(PATCH.encode())==load(VAULT/'price_review/candidates.json')['private_engine_patch_sha']
    assert Engine._ingest.__code__ is Parent._ingest.__code__
    assert Engine._ingest.__globals__['PlanarSearch'] is InstrumentedSearch
    assert InstrumentedSearch.plan is RankedSearch.plan
    # No terrain mock or commands. Exercise admission exceptions on the bare counter only.
    counter=object.__new__(AccountingLayer)
    counter.reset(2)
    counter.share(2)
    counter.charge()
    try:
        counter.charge()
    except CandidateBudget:
        assert counter.requests==1 and counter.slice_denied==1
    else:
        raise AssertionError('per-goal admission regression')
    counter.release()
    counter.charge()
    try:
        counter.charge()
    except BudgetExhausted:
        assert counter.requests==2 and counter.frame_denied==1
    else:
        raise AssertionError('per-frame admission regression')
    source=inspect.getsource(cpu.run)
    needle='from planar_reference.price_review.bounded import Engine, RankedSearch'
    assert source.count(needle)==1
    # Use the installed executor source. All other replay inputs, checks and stopping conditions stay unchanged.
    scope=dict(vars(cpu),INSTALL=INSTALL)
    exec(compile(source.replace(needle,'from planar_reference.measurement import Engine, RankedSearch'),
                 '<two_arm installed CPU verifier>','exec'),scope)
    upstream=load(VAULT/'price_review/ranked_a/source.json')
    dest.mkdir()
    report={}
    for proof in old['profiles']:
        arm=proof['profile']
        params=deploy['cases']['tunnel193/'+arm]['params']
        observed={}
        def strip(row):
            if 'planar_account' in row:
                k=row['version']
                obs={z:row[z] for z in ('version','stamp_ns','search_profile','status','ok','action_work','direct_search','planar_account')}
                assert k not in observed or compact(observed[k])==compact(obs)
                observed[k]=obs
                row={z:y for z,y in row.items() if z!='planar_account'}
            return cpu.clean(row)
        steps=scope['run'](arm,params,strip,proof,upstream)
        raw=b''.join(compact(q)+b'\n' for q in steps)
        assert sha(raw)==old['decisions'][arm]
        assert list(observed)==list(range(1,len(steps)+1))
        data=b''.join(compact(q)+b'\n' for q in observed.values())
        with (dest/(arm+'.jsonl')).open('xb') as f:
            f.write(data)
        report[arm]=dict(reports=len(steps),first_control_difference=steps[-1]['v'],decision_sha256=sha(raw),
                         counted_report_sha256=sha(data),all_decisions_match=True)
        print(arm,report[arm],flush=True)
    assert tuple(report)==ARMS
    modules={}
    for name,mod in list(sys.modules.items()):
        if name.startswith(('planar_reference','scout_navigation')):
            path=cpu.Path(mod.__file__).resolve()
            assert path.is_relative_to(NAV)
            key=str(path.relative_to(INSTALL))
            assert digest(path)==deploy['installed'][key]
            modules[name]=key
    assert not ({'rclpy','launch','launch_ros','cupy','torch','gazebo_msgs'}&set(sys.modules))
    keep(dest/'pass.json',dict(arms=report,modules=modules,script=digest(HERE/'cpu_check.py'),
        deployment=digest(OUT/'deployment.json'),exceptions_checked=['slice','frame'],
        end='first control divergence inclusive, no downstream inputs',executed=False))


if __name__=='__main__':
    main()
