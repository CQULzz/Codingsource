"""Reproducible minimal offline import bundle. Contains no launch runner, status records or observations."""
import argparse
from pathlib import Path
import sys
import ast
import json
import zipfile
import hashlib
import re
import os
for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[k]='1'
from seal import E, P, NAV, V, SEAL, pin, digest, sha, compact
FROZEN='634541b9dce2d3e15ff46d141b56b9410165beb78587fa4cbcc7251e0a9336e9'


def main():
    a=argparse.ArgumentParser()
    a.add_argument('--out',required=True)
    label=a.parse_args().out
    assert re.fullmatch('[A-Za-z0-9_-]+',label)
    manifest=json.loads(pin(E/'v32_cpu/frozen/seal.json',FROZEN))
    original=json.loads(pin(V/'seal.json',SEAL))
    assert manifest['version']==SEAL
    for key,d in manifest['decisions'].items():
        assert digest(E/'v32_cpu/frozen'/(key+'.jsonl'))==d
    assert digest(E/'v32_cpu/frozen/private_overlay.diff')==manifest['overlay_diff_sha256']
    files={'planar_reference/__init__.py':b''}
    for rel,expected in manifest['runtime'].items():
        b=pin(P/rel,expected)
        ast.parse(b)
        files['planar_reference/'+rel]=b
    out=E/'v32_cpu'/(label+'.zip')
    with zipfile.ZipFile(out,'x',compression=zipfile.ZIP_STORED) as z:
        for name,b in sorted(files.items()):
            item=zipfile.ZipInfo(name,date_time=(1980,1,1,0,0,0))
            item.create_system=3
            item.external_attr=0o100644<<16
            z.writestr(item,b)
    sys.path[:0]=[str(out),str(NAV)]
    from planar_reference.price_review.bounded import Engine
    from scout_navigation.engine import Engine as Original
    for name,entry in manifest['parameters'].items():
        params=entry['projected_parameters']
        kw={k:params[k] for k in ('sim_prior','mode','policy','search_profile','prefix_profile','update_profile',
                                  'scanner_profile','action_budget')}
        p=Engine(params['default_goal'],**kw)
        assert p.search_profile==name and p.action_budget==16384
        try:
            Original(params['default_goal'],**kw)
        except ValueError as exc:
            assert 'unknown search profile' in str(exc)
        else:
            raise AssertionError('original installed engine unexpectedly modified')
    observed={}
    for name,module in list(sys.modules.items()):
        if name.startswith('planar_reference'):
            f=module.__file__
            assert f.startswith(str(out)+'/')
            observed[name]=f[len(str(out))+1:]
        elif name.startswith('scout_navigation'):
            f=Path(module.__file__).resolve()
            assert f.is_relative_to(NAV) and digest(f)==original['installed'][str(f.relative_to(NAV.parents[3]))]
    assert set(observed.values())==set(files)
    assert not ({'rclpy','launch','launch_ros','cupy','torch'}&set(sys.modules))
    record=dict(files={k:sha(b) for k,b in files.items()},sha256=digest(out),frozen_seal=FROZEN,
                source=digest(Path(__file__)),bytes=out.stat().st_size,imported=observed,original_unchanged=True,
                no_ros=True,profiles=list(manifest['parameters']))
    with (E/'v32_cpu'/(label+'.json')).open('xb') as fp:
        fp.write(compact(record)+b'\n')
    print(record['bytes'],record['sha256'])


if __name__=='__main__':
    main()
