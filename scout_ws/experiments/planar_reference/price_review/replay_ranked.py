"""Same frozen progress replay up to the first control or permission discrepancy."""
from cost_audit import (DST,REG,HERE,ROOT,OUT,PROFILES,compact,sha,read,persist,stable,ledger,
                        json, re, argparse)
import replay
from planar_reference.price_review import bounded
from pathlib import Path
import sys


def run(name):
    proof = read(DST/'equality.json')
    assert proof['registration']==REG and proof['all_equal'] and len(proof['v28_candidates'])==24
    for file,h in proof['source'].items():
        assert sha((HERE/file).read_bytes())==h
    assert replay.sources()==read(ROOT/'checked/source.json')['sources']
    local = bounded.isolated(replay.runner, create=bounded.create)
    assert local.__code__ is replay.runner.__code__
    folder = DST/name
    folder.mkdir()
    source = {p.name:sha(p.read_bytes()) for p in HERE.glob('*.py')}
    manifest = dict(registration=REG,sources=source,upstream=read(ROOT/'checked/source.json'),
                    proof_sha256=sha((DST/'equality.json').read_bytes()),variant='fixed_xy_exact_dominance')
    persist(folder/'source.json',manifest)
    results=[]
    for profile in PROFILES:
        summary=local(folder,profile)
        rows=list(map(json.loads,(folder/(profile+'.jsonl')).read_bytes().splitlines()))
        for ref in (1,28):
            v=rows[ref-1]['verdict']
            assert v['version']==ref and v['status']=='verified_prefix'
            if ref==28:
                expected=next(a for a in proof['v28_candidates'] if a['profile']==profile and a['rank']==1)
                assert v['word']==expected['plan']['word']
                q=v['direct_search']['queries'][1]
                assert q['xy_sha256']==expected['xy_sha']
                assert q['requests']==expected['ranked_units']+2
                assert v['direct_search']['ordered_ports']==read(DST/'price.json')['planar'][profile]['ports']
        summary.update(ledger=ledger(profile,rows),content_sha256_no_time=sha(compact(stable(rows))))
        persist(folder/(profile+'.json'),summary)
        results.append(dict(profile=profile,last=summary['last_input'],sha=summary['content_sha256_no_time']))
    assert not ({'rclpy','cupy','torch'} & set(sys.modules))
    persist(folder/'complete.json',dict(results=results,hashes={p.name:sha(p.read_bytes()) for p in sorted(folder.iterdir())}))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',required=True)
    name=parser.parse_args().out
    assert re.fullmatch('[A-Za-z0-9_-]+',name)
    run(name)
