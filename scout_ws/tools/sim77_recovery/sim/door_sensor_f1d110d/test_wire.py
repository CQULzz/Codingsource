"""Exercise the bounded wire recorder on real archived messages. No ROS participants."""
import json
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
from contextlib import closing
from wire import Wire,TOPICS,STATUS,PATH,check,TICK

folder=Path(__file__).resolve().parents[1]/'indoor_farwirecmu01'
db=folder/'observations/observations_0.db3'
expected={r['result']['stamp_ns']:r['result'] for r in map(json.loads,(folder/'audit.jsonl').open()) if r['topic']=='navigation_status'}
rec=Wire()
with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as con:
    for name,data in con.execute('SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id ORDER BY m.id'):
        if name in TOPICS:rec.pair(name,data)
        elif name in (STATUS,PATH):rec.receive(name,data)
with TemporaryDirectory(dir='/tmp/scout77dev') as t:
    dst=Path(t)
    meta=rec.save(dst)
    summary,index=check(dst,expected)
assert len(expected)==82==summary['matched_both']
assert summary['last_pair_ns']==82*TICK and meta['incomplete']==[83*TICK]
assert summary['all_executor_receipts_matched'] and summary['complete_tail'] and not summary['pair_errors']
print(json.dumps(dict(scope='Offline. Historic raw CDR vs historic audit JSON, not live executor.',source=str(db),
    expected=len(expected),pairs=summary['matched_both'],last_complete_ns=summary['last_pair_ns'],
    expected_matches=not summary['conflicts'],last_pair=summary['last_pair'],unpaired_ns=meta['incomplete']),indent=2))
