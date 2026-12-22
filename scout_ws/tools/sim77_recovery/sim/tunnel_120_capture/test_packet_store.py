"""Single-threaded publisher emulation, using only old, immutable CDR observations."""
from collections import Counter
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import struct
import sys
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from packet_store import (ACTIONS, EXEC, HT, NAV, ODOM, PATH, TOPICS, TICK, PacketStore,
                          iter_commands, iter_wire, verify_store)
HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'pair87_capture'))
from packets import raw_pairs


SOURCE = HERE.parent/'tunnel_explorewirecmu01/observations/observations_0.db3'


def original():
    with closing(sqlite3.connect(SOURCE.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as con:
        for topic,data in con.execute('SELECT t.name,m.data FROM messages m '
                                      'JOIN topics t ON t.id=m.topic_id ORDER BY m.id'):
            if topic not in TOPICS:
                continue
            if topic in (NAV,EXEC,ACTIONS):
                n = struct.unpack_from('<I',data,4)[0]
                t = json.loads(data[8:8+n-1])['stamp_ns']
            else:
                sec,sub = struct.unpack_from('<iI',data,4)
                t = sec*10**9+sub
            yield topic,t,data


def expect_error(fn):
    try:
        fn()
    except (ValueError, RuntimeError, FileExistsError, KeyError) as ex:
        return type(ex).__name__
    raise AssertionError('corrupt or incomplete store accepted')


def write(root, count, source, *, offline=True, **kw):
    store = PacketStore(root,count,**kw)
    assert not store.ready()
    for k,t,raw in source:
        assert store.push(k,raw,offline=offline)
    result = store.close()
    assert result==store.close() and result['ready']==store.ready()
    assert expect_error(lambda: store.push(ODOM,b''))=='RuntimeError'
    return result


def audit(root):
    old,tail = root/'old',root/'missing_last'
    complete = write(old,61,(x for x in original() if x[1]<=61*TICK))
    assert complete['complete'] and not complete['error'] and not complete['loss']
    accepted = verify_store(old,61)
    assert accepted['files']==complete['files']
    assert accepted['commands']==accepted['pairs']==61 and accepted['received']==369
    assert accepted['counts']=={ODOM:61,HT:61,NAV:61,PATH:61,EXEC:125}
    assert accepted['missing_actions_ns']==list(range(TICK,62*TICK,TICK))
    assert expect_error(lambda: PacketStore(old,61))=='FileExistsError'
    assert expect_error(lambda: verify_store(old,62))=='ValueError'
    # Check every packet directly against the input. The reader under test must
    # not be its own reference for either cross-topic order or expected SHA.
    reference = {}
    wire = []
    commands = {}
    digest = sha256()
    first = []
    for k,t,b in original():
        if t>61*TICK:
            continue
        digest.update(sha256(b).digest())
        if k in (ODOM,HT):
            reference[k,t] = sha256(b).hexdigest()
        else:
            wire.append((k,t,b))
            if k in (NAV,PATH):
                commands[k,t]=b
        if t==TICK:
            first.append((k,t,b))
    assert accepted['cdr_order_sha256']==digest.hexdigest()
    pairs = 0
    for i,row in enumerate(raw_pairs(old/'rejection_cdr.zip'),1):
        assert set(row)=={HT,ODOM}
        assert all(sha256(b).hexdigest()==reference[k,i*TICK] for k,b in row.items())
        pairs += 1
    assert pairs==61
    stored = list(iter_wire(old))
    assert [(k,t,b) for _,k,t,b in stored]==wire
    multiplicity = Counter(t for k,t,b in wire if k==EXEC)
    assert Counter(multiplicity.values())=={2:58,3:3}
    current = list(iter_commands(old))
    assert len(current)==61
    for i,(stamp,nav,b) in enumerate(current,1):
        raw = commands[NAV,stamp]
        assert stamp==i*TICK and nav==json.loads(raw[8:8+struct.unpack_from('<I',raw,4)[0]-1])
        assert commands[PATH,stamp]==b
    incomplete = write(tail,62,original())
    assert incomplete['written']==371 and incomplete['continuous_pairs']==61
    assert not incomplete['complete'] and not incomplete['ready'] and incomplete['loss']==[]
    assert all(incomplete['missing_ns'][k]==[62*TICK] for k in (NAV,HT,PATH))
    assert not incomplete['missing_ns'][ODOM] and not incomplete['missing_ns'][EXEC]
    assert expect_error(lambda: verify_store(tail,62))=='ValueError'
    assert len(list(raw_pairs(tail/'rejection_cdr.zip')))==61
    # Reverse cross-topic ordering without changing the captured bytes.
    order = write(root/'reverse',1,reversed(first),offline=False)
    assert order['ready'] and verify_store(root/'reverse',1)['complete']
    # Independent optional-action diagnostic using command metadata from a real
    # navigation CDR. It is never counted as a recorded observation or HT score.
    b = commands[NAV,TICK]
    status = json.loads(b[8:8+struct.unpack_from('<I',b,4)[0]-1])
    def action(version,wrong_word=False):
        d = {k:status[k] for k in ('stamp_ns','plan_ns','version','ok','word')}
        d['version'] = version
        if wrong_word:
            d['word'] += '?'
        text = json.dumps(d,separators=(',',':')).encode()+b'\0'
        return ACTIONS,TICK,b'\0\1\0\0'+struct.pack('<I',len(text))+text+b'\0'*(-len(text)%4)
    assert write(root/'optional',1,[*first,action(1)])['complete']
    assert verify_store(root/'optional',1)['missing_actions_ns']==[]
    invalid = {}
    cases = {'duplicate':[*first,first[0]],'missing_exec':[x for x in first if x[0]!=EXEC],
             'missing_path':[x for x in first if x[0]!=PATH],
             'action_word_disagreement':[*first,action(1,wrong_word=True)],
             'action_bad_version':[*first,action(2)],'budget':first,
             'malformed':[*(x for x in first if x[0]!=PATH),(PATH,TICK,commands[PATH,TICK][:-4])]}
    for label,source in cases.items():
        folder = root/label
        summary=write(folder,1,source,**({'limit':10} if label=='budget' else {}))
        assert not summary['complete']
        assert summary['ready']==(label=='missing_exec')
        if label=='action_word_disagreement':
            assert summary['written']==len(source) and not summary['loss'] and summary['error']
            assert list(iter_wire(folder))[-1][-1]==source[-1][-1]
        if label in ('duplicate','action_bad_version','malformed'):
            assert summary['invalid_packets']==1 and summary['written']==len(source)
            row,=json.loads((folder/'wire.json').read_bytes())['invalid']
            with ZipFile(folder/'wire.zip') as bundle:
                assert bundle.read(row['name'])==source[-1][-1]
        invalid[label]=expect_error(lambda: verify_store(folder,1))
    # Corrupt a disposable copy after the readback. Both an index change and
    # a flipped ZIP byte must be detected, including at the final timestamp.
    path = old/'wire.json'
    data = path.read_bytes()
    doc = json.loads(data)
    doc['messages'][-1]['sha256']='0'*64
    path.write_text(json.dumps(doc))
    invalid['index_sha256']=expect_error(lambda: verify_store(old,61))
    path.write_bytes(data)
    with (old/'rejection_cdr.zip').open('r+b') as f:
        f.seek(290)
        bit=f.read(1)
        f.seek(290)
        f.write(bytes([bit[0]^1]))
    invalid['archive_bit_flip']=expect_error(lambda: verify_store(old,61))
    return dict(ok=True,source=str(SOURCE),scope='Historical Tunnel CDR only, stamps 1..61. The separate '
        'actions codec check reuses recorded navigation metadata. No DDS, simulator or GPU.',
        source_complete_prefix={k:v for k,v in accepted.items() if k not in ('files','missing_actions_ns')},
        missing_actions_in_source=len(accepted['missing_actions_ns']),raw_pairs_compatible=pairs,
        exec_messages_per_stamp=dict(Counter(multiplicity.values())),ordered_wire_records=len(stored),
        complete_command_pairs=len(current),old_full_archive=dict(written=incomplete['written'],
        raw_bytes=incomplete['raw_bytes'],missing_terminal_topics=[k for k in (ODOM,HT,PATH,NAV,EXEC)
        if incomplete['missing_ns'][k]],missing_terminal_ns=62*TICK,formal_verification_rejected=True),
        reverse_order_nonblocking=True,optional_actions_checked=True,
        invalid_cdr_preserved=['duplicate','action_bad_version','malformed'],rejected_cases=invalid)


def test_packet_store():
    with TemporaryDirectory(prefix='tunnel_cdr_check_',dir='/tmp/scout77dev') as tmp:
        assert audit(Path(tmp))['ok']


if __name__=='__main__':
    with TemporaryDirectory(prefix='tunnel_cdr_check_',dir='/tmp/scout77dev') as tmp:
        result=audit(Path(tmp))
    print(json.dumps(result,indent=2,allow_nan=False))
