"""Passive CDR archive for the flat Tunnel experiment. Does not import or start ROS.

The callback takes no disk or compression work. A single writer retains receive
order across both ZIPs. Packet loss in middleware before push() must be checked
against the controller and planner logs independently.
"""
from collections import Counter
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
import struct
from threading import Lock, Thread
import time
from zipfile import ZipFile, ZIP_DEFLATED

TICK = 100_000_000
HT, ODOM, NAV, PATH, EXEC, ACTIONS = TOPICS = tuple('/scout/' + name for name in
    ('ht', 'odom', 'navigation_status', 'path', 'execution_status', 'actions'))
PAIRS = (HT, ODOM)
REQUIRED = (HT, ODOM, NAV, PATH)
NAMES = ('rejection_cdr', 'wire')
MAX_PACKET = 8 * 2**20


def _check(value, reason):
    if not value:
        raise ValueError(reason)


def _digest(path):
    h = sha256()
    with path.open('rb') as f:
        for data in iter(lambda: f.read(1024*1024), b''):
            h.update(data)
    return h.hexdigest()


def _write_manifest(path, obj):
    # Create exclusively. A partial manifest is never a successful close.
    with path.open('x') as f:
        json.dump(obj, f, sort_keys=True, separators=(',', ':'), allow_nan=False)
        f.write('\n')
        f.flush()
        os.fsync(f.fileno())


def _integer(n):
    return type(n) is int


def _u32(b, off):
    return struct.unpack_from('<I', b, off)[0]


def _string(b, off, value):
    raw = value.encode() + b'\0'
    _check(_u32(b, off) == len(raw) and b[off+4:off+4+len(raw)] == raw, 'expected ' + value)
    return off + 4 + ((len(raw)+3) & -4)


def _grid(b):
    # Frozen 16-layer, world-aligned 241 x 241 map. Skip the floats, never re-encode them.
    names = ('h', 'ph', 'me', 'v', 'ob', 'hard', 'fresh', 'expired', *(f's{i}' for i in range(8)))
    spec = struct.unpack_from('<10d', b, 20)
    _check(all(map(math.isfinite, spec)) and all(abs(x-y)<1.e-7 for x,y in
           zip(spec[:3], (.04,9.64,9.64))) and spec[6:] == (0.,0.,0.,1.), 'GridMap geometry')
    _check(_u32(b,100) == len(names), 'GridMap layers')
    p = 104
    for key in names:
        p = _string(b,p,key)
    _check(_u32(b,p)==1, 'basic layers')
    p = _string(b,p+4,'h')
    _check(_u32(b,p)==len(names), 'GridMap arrays')
    p += 4
    for _ in names:
        _check(_u32(b,p)==2, 'array dimensions')
        p += 4
        for label, stride in (('column_index',241*241), ('row_index',241)):
            p = _string(b,p,label)
            _check(struct.unpack_from('<II',b,p)==(241,stride), 'invalid grid stride')
            p += 8
        _check(struct.unpack_from('<II',b,p)==(0,241*241), 'invalid grid size')
        p += 8 + 4*241*241
    _check(len(b)==p+4 and _u32(b,p)==0, 'grid extent or origin offset')


def _pose(b, off):
    p = struct.unpack_from('<7d',b,off)
    _check(all(map(math.isfinite,p)) and abs(p[3])+abs(p[4])<1e-6
           and abs(p[5]**2+p[6]**2-1.)<1e-6, 'invalid planar pose')
    return (p[0],p[1],math.remainder(2*math.atan2(p[5],p[6]),math.tau))


def _decode(topic, b, count):
    """Inspect the exact CDR layout emitted by this frozen Humble installation."""
    _check(topic in TOPICS and 8 <= len(b) <= MAX_PACKET and b[:4]==b'\0\1\0\0', 'topic or CDR encoding')
    item = None
    if topic in (NAV, EXEC, ACTIONS):
        end = 8+_u32(b,4)
        _check(9 <= end <= len(b) <= ((end+3)&-4) and b[end-1]==0, 'CDR String extent')
        item = json.loads(b[8:end-1])
        _check(isinstance(item,dict), 'expected JSON object')
        t = item['stamp_ns']
    else:
        sec,sub = struct.unpack_from('<iI',b,4)
        _check(sec>=0 and sub<10**9, 'invalid CDR timestamp')
        t = sec*10**9+sub
        _string(b,12,'map')
    _check(_integer(t) and 0<t<=count*TICK and not t%TICK, 'unexpected stamp '+str(t))
    if topic in (NAV,ACTIONS):
        _check(_integer(item.get('version')) and item['version']==t//TICK
               and _integer(item.get('plan_ns')) and item['plan_ns']==t
               and type(item.get('ok')) is bool and isinstance(item.get('word'),str), 'invalid command version/stamp')
        if topic==NAV:
            _check(_integer(item.get('map_ns')) and item['map_ns']==t and _integer(item.get('path_poses'))
                   and item['path_poses']>=0 and item.get('status')!='input_rejected', 'missing valid map verdict')
    elif topic==EXEC:
        source = item['path_stamp_ns']
        _check(_integer(source) and (source==-1 or 0<source<=t and not source%TICK)
               and isinstance(item.get('state'),str), 'execution source or state')
        if 'source_version' in item:
            _check(_integer(item['source_version']) and item['source_version']*TICK==source,
                   'execution source version')
    elif topic==PATH:
        item = _u32(b,20)
        _check(len(b)==(28+72*item if item else 24), 'Path size')
        # After the first 4-byte alignment gap, all remaining PoseStamped records use 72 bytes.
        for i in range(item):
            offset = 24 if i==0 else 28+72*i
            _check(b[offset:offset+16]==b[4:20], 'path pose header')
            _pose(b,44+72*i)
    elif topic==HT:
        _grid(b)
    else:
        _check(len(b)==724, 'Odometry size')
        _string(b,20,'base_footprint')
        item = _pose(b,44)
    return t,item


def _wire_name(seq,topic):
    return f'{seq:08d}/{topic.rsplit("/",1)[-1]}.cdr'


def _pair_name(t,topic):
    return f'{t}/{topic.rsplit("/",1)[-1]}.cdr'


def _check_join(t, nav, path_n, action=None):
    _check(nav['path_poses']==path_n and nav['ok']==(path_n>0), f'path/verdict mismatch at {t}')
    if action is not None:
        _check(all(action[k]==nav[k] for k in ('version','stamp_ns','plan_ns','ok','word')),
               f'action/verdict mismatch at {t}')


class PacketStore:
    """Single-producer or serialized ROS callbacks. Call close after stopping subscriptions."""
    def __init__(self, root:Path, count:int, *, limit=8*2**30):
        _check(_integer(count) and count>0 and _integer(limit) and limit>0, 'count/limit')
        self.root, self.count, self.limit = Path(root),count,limit
        self.root.mkdir(parents=True,exist_ok=True)
        self._files = [self.root/(name+'.zip') for name in NAMES]
        for p in self._files:
            if p.exists() or p.with_suffix('.json').exists():
                raise FileExistsError(p)
        self._archives = []
        try:
            for p in self._files:
                self._archives.append(ZipFile(p,'x',ZIP_DEFLATED,compresslevel=1))
        except Exception:
            for db in self._archives:
                db.close()
            raise
        self._lock = Lock()
        self._closed = False
        self._summary = None
        self._received = self._written = self._raw = self._stored = 0
        self._counts = Counter()
        self._by_topic = {topic:set() for topic in TOPICS}
        self._rows, self._wire, self._invalid = {}, [], []
        self._pending = {}
        self._errors, self._gaps = [], []
        self._q = Queue(maxsize=24)
        self._thread = Thread(target=self._consume,name='tunnel-cdr-writer',daemon=True)
        self._thread.start()

    @property
    def error(self):
        return self._errors[0] if self._errors else None

    @property
    def counts(self):
        """A snapshot for waiting until every publisher-side feedback entry was recorded."""
        return dict(self._counts)

    def push(self,topic,raw:bytes,*,offline=False):
        with self._lock:
            if self._closed:
                raise RuntimeError('push after close')
            self._received += 1
            seq = self._received
            try:
                if topic not in TOPICS or not isinstance(raw,bytes) or not 0<len(raw)<=MAX_PACKET:
                    raise ValueError('unknown topic, mutable data or invalid size')
                self._q.put((seq,time.time_ns(),topic,raw),block=offline)
                return True
            except (Full,ValueError) as ex:
                self._gaps.append(seq)
                self._errors.append(f'{seq}: {str(ex) or "queue full"}')
                return False

    def _consume(self):
        while True:
            item = self._q.get()
            if item is None:
                return
            seq,received,topic,b = item
            try:
                # Safe upper bound on the compressed member payload before writing it.
                n = len(b)
                bound = n + (n>>12) + (n>>14) + (n>>25) + 13
                _check(self._stored+bound<=self.limit, 'archive payload budget')
                try:
                    t,value = _decode(topic,b,self.count)
                    _check(topic==EXEC or t not in self._by_topic[topic], 'duplicate '+topic+' '+str(t))
                except Exception as ex:
                    # Preserve out-of-contract input verbatim. It must not replace the first valid packet.
                    db = self._archives[1]
                    name = 'invalid/'+_wire_name(seq,topic)
                    db.writestr(name,b)
                    self._stored += db.getinfo(name).compress_size
                    self._invalid.append(dict(name=name,topic=topic,seq=seq,received_ns=received,
                                              bytes=n,sha256=sha256(b).hexdigest(),reason=str(ex)))
                    self._raw += n
                    self._written += 1
                    self._errors.append(f'{seq} {topic}: {type(ex).__name__}: {ex}')
                    continue
                idx = 0 if topic in PAIRS else 1
                name = _pair_name(t,topic) if idx==0 else _wire_name(seq,topic)
                db = self._archives[idx]
                db.writestr(name,b)
                self._stored += db.getinfo(name).compress_size
                entry = dict(name=name, topic=topic, seq=seq, received_ns=received, stamp_ns=t,
                             sha256=sha256(b).hexdigest(), bytes=n)
                if idx==0:
                    self._rows.setdefault(t,{})[topic]=entry
                else:
                    self._wire.append(entry)
                self._raw += n
                self._counts[topic] += 1
                self._by_topic[topic].add(t)
                if topic in (NAV,PATH,ACTIONS):
                    row = self._pending.setdefault(t,{})
                    row[topic] = ({k:value[k] for k in ('version','stamp_ns','plan_ns','ok','word','path_poses')}
                                  if topic==NAV else value)
                    if NAV in row and PATH in row:
                        try:
                            _check_join(t,row[NAV],row[PATH],row.get(ACTIONS))
                        except ValueError as ex:
                            # These intact members disagree. Do not report a lost packet.
                            self._errors.append(f'{seq} {topic}: {type(ex).__name__}: {ex}')
                self._written += 1
            except Exception as ex:
                self._errors.append(f'{seq} {topic}: {type(ex).__name__}: {ex}')
                self._gaps.append(seq)

    def ready(self):
        # Progress is published only after a complete member and its index were written.
        with self._lock:
            return not self._errors and self._received==self._written and all(
                len(self._by_topic[k])==self.count for k in REQUIRED)

    def close(self):
        with self._lock:
            if self._closed:
                if self._summary is None:
                    raise RuntimeError('close failed or still in progress')
                return self._summary
            self._closed = True
            self._q.put(None)
        self._thread.join()
        for db in self._archives:
            db.close()
        for p in self._files:
            with p.open('rb') as f:
                os.fsync(f.fileno())
        expected = set(range(TICK,(self.count+1)*TICK,TICK))
        missing = {k:sorted(expected-v) for k,v in self._by_topic.items()}
        prefix = 0
        while set(self._rows.get((prefix+1)*TICK,{}))==set(PAIRS):
            prefix += 1
        paired = sum(len(r)==2 for r in self._rows.values())
        ready = self.ready()
        common = dict(expected_count=self.count, tick_ns=TICK, received=self._received, written=self._written,
                      raw_bytes=self._raw, stored_payload=self._stored, counts=dict(self._counts),
                      continuous_pairs=prefix, paired_frames=paired, missing_ns=missing, ready=ready,
                      complete=ready and not missing[EXEC], loss=sorted(self._gaps),
                      error=self.error, errors=self._errors, invalid_packets=len(self._invalid))
        files = {}
        for i,p in enumerate(self._files):
            stat = dict(sha256=_digest(p),compressed_bytes=p.stat().st_size)
            meta = (dict(count=prefix,total_pairs=paired,frames=self._rows) if i==0
                    else dict(count=self.count,messages=self._wire,invalid=self._invalid))
            _write_manifest(p.with_suffix('.json'),dict(**common,**stat,**meta))
            files[p.name] = stat['sha256']
            files[p.with_suffix('.json').name] = _digest(p.with_suffix('.json'))
        dirfd = os.open(self.root,os.O_DIRECTORY|os.O_RDONLY)
        try:
            os.fsync(dirfd)
        finally:
            os.close(dirfd)
        self._summary = dict(**common, files=files, archive_bytes=sum(p.stat().st_size for p in self._files))
        return self._summary


def _manifest(root, stem):
    p = Path(root)/(stem+'.zip')
    info = json.loads(p.with_suffix('.json').read_bytes())
    _check(info['tick_ns']==TICK and info['compressed_bytes']==p.stat().st_size and
           info['sha256']==_digest(p), 'archive size/hash mismatch: '+stem)
    return p,info


def _read(db,entry,count):
    name,topic,t = entry['name'],entry['topic'],entry['stamp_ns']
    _check(_integer(entry['seq']) and entry['seq']>0 and _integer(entry['received_ns']) and
           entry['received_ns']>0 and _integer(t) and topic in TOPICS, 'invalid index metadata')
    _check(db.getinfo(name).file_size==entry['bytes'] and entry['bytes']<=MAX_PACKET, 'CDR size mismatch')
    b = db.read(name)
    _check(sha256(b).hexdigest()==entry['sha256'], 'packet digest mismatch: '+name)
    stamp,value = _decode(topic,b,count)
    _check(stamp==t, 'packet stamp mismatch: '+name)
    return b,value


def _validated_wire(path,info):
    count = info['expected_count']
    _check(_integer(count) and count>0 and info['count']==count, 'invalid wire count')
    with ZipFile(path) as db:
        prev = 0
        _check([e['name'] for e in info['messages']]==db.namelist(), 'wire member order')
        for row in info['messages']:
            seq,topic = row['seq'],row['topic']
            _check(seq>prev and topic in (NAV,PATH,EXEC,ACTIONS) and row['name']==_wire_name(seq,topic),
                   'invalid wire member')
            prev = seq
            b,value = _read(db,row,count)
            yield row,b,value


def iter_wire(root):
    """Yield (receive_seq, absolute_topic, stamp_ns, original_bytes), including repeated feedback."""
    for row,b,_ in _validated_wire(*_manifest(root,'wire')):
        yield row['seq'],row['topic'],row['stamp_ns'],b


def _commands(path,info,totals=None):
    count = info['count']
    by_time = {}
    seen_exec = set()
    for row,b,value in _validated_wire(path,info):
        topic,t = row['topic'],row['stamp_ns']
        if totals is not None:
            totals.append(row)
        if topic==EXEC:
            seen_exec.add(t)
            continue
        end = by_time.setdefault(t,{})
        _check(topic not in end, 'duplicate command record')
        end[topic] = (value,b) if topic==PATH else value
    for i in range(1,count+1):
        t = i*TICK
        row = by_time.get(t,{})
        _check(NAV in row and PATH in row, 'missing command at '+str(t))
        _check(t in seen_exec, 'missing execution_status at '+str(t))
        n,b = row[PATH]
        _check_join(t,row[NAV],n,row.get(ACTIONS))
        yield t,row[NAV],b


def iter_commands(root):
    """Pair by stamp, independently of receive order. The last command may be observation-only."""
    path,info = _manifest(root,'wire')
    _check(info['complete'] and not info['loss'] and not info['errors'], 'incomplete capture')
    yield from _commands(path,info)


def verify_store(root,count):
    """Read and hash all archived bytes. Never substitutes a status or infers a lost packet."""
    _check(_integer(count) and count>0, 'invalid expected count')
    zp,obs = _manifest(root,'rejection_cdr')
    zw,wire = _manifest(root,'wire')
    for info in (obs,wire):
        _check(info['count']==info['expected_count']==count and info['complete'] is True
               and info['ready'] is True and info['error'] is None and not info['errors']
               and not info['loss'] and info['invalid_packets']==0 and info['continuous_pairs']==info['paired_frames']==count,
               'incomplete or damaged capture')
    _check(not wire['invalid'] and obs['total_pairs']==count and len(obs['frames'])==count,'pair count or invalid input')
    entries = []
    actual_poses = {}
    with ZipFile(zp) as db:
        _check(len(db.infolist())==2*count, 'wrong number of observation members')
        for i in range(1,count+1):
            t = i*TICK
            row = obs['frames'][str(t)]
            _check(set(row)==set(PAIRS), 'incomplete pair')
            for topic in PAIRS:
                e = row[topic]
                _check(e['stamp_ns']==t and e['topic']==topic and e['name']==_pair_name(t,topic),
                       'unexpected observation name or stamp')
                _,value = _read(db,e,count)
                if topic==ODOM:
                    actual_poses[t] = value
                entries.append(e)
        _check([r['name'] for r in sorted(entries,key=lambda e:e['seq'])]==db.namelist(), 'pair member order')
        stored = sum(m.compress_size for m in db.infolist())
    terminal = None
    for t,nav,_ in _commands(zw,wire,entries):
        pose = nav['measured_pose']
        x,y,yaw = actual_poses[t]
        _check(len(pose)>=3 and math.hypot(pose[0]-x,pose[1]-y)<1.e-6 and
               abs(math.remainder(pose[2]-yaw,math.tau))<1.e-6, 'map/odom measured pose disagreement')
        terminal = nav
    with ZipFile(zw) as db:
        stored += sum(m.compress_size for m in db.infolist())
    entries.sort(key=lambda e:e['seq'])
    counts = Counter(e['topic'] for e in entries)
    _check(all(e['seq']==i for i,e in enumerate(entries,1)), 'receive sequence gap')
    stamps = {k:set() for k in TOPICS}
    for e in entries:
        stamps[e['topic']].add(e['stamp_ns'])
    expected = set(range(TICK,(count+1)*TICK,TICK))
    missing = {k:sorted(expected-v) for k,v in stamps.items()}
    raw = sum(e['bytes'] for e in entries)
    for info in (obs,wire):
        _check(info['received']==info['written']==len(entries) and info['counts']==counts and
               info['raw_bytes']==raw and info['stored_payload']==stored and info['missing_ns']==missing,
               'inconsistent counts or receive sequence')
    _check(all(not missing[k] for k in (*REQUIRED,EXEC)),'missing required packet')
    checksums = {f.name:_digest(f) for f in (zp,zw,zp.with_suffix('.json'),zw.with_suffix('.json'))}
    return dict(ok=True, complete=True, pairs=count, commands=count, counts=dict(counts), received=len(entries),
                raw_bytes=raw,stored_payload=stored,archive_bytes=zp.stat().st_size+zw.stat().st_size,
                first_ns=TICK,last_ns=count*TICK,last_version=terminal['version'],
                missing_actions_ns=missing[ACTIONS],files=checksums,
                cdr_order_sha256=sha256(b''.join(bytes.fromhex(r['sha256']) for r in entries)).hexdigest())
