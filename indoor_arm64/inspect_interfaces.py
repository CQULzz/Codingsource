"""Validate archived Indoor message encoding on this host, without launching ROS."""
from pathlib import Path
import ast, collections, hashlib, json, math, os, struct, xml.etree.ElementTree as ET

root = Path(__file__).resolve().parent
archive = Path(os.environ['SCOUT_ARCHIVE'])
base = archive/'Documents/Codex/2026-12-13/a-b-top1-top6-3/outputs/coverage_lab/platform_review/indoor_supervisor_r1'
def must(ok, label):
    if not ok:
        raise ValueError(label)
def sha(b):
    return hashlib.sha256(b).hexdigest()
def checked(path, digest):
    must(path.resolve() == path and path.is_relative_to(base) and path.is_file(), str(path))
    value = path.read_bytes()
    must(sha(value) == digest, 'Checksum failure: ' + str(path))
    return value

must(os.uname().machine == 'aarch64' and root == Path.cwd(), 'Run in ARM64 workspace')
sums = checked(base/'SHA256SUMS', '1e7d9dac5b5e2eb4727534d39c337de64bd2fcde28d0033cfa104e4b49c33722')
hashes = {name: h for h,name in (line.split(maxsplit=1) for line in sums.decode().splitlines())}
release = json.loads(checked(base/'release.json', hashes['release.json']))
must(release['native'] is False and release['synthetic_messages'] == 49, 'Unexpected fixture')
fixture = base/'fixtures'/release['fixture']
manifest = json.loads(checked(fixture/'files.json',release['sha256']))
must(len(manifest) == 45, 'Wrong fixture index')
for name in manifest:
    checked(fixture/name, manifest[name])
def frozen(name):
    return checked(fixture/name, manifest[name])
original = json.loads(frozen('evidence/fixture.json'))
must(original['synthetic'] and not original['native'] and not original['abi']['ros_context'], 'Not synthetic')
source = checked(base/'common.py',hashes['common.py'])
checked(base/'capture.py',hashes['capture.py'])
tree = ast.parse(source, filename='common.py')
nodes = [n.value for n in tree.body if isinstance(n, ast.Assign) and len(n.targets)==1
         and isinstance(n.targets[0],ast.Name) and n.targets[0].id=='TOPICS']
must(len(nodes)==1 and isinstance(nodes[0], ast.Dict) and len(nodes[0].keys)==22,'Expected one 22-entry dict')
topics = ast.literal_eval(nodes[0])
historical = original['abi']['cdr']
must(len(topics)==22 and set(topics)==set(historical) and all(historical[t][0]==ty for t,ty in topics.items()),'Topic mismatch')
blob = frozen('evidence/synthetic/cdr.bin')
trace = [json.loads(row) for row in frozen('evidence/synthetic/trace.jsonl').splitlines()]
must([row['index'] for row in trace] == list(range(1,len(trace)+1)),'Non-contiguous log')
must(trace[-1]['event']=='closed' and trace[-1]['provenance']=='synthetic','Missing final receipt')
audit = json.loads(frozen('isolated_audit/verify_synthetic/evidence/replay.json'))
must(audit['decoded'] and audit['provenance']=='synthetic' and audit['messages']==49,'Wrong original audit')
must(audit['report']==trace[-1]['report'],'Fixture receipt mismatch')

# Type loaders and the codec can be used without an initialized middleware context.
import rclpy
from rclpy.serialization import serialize_message, deserialize_message
from rclpy.type_support import check_for_type_support
from rosidl_runtime_py.utilities import get_message, get_service
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict

must(not rclpy.ok(), 'A ROS context should never be initialized')
gz = Path(get_package_prefix('gazebo_msgs'))
must(gz == root.parent/'sim_arm64/ros_overlay/install/gazebo_msgs', 'Unexpected Gazebo type prefix')
version = ET.parse(gz/'share/gazebo_msgs/package.xml').findtext('version')
must(version == '3.9.0', version)

from rosidl_parser.definition import BasicType, NamespacedType, AbstractString, AbstractSequence, Array

def validate_cdr_fields(msg, wire):
    """Derive XCDR1 offsets independently from the ROS message schema and decoded fields."""
    must(wire[:4] == bytes((0,1,0,0)), 'Non-little-endian or unsupported encapsulation')
    rebuilt = bytearray(wire[:4])
    ignored = set()
    formats = {'boolean':'?', 'octet':'B', 'uint8':'B', 'int8':'b', 'uint16':'H', 'int16':'h',
               'uint32':'I','int32':'i','uint64':'Q','int64':'q','float':'f','double':'d'}
    def align(size):
        pad = (4-len(rebuilt)) % size
        ignored.update(range(len(rebuilt), len(rebuilt)+pad))
        rebuilt.extend(bytes(pad))
    def integer_size(n):
        align(4)
        rebuilt.extend(struct.pack('<I',n))
    def nested(m):
        names = list(m.get_fields_and_field_types())
        must(len(names)==len(m.SLOT_TYPES), 'Message descriptor mismatch')
        for name,desc in zip(names,m.SLOT_TYPES):
            field(desc, getattr(m,name))
    def field(desc, item):
        if isinstance(desc, BasicType):
            fmt = '<' + formats[desc.typename]
            align(struct.calcsize(fmt))
            if isinstance(item, bytes):
                must(len(item)==1, 'Unexpected octet type')
                item=item[0]
            rebuilt.extend(struct.pack(fmt,item))
        elif isinstance(desc, NamespacedType):
            nested(item)
        elif isinstance(desc, AbstractString):
            raw=item.encode('utf-8')+bytes(1)
            integer_size(len(raw))
            rebuilt.extend(raw)
        elif isinstance(desc, (AbstractSequence, Array)):
            if isinstance(desc, AbstractSequence):
                integer_size(len(item))
            else:
                must(len(item)==desc.size, 'Array shape mismatch')
            for v in item:
                field(desc.value_type,v)
        else:
            raise ValueError('Unsupported schema: '+str(type(desc)))
    nested(msg)
    # The fixed-size std_msgs/Bool serializer reserves a 4-byte data section.
    if msg.__class__.__name__ == 'Bool' and len(rebuilt)==5 and len(wire)==8:
        align(4)
    must(len(rebuilt)==len(wire), 'CDR length mismatch '+str((type(msg), len(rebuilt), len(wire))))
    must(all(b==wire[pos] or pos in ignored for pos,b in enumerate(rebuilt)), 'Field bytes changed: '+str(type(msg)))
    return ignored, sha(rebuilt)

def same_fields(left, right):
    return message_to_ordereddict(left) == message_to_ordereddict(right)
def roundtrip(value):
    data = serialize_message(value)
    decoded = deserialize_message(data,type(value))
    must(same_fields(value,decoded), str(type(value)))
    return data
def stamp(t):
    return t.sec * 10**9 + t.nanosec
def coords(p):
    return [p.x,p.y,p.z]
def metadata(topic, data):
    fields = {}
    if hasattr(data,'header'):
        fields.update(frame=data.header.frame_id, stamp_ns=stamp(data.header.stamp))
    kind = topics[topic].split('/')[-1]
    if kind=='Clock':
        fields['clock_ns'] = stamp(data.clock)
    elif kind=='PointCloud2':
        must(len(data.data)==data.height*data.row_step and data.row_step>=data.width*data.point_step,topic)
        fields.update(n=data.width*data.height,step=data.point_step,fields=[f.name for f in data.fields],payload=len(data.data))
    elif kind=='Odometry':
        q = data.pose.pose.orientation
        fields.update(pos=coords(data.pose.pose.position),child=data.child_frame_id,quat=coords(q)+[q.w],
                      yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                      vx=data.twist.twist.linear.x,wz=data.twist.twist.angular.z)
    elif kind=='ModelStates':
        must(len(data.name)==len(data.pose)==len(data.twist)==len(set(data.name)),topic)
        fields['poses'] = {n:coords(p.position) for n,p in zip(data.name,data.pose)}
    elif kind=='Path':
        xy = [coords(p.pose.position)[:2] for p in data.poses]
        fields.update(n=len(xy),span=max((math.dist(xy[0],p) for p in xy),default=0.))
    elif kind=='PointStamped':
        fields['pos'] = coords(data.point)
    elif kind=='TwistStamped':
        fields.update(vx=data.twist.linear.x,wz=data.twist.angular.z)
    elif kind=='Int32MultiArray':
        fields['data'] = list(data.data)
    elif kind=='Bool':
        fields['value'] = data.data
    else:
        raise ValueError('Unsupported archived fixture: '+kind)
    return fields

topic_checks = {}
types = {}
for name, type_id in topics.items():
    cls = get_message(type_id)
    types[name] = cls
    msg = cls()
    # Same synthetic fixture values as the archived type check in capture.py.
    if name == '/cmd_vel':
        msg.twist.linear.x = -0.3
        msg.twist.angular.z = 0.1
        msg.header.frame_id = 'vehicle'
    encoded = roundtrip(msg)
    pads, canonical = validate_cdr_fields(msg, encoded)
    old_type,size,old_sha,old_qos = historical[name]
    qos = QoSProfile(depth=128 if name in ('/model_states','/clock','/state_estimation','/tf') else 16,
                     reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL if name=='/tf_static' else DurabilityPolicy.VOLATILE)
    profile = [int(qos.reliability),int(qos.durability),int(qos.history),qos.depth]
    must(profile==old_qos and len(encoded)==size,name)
    topic_checks[name] = dict(type=type_id, bytes=len(encoded), qos=profile, roundtrip=True,
                              original_sha256=old_sha, arm64_sha256=sha(encoded), byte_exact=sha(encoded)==old_sha,
                              arm64_padding_positions=sorted(pads),arm64_field_hash=canonical)
offset = 0
samples = []
counts = collections.Counter()
for row in trace:
    if row['event'] != 'msg':
        continue
    t = row['topic']
    n = row['length']
    must(row['type']==topics[t] and row['offset']==offset and n>0, 'Invalid record at '+str(offset))
    payload = blob[offset:offset+n]
    must(len(payload)==n and sha(payload)==row['sha256'], 'Invalid bytes at '+str(offset))
    m = deserialize_message(payload,types[t])
    must(metadata(t,m)==row['meta'], 'Metadata mismatch '+str(row['index']))
    encoded = roundtrip(m)
    must(len(encoded)==n, 'Different length at '+str(offset))
    original_pad, original_field_hash = validate_cdr_fields(m, payload)
    arm_pad, arm_field_hash = validate_cdr_fields(m, encoded)
    differences = [k for k,(old,new) in enumerate(zip(payload, encoded)) if old!=new]
    must(original_pad==arm_pad and original_field_hash==arm_field_hash and set(differences)<=original_pad,
         'Re-encoding changed bytes outside CDR padding at '+str(offset))
    samples.append(dict(index=row['index'], topic=t, offset=offset, length=n, original_sha256=sha(payload),
                        arm64_sha256=sha(encoded), fields_equal=True, metadata_equal=True, byte_exact=encoded==payload,
                        changed_offsets=differences,padding_positions=sorted(original_pad),field_hash=original_field_hash))
    counts[t]+=1
    offset+=n
must(len(samples)==49 and offset==len(blob) and dict(counts)==audit['report']['counts'],'Unconsumed payload or count mismatch')
state = get_message('gazebo_msgs/msg/EntityState')()
state.name='robot'
state.reference_frame='world'
state.pose.orientation.w = 1.0
entity_bytes = len(roundtrip(state))
services = {}
for service, typename in {
    '/set_entity_state':'gazebo_msgs/srv/SetEntityState',
    '/get_entity_state':'gazebo_msgs/srv/GetEntityState',
    '/spawn_entity':'gazebo_msgs/srv/SpawnEntity',
    '/delete_entity':'gazebo_msgs/srv/DeleteEntity',
    '/pause_physics':'std_srvs/srv/Empty',
    '/unpause_physics':'std_srvs/srv/Empty',
}.items():
    cls = get_service(typename)
    check_for_type_support(cls)
    request,response = cls.Request(),cls.Response()
    if service=='/set_entity_state':
        request.state = state
    if service=='/get_entity_state':
        request.name = state.name
        response.state = state
    if hasattr(response,'success'):
        response.success=True
    services[service]=dict(type=typename,request_bytes=len(roundtrip(request)),response_bytes=len(roundtrip(response)))
must(not rclpy.ok(),'ROS context unexpectedly initialized')
report = dict(ok=True, scope='offline_serialization_only', arch=os.uname().machine,
    gazebo_msgs_prefix=str(gz),gazebo_msgs_version=version,ros_distro=os.environ['ROS_DISTRO'],
    middleware_codec=os.environ['RMW_IMPLEMENTATION'],ros_initialized=False,nodes_started=False,service_calls=0,
    dds_participants_created=0, archived_code_executed=False, source_sha256=sha(source),
    fixture_id=fixture.name, fixture_manifest_sha256=release['sha256'], fixture_files_checked=len(manifest),
    fixture_cdr_sha256=sha(blob), fixture_bytes=len(blob), topic_roundtrips=len(topic_checks),
    topic_exact=sum(row['byte_exact'] for row in topic_checks.values()), topic_types=len(set(topics.values())),
    archived_samples=len(samples), archived_sample_topics=len(counts), archived_samples_by_topic=counts,
    topics_without_archived_samples=sorted(set(topics)-set(counts)), archived_sample_metadata_matches=len(samples),
    archived_samples_byte_exact=sum(row['byte_exact'] for row in samples), entity_state_bytes=entity_bytes,
    archived_samples_equal_without_padding=len(samples), archived_samples_nonpadding_differences=0,
    original_topic_test_bytes_available=False,
    notes=['Only the per-topic digest, length, type and QoS survive for the 22 original default codec checks.',
           'The 49 archived records include raw CDR bytes. Offsets, digests, decoded metadata and independently mapped field bytes were verified.',
           'CDR alignment padding may vary. Byte-exact counts describe this run only. No live service or delivery was tested.'],
    services=services, topics=topic_checks,samples=samples)
(root/'checks/interfaces.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
print(json.dumps({k:v for k,v in report.items() if k not in ('samples','topics','services')},ensure_ascii=False))
print('Offline request and response roundtrips:',', '.join(services))
