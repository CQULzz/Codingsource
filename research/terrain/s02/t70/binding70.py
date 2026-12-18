"""C71 trusted receipt boundary. Pure checks only. No host, sensors, model or ROS."""
from dataclasses import dataclass
from hashlib import sha256
import math
from time import monotonic_ns
import numpy as np
from research.sim.s02.p56 import port56 as p56

T = p56.T
DTYPE = np.dtype(p56.SCHEMA)
MODES = ('native_live', 'native_receipt', 'offline_strict_cpu')


def require(test, what):
    if not test:
        raise ValueError(what)


def sha(blob):
    return sha256(blob).hexdigest()


def hexid(v):
    return type(v) is str and len(v) == 64 and all(c in '0123456789abcdef' for c in v)


def array_id(a):
    return sha(np.ascontiguousarray(a).tobytes())


def freeze(a):
    a = np.ascontiguousarray(a)
    require(not a.dtype.hasobject, 'object array')
    return np.frombuffer(a.tobytes(), dtype=a.dtype).reshape(a.shape)


def close_pose(a, b):
    require(len(a) == len(b) == 3 and all(map(math.isfinite, (*a, *b)))
            and max(abs(a[0]-b[0]), abs(a[1]-b[1]),
                    abs(math.remainder(a[2]-b[2], math.tau))) < 2e-7, 'pose discontinuity')


@dataclass(frozen=True, eq=False)
class Offline70:
    """TL strict CPU optical receipt, never a Frame56. No ROS/physical evidence."""
    run_id: str
    i: int
    start_ns: int
    end_ns: int
    start_pose: tuple
    end_pose: tuple
    z: float
    start_gear: int
    gear: int
    parts: tuple
    effective: tuple
    points: object
    cloud_sha256: str
    received_mono_ns: int
    source_receipt_sha256: str
    rig_id: str
    rig_config_sha256: str
    mesh_sha256: str
    scene: str = 'indoor'
    frame_id: str = 'map'


def validate(f, *, kind, run_id, i, last_pose, last_gear, prev_stream, parts, gear):
    native = kind in ('native_live', 'native_receipt')
    require(kind in MODES and type(f) is (p56.Frame56 if native else Offline70), 'input type')
    require(f.run_id == run_id and f.scene == 'indoor' and f.frame_id == 'map'
            and f.rig_id == p56.RIG and f.rig_config_sha256 == p56.RIG_CONFIG
            and f.z == p56.Z, 'scene, calibration or task')
    require(all(type(n) is int for n in (f.i, f.start_ns, f.end_ns, f.received_mono_ns,
                                         f.start_gear, f.gear, gear))
            and f.i == i and f.start_ns == i*T and f.end_ns == (i+1)*T
            and 0 < f.received_mono_ns <= monotonic_ns(), 'sequence or clock')
    require(f.start_gear == last_gear and gear == f.gear and gear in (-1,0,1), 'gear')
    require(type(f.start_pose) is tuple and type(f.end_pose) is tuple, 'immutable pose')
    close_pose(f.start_pose, last_pose)
    eff = p56.wire_parts(parts)
    require(tuple((u,float(d),float(a)) for u,d,a in parts) == f.parts and eff == f.effective
            and (i > 0 or f.parts == p56.REST), 'paid wire or startup')
    pose, incoming = p56._end(f.start_pose, f.start_gear, eff)
    close_pose(pose, f.end_pose)
    require(incoming == gear, 'gear is last nonzero translation')
    q = f.points
    require(isinstance(q, np.ndarray) and q.ndim == 1 and q.dtype == DTYPE
            and q.flags.c_contiguous and not q.flags.writeable and 0 < q.size <= 48845
            and array_id(q) == f.cloud_sha256, 'PointCloud2.data or immutable wire')
    for name, upper in (('id', 57600), ('off', T)):
        require(q[name][-1] < upper and np.all(q[name][1:] > q[name][:-1]), name)
    require(np.isfinite(q['p']).all() and np.isfinite(q['o']).all()
            and np.all((q['d'] >= .2) & (q['d'] <= 15.)), 'beam geometry')
    parent = prev_stream if i else p56.digest(
        ['P56v1' if native else 'T70-offline-v1',run_id,'indoor',p56.RIG,p56.RIG_CONFIG,
         p56.MESH,p56.Z,f.start_pose])
    command = p56.digest([parent, run_id, i, f.parts])
    if native:
        close_pose(f.entity_pose, f.end_pose)
        close_pose(pose, f.entity_pose)
        stream = p56.digest([parent,run_id,i,command,f.cloud_sha256,f.start_pose,
                             f.end_pose,f.entity_pose,last_gear,gear])
        require((parent,command,stream) == (f.parent_sha256,f.command_sha256,f.stream_sha256),
                'P56 receipt chain')
    else:
        require(hexid(f.source_receipt_sha256) and f.mesh_sha256 == p56.MESH,
                'offline optical attestation')
        stream = p56.digest([parent,run_id,i,command,f.cloud_sha256,f.start_pose,
                             f.end_pose,last_gear,gear,f.source_receipt_sha256])
    return stream, command


def frames(f):
    """Exactly one inverse of the packet-reference SE(3). Hits are already registered."""
    x,y,yaw = f.start_pose
    c,s = math.cos(yaw),math.sin(yaw)
    car = np.array([[c,-s,0,x],[s,c,0,y],[0,0,1,f.z],[0,0,0,1]], dtype='d')
    lidar = car.copy()
    lidar[:3,3] += car[:3,:3] @ np.array([.1725,0.,.84849])
    xyz = f.points['p']
    local = np.ascontiguousarray((xyz.astype('d')-lidar[:3,3]) @ lidar[:3,:3], dtype='f4')
    rt = float(abs(local.astype('d') @ lidar[:3,:3].T + lidar[:3,3]-xyz).max())
    require(rt < 2e-6, 'packet transform')
    d = dict(n=f.i, vehicle=car, sensor=lidar, retained=array_id(local),
             dt_ns=T if f.i else None, source=f.start_ns, ready=f.end_ns)
    return d,local,rt
