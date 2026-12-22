"""Offline geometry-only necessary condition for a registered planar HT reader.

An AABB may overestimate possible sources. Never pass this data to a planner.
Call optimistic_far() on the full static, world-aligned echo mesh. Bounds use
all heights, even surfaces that cannot be seen or would fail map quality.
"""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
import json

import numpy as np
from scipy.ndimage import distance_transform_edt

SCENE = Path('/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01.runner/feedback/gazebo_mesh.f64')
MESH_SHA = '0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
ARCHIVE = Path('/mnt/data/lzz/Scout_project/home/lzz')
WORK = ARCHIVE / 'Documents/Codex/2026-12-13/a-b-top1-top6-3'
RAYS = WORK / 'work/night_1215/env/qcap_in_q2/scenario/rays.bin'
NIGHT = WORK / 'outputs/coverage_lab/night'
TABLE_SHA = '2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662'
WORLD_SHA = '258321c68b4182f9b4e7d9019943669147033cf2b34a86496891091fcef49ca0'
BVH_SHA = '804178c7a8f44f2911736919ffa062733d419fef6c828a302547a0dbb2c16d43'
LAYOUT = np.dtype([('id','<u4'), ('offset','<u4'), ('o','<f8',3), ('d','<f8',3)])
OFF = ((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def pinned(path, digest):
    raw = path.read_bytes()
    require(sha256(raw).hexdigest() == digest, str(path))
    return raw


def optimistic_far(lo, hi, reader, error_m):
    """Return provably uncovered count and centre possibility under a per-axis error bound."""
    q = np.asarray(reader)
    require(q.shape == (2,) and np.issubdtype(q.dtype, np.integer), 'integer reader in cells')
    require(error_m >= 0 and np.isfinite(error_m), 'nonnegative endpoint error bound')
    # An exact hit plus bounded XY error can only address a cell whose expanded
    # closed XY column touches the facet AABB. Add slack to include FP boundary ties.
    margin = .02 + error_m + 1.e-9
    x, y = (q[:, None] + np.arange(-31, 32))*.04
    relevant = ((lo[:, :2] <= (q+31)*.04+margin) & (hi[:, :2] >= (q-31)*.04-margin)).all(1)
    possible = np.zeros((63, 63), bool)
    for a, b in zip(lo[relevant], hi[relevant]):
        possible[np.ix_((x >= a[0]-margin) & (x <= b[0]+margin),
                        (y >= a[1]-margin) & (y <= b[1]+margin))] = True
    if possible.any():
        far = distance_transform_edt(~possible)[6:-6, 6:-6]*.04 > .25
        n = int(far.sum())
    else:
        n = 2601  # scipy's implicit outside nearest index is not an actual return
    return dict(reader=q.tolist(), possible_center=bool(possible[31,31]), min_far=n,
                excluded=bool(n > 260 or not possible[31,31]))


def bound():
    from scout_perception.upstream import PINS, BASE, BRIDGE
    for path in (BASE+'elevation_mapping.py', BRIDGE+'cuda_ht_context.py'):
        pinned(ARCHIVE/path, PINS[path])
    pinned(NIGHT/'world.cpp', WORLD_SHA)
    pinned(NIGHT/'bvh.cu', BVH_SHA)
    rays = np.frombuffer(pinned(RAYS, TABLE_SHA), dtype=LAYOUT)
    radial = np.hypot(rays['o'][:,0]-.1725, rays['o'][:,1])
    norms = np.linalg.norm(rays['d'], axis=1)
    norm_delta = float(np.max(np.abs(norms-1)))
    require(len(rays) == 48845 and np.max(np.abs(radial-.03498)) < 1.e-10 and
            np.max(np.abs(rays['o'][:,2]-.84849)) < 1.e-10 and norm_delta < 1.e-10, 'beam geometry')
    mesh = np.frombuffer(pinned(SCENE, MESH_SHA), dtype='<f8').reshape(-1,3,3)
    require(len(mesh) == 211832 and np.isfinite(mesh).all(), 'mesh')
    lo, hi = mesh.min(1), mesh.max(1)
    # This check covers all z, including ground, roof, vertical walls and higher floors.
    xoverlap = (lo[:,0] <= 3) & (hi[:,0] >= -1)
    intersects = xoverlap & (lo[:,1] <= 18.5) & (hi[:,1] >= 17.14)
    require(not intersects.any(), 'a facet may supply the empty band')
    last_y = float(hi[xoverlap & (lo[:,1] <= 17.14), 1].max())
    require(abs(last_y-17.11001) < 1.e-7 and
            np.allclose(mesh[[211306,211307],:,1],16.91,atol=1.e-7,rtol=0), 'rear wall')
    # At 1 cm per-axis error a true hit assigned to source cell y=429
    # would have to be at y>=17.13. Check the enlarged empty volume too.
    require(not (xoverlap & (lo[:,1] <= 18.5) & (hi[:,1] >= 17.129999)).any(), 'error margin')
    require(-24*.04-.03 > -1 and 74*.04+.03 < 3 and 461*.04+.03 < 18.5, 'bound coverage')
    tests = []
    for y in range(414, 429):
        rows = np.arange(y-25, y+26)
        protected = rows[(rows-428)*.04 > .25]
        n = 51*len(protected)
        require(n == (y-409)*51 and (n > 260) == (y >= 415), 'far threshold')
        tests.append([y, int(n)])
    original = [optimistic_far(lo, hi, (29+x,409+y), .01) for x,y in OFF]
    require(original[2]['min_far'] >= 612 and
            min(original[k]['min_far'] for k in (1,3)) >= 459, 'reader bound')
    return dict(mesh_sha256=MESH_SHA, triangles=len(mesh), world_cpp=WORLD_SHA, bvh_cu=BVH_SHA,
                table_sha256=TABLE_SHA, beam_count=len(rays), max_direction_norm_residual=norm_delta,
                max_raw_vs_unit_m_excluding_roundoff=norm_delta*15, last_y=last_y,
                empty_xy_m=[[-1,3],[17.13,18.5]], possible_source_exclusion_cells=[[-24,74],[429,461]],
                per_axis_error_assumption_m=.01, reader_x=[7,43], rows_y_far=tests, channels=original)


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = bound()
    with args.output.open('x') as f:
        json.dump(result, f, allow_nan=False, indent=2)
    print(json.dumps(result, allow_nan=False))
