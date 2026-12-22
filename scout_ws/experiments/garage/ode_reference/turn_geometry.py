"""Offline native Garage geometry for the single A to (3.2,2.4,0) turn.

No control output, predicted trajectory, ROS initialization, or ODE calls.
The trace contains measured chassis centres and measured wheel centres / axes.
"""
import math
import numpy as np

if __package__:
    from . import geometry as g
else:
    import geometry as g
from qualify_turn import A, GOAL, YAW, qualify
from qualify_directions import PIVOT_RADIUS
from audit_pose import TOL

GARAGE, GARAGE_HASH, load_mesh = g.GARAGE, g.GARAGE_HASH, g.load_mesh


def _support(local, floor, lo, hi):
    """Lower bound to any uncovered point by expanding a closed footprint."""
    near = floor & ((local[:, :, :2].max(1) >= lo[:2]-g.CAP-1.e-8) &
                    (local[:, :, :2].min(1) <= hi[:2]+g.CAP+1.e-8)).all(1)
    faces = local[near]
    def covered(d):
        return g.coverage(faces, lo-d, hi+d)
    ok, gap = covered(0.)
    ok = bool(ok and gap == 0.)
    low, high = 0., g.CAP
    if ok:
        if covered(high) == (True, 0.):
            low = high
        else:
            for _ in range(17):
                mid = .5*(low+high)
                if covered(mid) == (True, 0.):
                    low = mid
                else:
                    high = mid
    return dict(covered=ok, missing_m2=gap, gap_clearance_lower_m=low)


def _audit(mesh, trace):
    if mesh.shape != (84313,3,3) or not np.isfinite(mesh).all():
        raise ValueError('expected full native Garage mesh')
    ref = qualify(mesh, GOAL)
    if not ref['ok']:
        raise ValueError('could not confirm the original A turn area')
    origin = np.asarray(ref['start']['native_xyz_m'])
    normal = np.asarray(ref['deck_normal'])
    east = np.array([1.,0.,-normal[0]/normal[2]])
    east /= np.linalg.norm(east)
    basis = np.column_stack((east,np.cross(normal,east),normal))
    local = (mesh-origin) @ basis
    n = np.cross(local[:,1]-local[:,0],local[:,2]-local[:,0])
    floor = ((np.abs(local[:,:,2]).max(1)<g.SLACK) &
             (n[:,2] > .99999*np.linalg.norm(n,axis=1)))
    rows = np.asarray([[r[k] for k in ('t','x','y','z','roll','pitch','yaw')]
                       for r in trace],dtype=float)
    if (len(rows)<2 or not np.isfinite(rows).all() or
            np.any(np.diff(rows[:,0])<=0) or np.any(np.abs(rows[:,4:6])>=math.pi/2)):
        raise ValueError('missing samples, invalid trajectory or singular RPY')
    wheels, axes = [np.asarray([r[k] for r in trace],dtype=float)
                    for k in ('wheel_centres','wheel_axes')]
    if (wheels.shape!=(len(rows),4,3) or axes.shape!=wheels.shape or
            not np.isfinite(wheels).all() or not np.isfinite(axes).all()):
        raise ValueError('missing measured wheel geometry')
    norms = np.linalg.norm(axes,axis=2,keepdims=True)
    if np.abs(norms-1.).max()>.001:
        raise ValueError('malformed wheel axes')
    axes = axes/norms
    rot = np.stack([g.rotation(r) for r in rows[:,1:]])
    foot = rows[:,1:4]-g.BASE*rot[:,:,2]
    ctr = (rows[:,1:4]-origin)@basis
    rlocal = basis.T@rot
    angles = np.unwrap(rows[:,4:],axis=0)
    da = np.abs(np.diff(angles,axis=0)).sum(1)

    def moving_box(offset, half):
        # Exact extremal XYZ for each oriented prism in the deck frame. The
        # departure of a corner from its chord is bounded by R * |dRPY|_1²/8.
        centre = ctr + rlocal@offset
        extent = np.abs(rlocal)@half
        pad = np.linalg.norm(np.abs(offset)+half)*da[:,None]**2/8 + 1.e-9
        lo,hi = centre-extent,centre+extent
        return (np.minimum(lo[:-1],lo[1:])-pad, np.maximum(hi[:-1],hi[1:])+pad,
                lo, hi)

    lower,upper,observed_lo,observed_hi = moving_box(np.array([0.,0.,g.TOP/2-g.BASE]),
                             np.array([g.FRONT,g.SIDE,g.TOP/2]))
    blo,bhi,_,_ = moving_box(np.zeros(3),g.BOX)
    wc = (wheels-origin)@basis
    ax = axes@basis
    # Cylinder support function. The measured axle can deviate from the
    # chassis lateral axis. Spin about this axle does not change the solid.
    extent = .5*g.TYRE*np.abs(ax)+g.RADIUS*np.sqrt(np.maximum(0.,1.-ax**2))
    change = np.arccos(np.clip((axes[1:]*axes[:-1]).sum(2),-1.,1.))
    # An intermediate axis on the short arc is within half that arc of one
    # endpoint. Use both endpoint centre positions plus the larger support.
    allowance = math.hypot(g.RADIUS,g.TYRE/2)*change[:,:,None]/2+1.e-9
    span = np.maximum(extent[:-1],extent[1:])+allowance
    wlo = (np.minimum(wc[:-1],wc[1:])-span).min(1)
    whi = (np.maximum(wc[:-1],wc[1:])+span).max(1)

    def check(lo,hi,ground=True):
        # A single conservative superset contains *every* measured interval,
        # including pivots and slides. A possible intersection is inconclusive.
        a,b = lo.min(0),hi.max(0)
        solid = g._box(local,floor,a,b)
        return solid, _support(local,floor,a,b) if ground else None
    chassis,_ = check(blo,bhi,False)
    padded,ps = check(lower,upper)
    tread,ts = check(wlo,whi)
    gap = wc[:,:,2]-extent[:,:,2]
    ends = np.stack([wc[:,:,2]-.5*g.TYRE*np.abs(ax[:,:,2]),
                     wc[:,:,2]+.5*g.TYRE*np.abs(ax[:,:,2])],axis=2)
    rim = ends-g.RADIUS*np.sqrt(np.maximum(0.,1.-ax[:,:,2:3]**2))
    goal = (np.asarray(ref['end']['native_xyz_m'])-origin)@basis
    radius = PIVOT_RADIUS+ref['box_extra_m']
    area_min = np.minimum(goal[:2],0.)-radius
    area_max = np.maximum(goal[:2],0.)+radius
    excess = np.maximum(0.,np.maximum(area_min-np.minimum(lower,wlo)[:,:2],
                                      np.maximum(upper,whi)[:,:2]-area_max)).max(1)
    beyond = np.flatnonzero(excess>1.e-8)
    sampled_lo = np.minimum(observed_lo,(wc-extent).min(1))
    sampled_hi = np.maximum(observed_hi,(wc+extent).max(1))
    observed_excess = np.maximum(0.,np.maximum(area_min-sampled_lo[:,:2],
                                               sampled_hi[:,:2]-area_max)).max(1)
    observed_beyond = np.flatnonzero(observed_excess>1.e-8)
    # The original area permits any yaw. Exceeding the previously observed
    # range or missing the final heading is a tracking diagnostic, not a wall.
    yaw = np.degrees(angles[:,2])
    yaw_exc = np.maximum(0.,np.maximum(-yaw,yaw-90.))
    yaw_out = np.flatnonzero(yaw_exc>15.)
    settled = np.flatnonzero(rows[:,0]>=2.)
    start_xy = float(np.linalg.norm(foot[0,:2]-A[:2]))
    start_yaw = abs(math.degrees(math.remainder(rows[0,6]-YAW,math.tau)))
    checks = dict(padded_clear=padded['clear'],chassis_clear=chassis['clear'],
                  tread_clear=tread['clear'],padded_support=ps['covered'],
                  tread_support=ts['covered'],original_deck_and_spawn=bool(
                      start_xy<=g.SLACK and start_yaw<=.1 and
                      abs((foot[0]-origin)@normal)<=TOL),
                  within_tread_height_band=bool(len(settled) and
                      np.abs(rim[settled]).max()<=TOL))
    ok = all(checks.values())
    return dict(ok=ok,status='clear' if ok else 'unconfirmed',checks=checks,
                mesh_sha256=GARAGE_HASH,samples=len(trace),intervals=len(trace)-1,
                max_observed_interval_s=float(np.diff(rows[:,0]).max()),
                padded=padded,chassis=chassis,tread=tread,padded_support=ps,tread_support=ts,
                clearance_cap_m=g.CAP,measured_wheel_axes_and_centres=True,
                wheel_orientation_allowance_m=float(allowance.max()),
                min_tread_plane_gap_m=float(gap.min()),max_tread_plane_gap_m=float(gap.max()),
                after_2s_gap_minmax_by_wheel_m=([[float(v.min()),float(v.max())]
                    for v in gap[settled].T] if len(settled) else None),
                after_2s_max_abs_both_edges_gap_m=(float(np.abs(rim[settled]).max())
                    if len(settled) else None),tread_height_tolerance_m=TOL,
                start_end_footprint_xyz_m=foot[[0,-1]].tolist(),
                initial_xy_error_m=start_xy,initial_yaw_error_deg=start_yaw,
                final_xy_error_m=float(np.linalg.norm(foot[-1,:2]-A[:2]-GOAL[:2])),
                final_yaw_error_deg=math.degrees(math.remainder(rows[-1,6]-GOAL[2],math.tau)),
                prequalified_xy_tangent_m=[area_min.tolist(),area_max.tolist()],
                within_prequalified_xy=not len(observed_beyond),
                max_qualified_xy_excess_m=float(observed_excess.max()),
                first_observed_extent_exit_s=(float(rows[observed_beyond[0],0])
                                               if len(observed_beyond) else None),
                interpolated_envelope_contained=not len(beyond),
                interpolation_bound_xy_excess_m=float(excess.max()),
                first_possible_extent_exit_s=float(rows[beyond[0],0]) if len(beyond) else None,
                yaw_range_deg=[float(yaw.min()),float(yaw.max())],
                yaw_deviation_over_15deg=bool(len(yaw_out)),peak_yaw_excursion_deg=float(yaw_exc.max()),
                first_yaw_excursion_over_15deg_s=float(rows[yaw_out[0],0]) if len(yaw_out) else None,
                scope='Post-run geometry only. Linear XYZ and unwrapped RPY, linear wheel centres and '
                      'short axis arcs between observations. Conservative deck-aligned union of all '
                      'interval boxes including the 0.97 x 0.74 x 1 m body and full measured cylinders. '
                      'SAT against all non-road faces, continuous GEOS coverage on the upward deck '
                      'within 0.5 mm. Clearance is a capped lower bound in metres. Envelope flags do '
                      'not establish actual collisions. Rim heights compare both tread edges to the '
                      'reference plane after settling. Extent and excursion outside the prior observed '
                      '0 to 90 degree yaw range are reported independently. No dynamics verdict.')


def audit(mesh,trace):
    """Return a conservative geometry verdict for the fixed original turn."""
    try:
        return _audit(mesh,trace)
    except (ValueError,RuntimeError,KeyError,TypeError,IndexError,OverflowError) as exc:
        return dict(ok=False,status='unconfirmed',reason=str(exc),mesh_sha256=GARAGE_HASH)
