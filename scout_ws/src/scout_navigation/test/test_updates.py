"""Exact support-cache regressions using a translated registered GPU snapshot.

Only the designated evidence bit or channel is perturbed. These tests exercise
invalidation and are not navigation or sensor performance experiments.
"""
from pathlib import Path

import numpy as np
import pytest

from scout_navigation.audit import load_packet
from scout_navigation import lattice as T
from scout_navigation.motion import template
from scout_navigation.storage import SIZE
from scout_navigation.terrain import Mission
from incremental import extract
from scout_navigation.updates import LocalChecks


SOURCE = Path(__file__).resolve().parents[3]/"evidence/perception/registered/frame_0048.npz"


def shifted():
    if not SOURCE.is_file():
        pytest.skip("requires the registered 16_40_20 HT snapshot")
    p, _ = load_packet(SOURCE)
    # Put the verified frame-48 forward sweep on four negative-coordinate tiles.
    root = (-SIZE, -SIZE, 4, -1)
    p["xy"] = p["xy"].copy()
    p["xy"][:2] += np.asarray([root[0]-9, root[1]-66])*T.S
    return p, root


def snapshot(reference, i):
    page = {k: np.copy(v) for k,v in reference.items()}
    page["ns"] = int(page["ns"])+i
    return page


def at(p, xy):
    return tuple(round(t/T.S)+120-x for t,x in zip(p["xy"][:2],xy))


def checker():
    return LocalChecks()


def step(m, local, page, root):
    m.ingest_ht(page, task=m.task, parent=m.version, root=root)
    layer = m.layer
    local.begin(layer)
    assert extract(local) == extract(layer)
    for c in ("F", "R", "+", "-", "FF", "RF", ""):
        assert local.replay(root,c,audit=True) == layer.replay(root,c,audit=True)
    return local.replay(root,"F",audit=True)


def test_negative_seam_and_blocking_witness_transitions():
    p, root = shifted()
    m = Mission("boundaries", root)
    local = checker()
    assert step(m, local, snapshot(p, 1), root)["ok"]
    touched = {(x+root[0],y+root[1]) for x,y in template(root[2],"F")[2]}
    assert {(x//SIZE,y//SIZE) for x,y in touched} == {(-2,-2),(-2,-1),(-1,-2),(-1,-1)}
    assert step(m, local, snapshot(p, 2), root)["ok"]
    assert local.stats["support_reuse"] > 0

    # Reject at a formerly measured body cell across the seam. No fresh sample
    # may clear this transient veto until the dedicated fresh bit arrives.
    cell = (root[0]-1,root[1]-1)
    assert cell in touched and cell in m.direct
    ij = at(p,cell)
    def blocked(i, permanent):
        q = snapshot(p, i)
        for key in ("me","fresh","v"):
            q[key][ij] = False
        q["ob"][ij] = True
        q["hard"][ij] = permanent
        return q
    rejected = step(m,local,blocked(3,False),root)
    assert rejected["reason"] == "obstacle" and rejected["key"] == cell
    stale = snapshot(p, 4)
    stale["fresh"][ij] = False
    assert step(m,local,stale,root) == rejected
    assert local.stats["blocking_cell_reuse"] > 0
    fresh = snapshot(p, 5)
    fresh["fresh"][ij] = True
    assert step(m,local,fresh,root)["ok"] and cell not in m.veto
    assert step(m,local,blocked(6,True),root) == rejected
    fresh["ns"] += 2
    assert step(m,local,fresh,root) == rejected and cell in m.hard


def test_recheck_current_direction_and_missing_evidence_on_unchanged_support():
    p, root = shifted()
    m = Mission("channels", root)
    local = checker()
    ref = step(m,local,snapshot(p,1),root)
    assert ref["ok"] and ref["margin"] > 0
    dx,dy,k,_ = template(root[2],"F")[1][0]
    xy = root[0]+dx,root[1]+dy
    ij = at(p,xy)
    diminished = snapshot(p, 2)
    diminished["s"][(k,*ij)] = .501
    assert 0 < step(m,local,diminished,root)["margin"] < .002
    denied = snapshot(p, 3)
    denied["s"][(k,*ij)] = .49
    low = step(m,local,denied,root)
    assert low["reason"] == "direction" and low["key"][:3] == (*xy,k)
    unscored = snapshot(p, 4)
    unscored["v"][ij] = False
    assert step(m,local,unscored,root)["reason"] == "no_score"
    assert step(m,local,snapshot(p,5),root) == ref
    assert local.stats["support_reuse"] > 0

    # Within a simulation mission a past low directional score stays binding.
    sim = Mission("latch", root, sim_prior=True, start_xy=(0.,0.))
    assert step(sim,local,snapshot(p,1),root)["ok"]
    assert step(sim,local,denied,root)["reason"] == "latched_low"
    assert step(sim,local,snapshot(p,4),root)["reason"] == "latched_low"


def test_old_layer_must_expire_and_gap_discards_both_caches():
    p, root = shifted()
    m = Mission("versions", root)
    local = checker()
    assert step(m,local,snapshot(p,1),root)["ok"]
    assert step(m,local,snapshot(p,2),root)["ok"]
    assert local.stats["support_reuse"] and local.stats["blocking_cell_reuse"]
    old = m.layer
    m.ingest_ht(snapshot(p,3), task=m.task, parent=m.version, root=root)
    with pytest.raises(ValueError, match="superseded"):
        local.ok(root,"F")
    with pytest.raises(ValueError, match="superseded"):
        local.replay(root,"F",audit=True)
    with pytest.raises(ValueError, match="superseded"):
        local.begin(old)
    assert step(m,local,snapshot(p,4),root)["ok"]
    assert not local.stats["support_reuse"] and not local.stats["blocking_cell_reuse"]
    other = Mission("versions", root)
    assert step(other,local,snapshot(p,5),root)["ok"]
    assert not local.stats["support_reuse"] and not local.stats["blocking_cell_reuse"]


def test_blocking_witness_does_not_freeze_reason_or_first_coordinate():
    p, root = shifted()
    m = Mission("reason",root)
    local = checker()
    assert step(m,local,snapshot(p,1),root)["ok"]
    ij = at(p, (root[0]-1,root[1]-1))
    missing = snapshot(p,2)
    for key in ("me","fresh","v"):
        missing[key][ij] = False
    first = step(m,local,missing,root)
    assert first["reason"]=="unknown"
    blocked = snapshot(missing,1)
    blocked["ob"][ij]=True
    second = step(m,local,blocked,root)
    assert second["key"]==first["key"] and second["reason"]=="obstacle"
    assert local.stats["blocking_cell_reuse"] > 0
    # Add a new earlier hole to the SAME sweep. Reusing the old Boolean must
    # not hide a new first failure in the detailed feedback for an old arc.
    from scout_navigation.terrain import _spans
    j,a,_ = _spans(root[2],"F")[0]
    earlier = root[0]+a,root[1]+j
    assert earlier!=first["key"]
    next_page = snapshot(blocked,1)
    for key in ("me","fresh","v"):
        next_page[key][at(p,earlier)]=False
    third = step(m,local,next_page,root)
    assert third["key"]==earlier and third["reason"]=="unknown"
