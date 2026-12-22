"""One budgeted grid-to-grid request for an existing Scout mission layer. No ROS I/O."""
from contextlib import nullcontext
from .sight import simplify
from .locked import compact, fixed_dp, sha
from ..planar import astar, scalar_map
from scout_navigation.terrain import pose


def query(layer, root, target, *, smooth=True, freeze=None, stage=None, record=None, cap=200000):
    """Return a Scout grid plan or an explicit refusal. Call ingress before and egress after.

    The caller owns the MeteredLayer and shared frame budget. BudgetExhausted propagates
    for the engine to drop any partially assembled action. No previous route is accepted.
    freeze(kind, bytes) is an optional write-only archive hook, with ignored return value.
    """
    if not __debug__:
        raise RuntimeError('safety assertions required')
    layer.current()
    root, target = pose(root), pose(target, goal=True)
    if not 0 <= cap <= 200000:
        raise ValueError('XY expansion share out of range')
    if not hasattr(layer,'report') or layer.limit is None or not 0 < layer.limit <= 16384:
        raise ValueError('requires shared motion budget up to 16384')
    stage = stage or (lambda label: nullcontext())
    data = {} if record is None else record
    common = dict(task=layer.m.task, start=root, goal=target, version=layer.version)
    def refuse(status, why=None):
        return dict(common, ok=False, status=status, why=why)
    with stage('scalar_map'):
        cost, origin, meta, lookup = scalar_map(layer.m, 'mean')
        data.update(map=meta, target=target)
        assert meta['counts']['supported'] == len(layer.support)
    with stage('astar'):
        raw, search = astar(cost, origin, root[:2], target[:2], cap=cap)
        data['search'] = search
    if raw is None:
        return refuse(search['status'])
    with stage('sight'):
        path, info = simplify(cost, origin, raw, smooth)
        data['sight'] = info
    if path is None:
        return refuse(info['status'])
    with stage('freeze_xy'):
        raw_bytes, chosen = compact(raw), compact(path)
        digest = sha(chosen)
        if freeze is not None:
            freeze('raw', raw_bytes)
            freeze('xy', chosen)
        data.update(raw_sha256=sha(raw_bytes), xy_sha256=digest, samples_d_C_R_source=lookup(path))
    with stage('endpoints'):
        data['endpoints'] = dict(root=layer.check(root, 'S'), goal=layer.check(target, 'S'))
    for name in ('root','goal'):
        gate = data['endpoints'][name]
        if gate[0] != 'ok':
            return refuse('unsupported_pose', gate[:2])
    with stage('fixed_dp'):
        data['dp'] = {}
        plan = fixed_dp(layer, root, target, path, digest, data['dp'])
        data['plan'] = plan
    if plan is None:
        return refuse('fixed_xy_rejected', ('empty_layer',data['dp']['exhausted']))
    with stage('atomic_replay'):
        proof = layer.replay(root, plan['word'], audit=True)
        data['proof'] = proof
    if not proof['ok']:
        return refuse('atomic_rejected', (proof['reason'],proof['key']))
    layer.current()
    assert (proof['end'], proof['ns']) == (plan['end'], plan['ns'])
    arc = dict(proof, start=root, target=target, version=layer.version, method='mean_ps16' if smooth else 'mean',
               word=plan['word'])
    return dict(common, **proof, word=plan['word'], status='verified', waypoints=[root, proof['end']],
                segments=[arc], stats=dict(searches=1, astar_pops=search['expanded'], connected=1,
                                           hybrid_calls=0, sight_pairs=info['work']['pairs'],
                                           sight_atoms=info['work']['atoms']))
