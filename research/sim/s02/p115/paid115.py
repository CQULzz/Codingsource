"""P93 read-only ordering check with exactly the P113 new-domain run binding."""
_RUN = 'BS1_INDOOR_01'
_T = 100_000_000
_D = 30_000_000_000
_TRIO = ('clock', 'registered_scan', 'state_estimation')


def _need(ok, why):
    if not ok:
        raise ValueError('P93/' + why)


def _mono(*xs):
    _need(all(type(x) is int and x > 0 for x in xs)
          and all(a <= b for a, b in zip(xs, xs[1:])), 'monotonic ns')


def _equal(*xs):
    _need(all(type(x) is type(xs[0]) and x == xs[0] for x in xs[1:]), 'binding')


def check_paid(*, run, i, wall_ns, earlier_ns, lower_ns, prior_edge, digest,
               envelope, reservation_sha, paid, private_reserved, sent,
               group, committed, bundle):
    """group in original order, not a dictionary keyed by topic.
    envelope and reservation_sha come from reserved in the independent chain.
    lower_ns is compulsory for each nonterminal paid slot with a next order.
    None leaves no edge to spend. No outcome or permission is issued here.
    """
    _need(type(i) is int and 0 <= i < 3, 'index')
    _mono(wall_ns)
    _mono(earlier_ns)
    limit = min(wall_ns, earlier_ns)
    order, d, receipt = envelope['order'], paid['data'], paid['receipt']
    parent, permit = order['source_parent'], order['permit_sha256']
    parts = order['parts']
    _need(type(run) is str and run.strip() and run not in (_RUN,'c73g3_a01'), 'new root')
    cmd = digest([parent, run, i, parts])
    nonce = digest([run, parent, i, parts, permit])
    _equal(order['run_id'], receipt['run_id'], run)
    _equal(i, order['index'], d['i'], receipt['i'], sent['slot'],
           private_reserved['slot'], committed['slot'], bundle['index0'])
    _equal(parent, private_reserved['parent'], committed['parent'], receipt['parent_sha256'])
    _equal(permit, private_reserved['permit'], committed['permit'])
    _equal(cmd, order['command_sha256'], committed['command'], receipt['command_sha256'], d['command'])
    _equal(nonce, envelope['nonce'], private_reserved['nonce'])
    _equal(paid['reservation'], reservation_sha)
    _equal(d['stream'], receipt['stream_sha256'], committed['stream'])
    _equal(d['mac'], bundle['digest'])
    _equal(i*_T, sent['time_ns'], receipt['start_ns'])
    _equal((i+1)*_T, receipt['end_ns'])
    if i:
        _need(type(prior_edge) is tuple and len(prior_edge) == 4, 'missing preceding bound')
        j, stream, prev_cb, cutoff = prior_edge
        _equal(j, i-1)
        _equal(stream, parent)
        _mono(prev_cb, order['checked_mono_ns'])
        _mono(cutoff)
        limit = min(limit, cutoff)
    else:
        _need(prior_edge is None and permit is None, 'startup')
    _equal(sent['expires'], order['before_mono_ns'])
    _mono(sent['expires'], limit)
    u, v = sent['pub_ns'], sent['done_ns']
    _equal(u, d['submitted'], receipt['published_ns'], committed['published_ns'])
    _need(len(group) == 6 and group[0]['name'] == 'planar_trajectory'
          and [r['name'] for r in group[4:]] == ['get_request', 'get_reply']
          and sorted(r['name'] for r in group[1:4]) == list(_TRIO), 'one of each')
    for r in group:
        _equal((i+1)*_T, r['expected_ns'])
    gate = sent['gate21']
    _equal(gate['slot'], i)
    _equal(gate['side'], 'publish')
    _mono(order['checked_mono_ns'], d['dispatch']['checked'], bundle['request_received'],
          gate['locked'], gate['checked'], group[0]['receipt']['mono'], u, v, gate['released'])
    _need(u < sent['expires'] and v < sent['expires'], 'expired call/return')
    last = gate['released']
    callbacks = []
    for r in group[1:4]:
        sel = r['selection']
        c = r['callback_ns']
        _mono(last, sel['take_start'], sel['take_end'], c, r['receipt']['mono'])
        last = r['receipt']['mono']
        callbacks.append(c)
    cb = min(callbacks)
    _equal(cb, d['callback_ns'], committed['callback_ns'], receipt['callback_ns'])
    _mono(last, group[4]['receipt']['mono'], group[5]['receipt']['mono'],
          bundle['send_begin'], d['rx_ns'], d['received'])
    if lower_ns is None or i == 2:
        return None
    _mono(lower_ns, u)
    return (i, d['stream'], cb, min(wall_ns, cb+_D, u+_D, lower_ns+_D))
