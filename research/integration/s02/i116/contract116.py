"""BU-D. Public decision checks and private source indexing. No I/O or authority."""
from ..i102 import run102 as R

T = R.T
need = R.need
REQUIRED = (
    'owner', 'authority', 'geometry', 'freeze', 'prepare', 'publish', 'pricing',
    'match', 'crosscheck', 'feedback', 'side', 'register', 'review', 'reserve',
    'receipt', 'remote_commit', 'arrival', 'project', 'legacy', 'rolling', 'archive',
    'current', 'capture', 'adjudicate', 'stop', 'retire', 'close',
)


def require_ports(names):
    """Negative check only. A list of names is never a grant or an application."""
    need(type(names) is tuple and names == REQUIRED, 'unbound_BS1_ports')


def preflight(owner, policy):
    """Only in the separately pinned main root. No cold reader in this closure."""
    from research.sim.s02.p69 import native69, book69, entry69
    from research.sim.s02.p57 import binding57, remote57
    from research.terrain.s02.t82 import match82, world82
    from research.terrain.s02.t83 import longlink83, bridge83
    from research.navigation.s02.n95 import book95, trail102
    from research.navigation.s02.n97 import feedback97
    from research.strategy.s02.e79 import policy as legacy
    from ..i101 import payment101, menu101, protocol101
    from ..i103 import arrival103
    from ..i110 import side110
    from ..i89 import hook89
    # Absence must be detected before app.start reserves even the stationary scan.
    # The external verifier must independently pin the complete byte closure.
    trust = native69._trust()
    host = native69.Native69
    world = world82.World82
    need(entry69.APP == 'research.integration.s02.i103.run103'
         and entry69.attach is native69.attach and native69.Book69 is book69.Book69
         and type(owner) is host and type(owner.world) is world
         and type(owner.current) is binding57.Current
         and type(owner.remote) is remote57.Remote57
         and owner.link.native.remote is owner.remote and owner.remote.link is owner.link
         and owner.world._state == owner.custody.state == 'fresh'
         and owner.phase == 'initial' and owner.remote.state == 'ready'
         and owner.index == owner.closed == owner.join.i == owner.remote.n == 0
         and owner.current.active is owner.join.pending is owner.order is None
         and not owner.busy and not owner.failed and not owner.join.failed,
         'not_pristine_owner')
    ports = dict(owner=native69.require_owner, authority=trust.check_attested,
                 geometry=protocol101.order_check, freeze=book95.freeze,
                 prepare=world.prepare, publish=world.publish, pricing=longlink83.paid_bs1,
                 match=match82.match, crosscheck=bridge83.crosscheck, feedback=feedback97.apply,
                 side=side110.short_capture, register=host.register, review=host.review_current,
                 reserve=host.reserve_checked, receipt=payment101.verify_frame,
                 remote_commit=remote57.Remote57.commit, arrival=arrival103.settle,
                 project=menu101.opportunity, legacy=legacy.choose, rolling=policy.choose,
                 archive=host.archive, current=host.current_i98, capture=trail102.snapshot,
                 adjudicate=host.adjudicate, stop=hook89.project, retire=world.retire,
                 close=host.after_archive)
    require_ports(tuple(k for k,v in ports.items() if callable(v)))
    need(all(callable(f) for f in (host.reserve_initial, host.install_live, host.freeze_book,
         host.delivered_current,host.quote_id,host.catalog,host.attest_menu,host.note_saved,
         owner.join.verify_receipt,owner.join.verify_prefix,world.ingest,world.for_i99,
         world.read,world.check_trace,world.coverage,world.page,bridge83.preflight,
         book95.checked,book95.adjudicate,book95.by_method,arrival103.limits,
         arrival103.ledger,arrival103.follow,arrival103.alternatives, R.legacy,
         R.offline, R._ordinary, R.transition, payment101.consume_remote, payment101.attest,
         payment101.map_check, payment101.check_page, payment101.physical_context)),
         'absent_protocol_operation')
    need(policy.choose.__module__ == 'research.strategy.s02.e91.policy' and
         legacy.choose.__module__ == 'research.strategy.s02.e79.policy' and
         {'rolling','B4','rate','cumulative'} <= set(policy.METHODS), 'strategy_identity')


def decide(request, *, page_index):
    """Read a complete BS1 projection once. No later page or prior labels admitted."""
    need(type(page_index) is int and page_index in (0,1), 'not_decision_page')
    need(type(request) is dict and set(request)=={'budget_ns','words','seen','complete'}
         and request['complete'] is True and type(request['budget_ns']) is int
         and request['budget_ns']==(2-page_index)*T and type(request['words']) is list,
         'not_current_complete_projection')
    rows=request['words']
    heads=set()
    for r in rows:
        need(type(r) is dict and set(r)=={'word','cost_ns','events'}
             and type(r['word']) is list and 1<=len(r['word'])<=2-page_index
             and type(r['cost_ns']) is int and r['cost_ns']==len(r['word'])*T,
             'not_payable_in_window')
        word=R._word(r['word'])
        if len(word)==1:
            heads.add(word[0])
    need(all(r['word'][0] in heads for r in rows),'missing_payable_head')
    result=R.offline(request,method='rolling')
    answer=result['choice']
    chosen=answer['id']
    need(result['issued'] is False and result['opportunity_only'] is True
         and type(answer['reason']) is str and answer['reason'].strip()
         and (chosen is None or type(chosen) is int)
         and all(type(j) is int and 0<=j<len(rows) for j in answer['ties'])
         and all(k in result['ordinary'] for k in ('B4','rate','cumulative')),
         'incomplete_comparison')
    return result


def position116(local, eligible, original):
    """All indices zero based. The source and original occurrence are NOT local."""
    need(type(local) is int and type(eligible) is tuple and 0<=local<len(eligible)
         and type(original) is tuple, 'invalid_local')
    lookup={}
    for n, x in enumerate(original):
        key=(x['source_index'],x['packet_count'])
        need(type(x['occurrence']) is int and x['occurrence']==n and
             type(key[0]) is type(key[1]) is int and key[0]>=0 and key[1]>0
             and key not in lookup, 'bad_original_address')
        lookup[key]=n
    seq=[]
    for k in eligible:
        need(type(k) is tuple and len(k)==2 and all(type(z) is int for z in k)
             and k in lookup and (not seq or lookup[k]>seq[-1]),'eligible_not_subsequence')
        seq.append(lookup[k])
    return seq[local]


def selected116(j, result, inputs, rows, links, book, proof, frame_index):
    """Immediately before current recheck. Never re-rank the aliases or query again."""
    eligible=proof['eligible']
    n=position116(j,eligible,book['index'])
    item=book['index'][n]
    row, a = rows[j], links[j]
    src,k=eligible[j]
    status=proof['index'][n]
    need(len(rows)==len(links)==len(inputs['words'])==len(eligible) and
         type(frame_index) is int and frame_index in (0,1) and
         book['scope']['i']==frame_index and proof['deadline_ns']==3*T and
         inputs['budget_ns']==(2-frame_index)*T and
         result['choice']['id']==j and j in result['choice']['ties'] and
         status['eligible'] is status['due'] is True and status['qualification']=='verified'
         and status['occurrence']==n and status['source_index']==a['source_index']==row['source_index']==src
         and status['packet_count']==row['count']==a['cut_count']==k and
         item['route_id']==a['route_id']==row['route_id']==book['rows'][src]['route_id']
         and status['uid']==item['uid']==row['uid']==a['uid']==a['terrain_id']
         and item['kind']==row['kind']==a['kind'] and
         status['offer_ns']==a['offer_ns']==inputs['words'][j]['cost_ns']==k*T and
         result['choice']['plan']==inputs['words'][j]['word']==
         [R.ident.motion(p['effective']) for p in row['packets']] and
         a['wire']==R.ident.digest(row['packets'][0]['parts']) and
         R.ident.name(a['registration']) and a['token']==proof['token'],
         'selected_occurrence_mismatch')
