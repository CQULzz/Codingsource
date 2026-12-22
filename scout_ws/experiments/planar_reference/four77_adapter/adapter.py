"""Two opt-in profiles on a private copy of the pinned four77 Engine, without ROS imports."""
from contextlib import contextmanager
import difflib
import hashlib
from pathlib import Path
from time import perf_counter_ns, process_time_ns
from scout_navigation import engine
from scout_navigation.direct import DirectSearch
from scout_navigation.terrain import pose
from scout_navigation.work import BudgetExhausted, CandidateBudget
from ..planar import scalar_map, astar
from ..post_smooth.locked import compact, fixed_dp, sha
from ..post_smooth.sight import PAIRS, ATOMS
from .sight_frame import simplify

PROFILES = ('planar_mean','planar_mean_ps16')
ORIGINAL = '1064690337b37e12fb1eef518e30c5c3cfd6787755237f9eb846034ff0e18103'


class PlanarSearch(DirectSearch):
    def refresh(self):
        if self.version != self.m.version:
            self._page = None
            self._field = None
            self.build_count = 0
            self.clearance_cpu_ns = self.clearance_wall_ns = 0
            self.page_reuses = 0
        super().refresh()

    def begin_query(self):
        super().begin_query()
        self.pair_remaining = PAIRS
        self.atom_remaining = ATOMS
        self.menu = []
        self.details = []
        self.per_frame = {}

    @contextmanager
    def charge_block(self, name, dst):
        start = self.layer.requests, self.layer.fresh, perf_counter_ns(), process_time_ns()
        try:
            yield
        finally:
            dst[name] = dict(requests=self.layer.requests-start[0], fresh=self.layer.fresh-start[1],
                             wall_ns=perf_counter_ns()-start[2], cpu_ns=process_time_ns()-start[3])

    def prepare_sites(self):
        with self.charge_block('measured_nominations', self.per_frame):
            super().prepare_sites()

    def bootstrap_sites(self):
        with self.charge_block('prior_nominations', self.per_frame):
            return super().bootstrap_sites()

    def screen(self, ports):
        self.menu = list(ports)
        with self.charge_block('terminal_screen', self.per_frame):
            super().screen(self.menu)

    def field(self):
        self.layer.current()
        key = (id(self.m), id(self.layer), self.m.version, self.m.ns)
        if self._field is not None:
            assert self._page == key
            self.page_reuses += 1
            return self._field
        wall, cpu = perf_counter_ns(), process_time_ns()
        raster, origin, self.meta, _ = scalar_map(self.m, 'mean')
        assert self.meta['counts']['supported'] == len(self.layer.support)
        self._field, self._page = (raster, origin), key
        self.clearance_cpu_ns = process_time_ns()-cpu
        self.clearance_wall_ns = perf_counter_ns()-wall
        self.build_count += 1
        assert self.build_count == 1
        return self._field

    def report(self):
        out = super().report()
        out.update(ordered_ports=self.menu, common_stages=self.per_frame, sight_pairs=PAIRS-self.pair_remaining,
                   sight_atoms=ATOMS-self.atom_remaining, scalar_builds=self.build_count, scalar_reuses=self.page_reuses,
                   scalar_cpu_ns=self.clearance_cpu_ns, scalar_wall_ns=self.clearance_wall_ns,
                   scalar_sha256=self.meta['cost_sha256'] if self._field is not None else None)
        return out

    def plan(self, goal, *, start=None, max_edges=None, max_hybrid=None, hybrid_cap=None, astar_cap=None):
        self.refresh()
        assert self.profile in PROFILES and self.layer.limit == 16384 and self.layer.slice_limit is None
        s = pose(self.m.root if start is None else start)
        t = pose(goal, goal=True)
        stats = dict(astar_pops=0, searches=0, connected=0, hybrid_calls=0)
        out = dict(task=self.m.task, version=self.version, start=s, goal=t, ok=False, stats=stats, failures=[])
        info = dict(start=s, goal=t, pops=0, prefix=self.prefix_round, stages={})
        data = dict(start=s, target=t)
        self.queries.append(info)
        self.details.append(data)
        before, fresh = self.layer.requests, self.layer.fresh
        wall, cpu = perf_counter_ns(), process_time_ns()

        def reject(status, why=None, normalized=None):
            info.update(status=normalized or status, reason=status, why=why)
            return dict(out,status=status,why=why)
        try:
            # Match direct.py, including repeat endpoint requests and their position before share.
            with self.charge_block('endpoints',info['stages']):
                if not self.layer.ok(s) or not self.layer.ok(t):
                    return reject('unsupported_pose',self.layer.why(s if not self.layer.ok(s) else t,'S'))
            if self.prefix_round and self.screens[t]['status'] == 'closed_terminal_component':
                return reject('closed_terminal')
            share = self.pending
            self.pending = max(1,share-1)
            cap = self.remaining//share
            self.layer.share(share)
            info.update(cap=cap, remaining_goals=share, slice_limit=self.layer.slice_limit,
                        before_shared=self.layer.requests)
            with self.charge_block('scalar',info['stages']):
                field, origin = self.field()
            with self.charge_block('astar',info['stages']):
                raw, search = astar(field, origin, s[:2], t[:2], cap=cap)
                data['search'] = search
                info.update(pops=search['expanded'], xy_status=search['status'], heap_pops=search['pops'])
                stats.update(searches=1, astar_pops=search['expanded'])
            if raw is None:
                status = search['status']
                return reject(status, None, 'budget' if status=='xy_budget' else None)
            with self.charge_block('sight',info['stages']):
                xy, check = simplify(field, origin, raw, self.profile==PROFILES[1],
                                     self.pair_remaining, self.atom_remaining)
                data.update(raw=raw, sight=check, xy=xy)
                w = check['work']
                self.pair_remaining -= w['pairs']
                self.atom_remaining -= w['atoms']
                assert min(self.pair_remaining,self.atom_remaining) >= 0
                info.update(sight_status=check['status'], sight_work=w, raw_sha256=sha(compact(raw)))
                if xy is None:
                    return reject(check['status'], None, 'budget')
                digest = sha(compact(xy))
                info.update(xy_sha256=digest, xy_nodes=len(xy), xy_m=check['length_m'])
            with self.charge_block('locked_dp',info['stages']):
                audit = data['dp'] = {}
                plan = fixed_dp(self.layer,s,t,xy,digest,audit)
                if plan is None:
                    layer = audit['layers'][-1]
                    reasons = sorted({e['reason'] for e in audit['denials'][layer['first_denial']:]})
                    return reject('fixed_xy_rejected',('empty_layer',audit['exhausted'],reasons))
                data['plan'] = plan
            with self.charge_block('forced_replay',info['stages']):
                proof = self.layer.replay(s,plan['word'],audit=True)
                assert proof['ok'] and proof['ns']==plan['ns'] and proof['end']==plan['end']
                data['proof'] = proof
            arc = dict(proof,start=s,target=t,version=self.version,method=self.profile,word=plan['word'])
            self.edges[s,t] = arc
            stats['connected'] = 1
            info.update(status='verified', word=plan['word'])
            return dict(out,ok=True,status='verified',word=plan['word'],segments=[arc],waypoints=[s,proof['end']],
                        **{k:proof[k] for k in ('ns','margin','prior_checks','end')})
        except CandidateBudget:
            return reject('candidate_budget')
        except BudgetExhausted:
            info['status'] = 'work_budget'
            raise
        finally:
            self.layer.release()
            self.remaining -= info['pops']
            assert self.remaining >= 0
            info.update(requests=self.layer.requests-before,fresh=self.layer.fresh-fresh,
                        wall_ns=perf_counter_ns()-wall,cpu_ns=process_time_ns()-cpu)
            assert sum(a['requests'] for a in info['stages'].values()) == info['requests']
            assert sum(a['fresh'] for a in info['stages'].values()) == info['fresh']


def private_engine():
    """Isolated class definition. No file writes, source-tree patch, sys.modules replacement or global hook."""
    path = Path(engine.__file__)
    raw = path.read_bytes()
    if not __debug__ or hashlib.sha256(raw).hexdigest() != ORIGINAL:
        raise RuntimeError('requires unmodified pinned four77 engine.py and assertions')
    source = raw.decode()
    assert source.count('"direct_hybrid","full_grid"') == 6
    changed = source.replace('"direct_hybrid","full_grid"', '"direct_hybrid","full_grid","planar_mean","planar_mean_ps16"')
    old = 'self.graph = DirectSearch(m,self.search_profile)'
    assert changed.count(old) == 1
    changed = changed.replace(old,'self.graph = (PlanarSearch if self.search_profile in PROFILES else DirectSearch)(m,self.search_profile)')
    scope = dict(vars(engine),PlanarSearch=PlanarSearch,PROFILES=PROFILES)
    exec(compile(changed,'<private-four77-planar-engine>','exec'),scope)
    patch = ''.join(difflib.unified_diff(source.splitlines(True),changed.splitlines(True),
                                        fromfile='four77/engine.py',tofile='private/engine.py'))
    return scope['Engine'], patch


Engine, PATCH = private_engine()


def create(goal, profile):
    if profile not in PROFILES:
        raise ValueError('expected a planar comparison profile')
    return Engine(goal, sim_prior=True, mode='navigation', search_profile=profile, prefix_profile='progress',
                  update_profile='full', action_budget=16384)
