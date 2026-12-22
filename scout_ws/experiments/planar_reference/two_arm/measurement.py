"""Read-only counters for the isolated study. No clock value is read by any search."""
from time import perf_counter_ns, process_time_ns, thread_time_ns
from scout_navigation.work import MeteredLayer, BudgetExhausted, CandidateBudget
from .price_review.bounded import Engine as DecisionEngine, RankedSearch, isolated
from .planar import closed_clearance, scalar_map


def sample():
    return perf_counter_ns(), process_time_ns(), thread_time_ns()


def elapsed(start):
    end = sample()
    return dict(zip(('wall_ns','cpu_ns','thread_ns'), (b-a for a,b in zip(start,end))))


class AccountingLayer(MeteredLayer):
    """The parent alone grants requests. Keep separate counts for denied admissions."""
    frame_denied = slice_denied = 0

    def charge(self):
        try:
            super().charge()
        except BudgetExhausted:
            self.frame_denied += 1
            raise
        except CandidateBudget:
            self.slice_denied += 1
            raise


class InstrumentedSearch(RankedSearch):
    def refresh(self):
        if self.version != self.m.version:
            self.edt = None
        super().refresh()

    def field(self):
        if self._field is not None:
            return super().field()
        def clearance(valid):
            start = sample()
            result = closed_clearance(valid)
            self.edt = elapsed(start)
            return result
        measured = isolated(scalar_map,closed_clearance=clearance)
        return isolated(RankedSearch.field,scalar_map=measured)(self)


def summarize(detail):
    """Summarize only generated offers, never create the omitted search branches."""
    result = {}
    if 'search' in detail:
        result['generated'] = detail['search']['generated']
    if 'dp' not in detail:
        return result
    dp = detail['dp']
    checked,passed = dp['checked_candidates'],dp['passed_labels']
    denied = len(dp['denials'])
    skipped = dp['skipped']
    result['dp'] = dict(offers=dp['candidates'],started=checked,passed=passed,denied=denied,
                        interrupted=checked-passed-denied,dominated=skipped,
                        pending=dp['candidates']-checked-skipped,
                        skipped_atomic_upper=dp['skipped_atomic_upper'],
                        certificates=len(dp['certificates']))
    if 'plan' in detail:
        result['reproduced_xy_sha256'] = detail['plan']['reproduced_xy_sha256']
    return result


class Engine(DecisionEngine):
    _ingest = isolated(DecisionEngine._ingest,PlanarSearch=InstrumentedSearch,MeteredLayer=AccountingLayer)

    def ingest(self,*args,**kwargs):
        start = sample()
        try:
            return super().ingest(*args,**kwargs)
        finally:
            self.last_ingest = elapsed(start)

    def account(self,plan=None):
        layer = self.mission.layer
        # A cut during maintenance has no completed snapshot or valid graph.
        obs = dict(ingest=self.last_ingest,plan=plan,edt=None,by_query=[],
                   frame_denied=layer.frame_denied,slice_denied=layer.slice_denied,
                   attempted=layer.requests+layer.frame_denied+layer.slice_denied,
                   cache_hits=layer.requests-layer.fresh)
        if plan is not None:
            obs.update(edt=self.graph.edt,by_query=[summarize(d) for d in self.graph.details])
        return obs

    def plan(self):
        start = sample()
        row = super().plan()
        row['planar_account'] = self.account(elapsed(start))
        return row
