"""I102 BS. One policy loop, no dispatch, IO, registration minting or simulator.
Only a separately admitted P69 owner can enter the native three-page path.
"""
from collections import defaultdict
from copy import deepcopy
from fractions import Fraction
from hashlib import sha256
import json
from time import monotonic_ns

from research.integration.s02.i98 import step98 as ident

T = ident.T
need = ident.require
LIMIT = ident.LIMIT
NAV = ("single", "v1", "layered", "full")
STRATEGIES = ("rate", "E91", "cumulative", "B4")


def matrix():
    """Design, not registered jobs. The restricted traditional library is NOT single."""
    return tuple(dict(scene=scene, navigation=n, method=m, packets=2400,
                      return_packets=600, primary=n in NAV[:2] and m in STRATEGIES[:2])
                 for scene in ("indoor", "tunnel") for n in NAV for m in STRATEGIES)


def _eq(x, y, reason):
    need(ident.digest(x) == ident.digest(y), reason)


def _word(x):
    need(type(x) in (list, tuple) and x, "empty_physical_word")
    return tuple(ident.name(v) for v in x)


def _ordinary(req):
    """Exact whole-word scores, including zero-area positive terminal delivery."""
    need(type(req) is dict and set(req) == {"complete","words","seen","budget_ns"}
         and type(req["complete"]) is bool, "strategy_boundary")
    H = ident.integer(req["budget_ns"])
    need(type(req["words"]) is list and type(req["seen"]) is list, "denominator")
    seen = {ident.integer(k) for k in req["seen"]}
    need(len(seen)==len(req["seen"]), "duplicate_seen")
    prefixes, aliases, costs, metrics = {}, defaultdict(list), [], []
    scores = {k:{} for k in ("rate","cumulative","B4","nearest","head_count","head_rate")}
    for j,r in enumerate(req["words"]):
        need(type(r) is dict and set(r)=={"word","cost_ns","events"}, "private_fields")
        w = _word(r["word"])
        c = ident.integer(r["cost_ns"])
        need(c == len(w)*T, "paid_duration")
        first = {}
        for tick,k in r["events"]:
            need(0 < ident.integer(tick) <= c and tick % T == 0, "delivery_time")
            ident.integer(k)
            first[k] = min(first.get(k,tick),tick)
        # Compare each packet delta, even at non-stop common prefixes.
        by_tick = defaultdict(list)
        for k,t in first.items():
            by_tick[t].append(k)
        for z in range(1,len(w)+1):
            event = tuple(sorted(by_tick[z*T]))
            need(prefixes.setdefault(w[:z], event)==event, "future_dependent_forecast")
        aliases[w].append(j)
        costs.append(c)
        new = [t for k,t in first.items() if k not in seen]
        n = len(new)
        area = n*H-sum(new) if c<=H else None
        metrics.append(dict(index=j,price_ns=c,expired=c>H,new_count=n,
                            first_ns=min(new,default=None),area_key_ns=area))
        if c>H or not n or not req["complete"]:
            continue
        scores["rate"][j] = Fraction(n,c)
        scores["cumulative"][j] = n
        scores["B4"][j] = area
        scores["nearest"][j] = -c
        if len(w)==1:
            scores["head_count"][j] = n
            scores["head_rate"][j] = Fraction(n,c)
    def summary(d):
        best = max(d.values(),default=None)
        ties = sorted(j for j in d if d[j]==best)
        uid = min(ties,key=lambda j:(costs[j],j),default=None)
        return dict(id=uid,ties=ties,plan=[] if uid is None else list(req["words"][uid]["word"]),
                    score=None if best is None else [best.numerator,best.denominator],
                    heads=sorted({req["words"][j]["word"][0] for j in ties}))
    return ({m:summary(v) for m,v in scores.items()},metrics,list(aliases.values()))


def offline(request, *, method="B4"):
    """Only anonymous forecasts enter E91. No right to issue or claim coverage."""
    from research.strategy.s02.e91 import policy
    base,metrics,aliases = _ordinary(request)
    chosen = _strategy(method)
    answer = policy.choose(deepcopy(request),chosen)
    need(set(answer)=={"id","ties","plan","score","reason"}, "E91_answer")
    ref = base["B4" if chosen=="rolling" else chosen]
    for key in ("id","ties","plan","score"):
        _eq(answer[key],ref[key],"E91_"+key)
    return dict(method=method,algorithm=chosen,choice=answer,ordinary=base,
                metrics=metrics,aliases=aliases,complete=request["complete"],
                opportunity_only=True,issued=False)


def _strategy(method):
    # rolling = re-evaluate all complete words every packet. Never rename it
    # a separate algorithm when its one-page objective is exactly B4.
    need(method in STRATEGIES+("nearest","head_count","head_rate","rolling"),"method")
    return "rolling" if method=="E91" else method


def _project(rows, known, remaining, complete):
    """Local inverse stays in rows. Strategy receives only ordinal anonymous keys."""
    keys = set(known)
    for row in rows:
        keys.update(k for t,k in row["events"])
    names = {k:j for j,k in enumerate(sorted(keys))}
    words = []
    for row in rows:
        packet_ids = [ident.motion(p["effective"]) for p in row["packets"]]
        words.append(dict(word=packet_ids,cost_ns=len(packet_ids)*T,
                          events=sorted([t,names[k]] for t,k in row["events"])))
    return dict(words=words,seen=sorted(names[k] for k in known),
                complete=complete,budget_ns=remaining)


def transition(previous, request, result, *, prior_paid_motion, withdrawn=()):
    """Classify a prior intention at the new root, never infer a paid prefix."""
    now = result["choice"]
    current = now["plan"]
    out = dict(hold=False,reroute=False,forced=False,alias_only=None,
               previous_paid=prior_paid_motion is not None)
    if previous is None:
        need(prior_paid_motion is None,"orphan_payment")
        return dict(out,reason="initial" if current else "no_candidate")
    plan = previous["choice"]["plan"]
    need(plan and plan[0]==prior_paid_motion,"intent_receipt_split")
    if len(plan)==1:
        return dict(out,reason="prior_ended")
    old = plan[1:]
    old_head = old[0]
    library = [r["word"] for r in request["words"] if r["cost_ns"]<=request["budget_ns"]]
    heads = {request["words"][j]["word"][0] for j in now["ties"]}
    out.update(remaining_present=old in library,
               same_head_available=any(w[0]==old_head for w in library),
               previous_tied=old_head in heads)
    if not current:
        return dict(out,reason="unresolved" if not request["complete"] else "no_service")
    if current[0]==old_head:
        return dict(out,hold=True,reason="same_intent" if current==old else "same_head_new_tail")
    proven = request["complete"] and old in library and old_head not in heads
    reason = ("safety_revocation" if tuple(old) in withdrawn else
              "favorable_tie" if old_head in heads else
              "preference_changed" if proven else "old_suffix_unresolved")
    return dict(out,reroute=True,forced=proven,reason=reason)


def _packets(row):
    return tuple((row.get("trace") or {}).get("packets",()))


def _trace(root, packets):
    from research.sim.s02.p56.port56 import wire_parts
    x = root
    for j,p in enumerate(packets,1):
        need(ident.state(p["start"])==ident.state(x) and p["end_ns"]==j*T,
             "route_clock_or_root")
        need(ident.literal(wire_parts(p["parts"]))==ident.literal(p["effective"]),
             "wire_substitution")
        x = ident.trace(x,p["effective"])["end"]
        need(ident.state(x)==ident.state(p["cut"]), "end_pose_or_gear")
    return x


def _signature(book):
    """Within-process mutation check, independent of the external serialized quote ID."""
    return sha256(repr(book).encode()).hexdigest()


def _freeze(nav, services, method, budget, owner=None):
    from research.navigation.s02.n95 import book95
    need(method in NAV+("direct","traditional"),"navigation")
    fn = book95.freeze if owner is None else owner.freeze_book
    book = fn(nav,tuple(services),methods=("v1" if method=="single" else method,),budget=budget)
    need(book["complete"] and book["frozen"] is not None,"incomplete_book")
    book95.checked(book)
    f = book["frozen"]
    need(f["authorization"] is False, "material_not_proposal")
    need(f["fingerprint"]==_signature((f["material_token"],f["root"],
                                       tuple(f["routes"]),tuple(f["identities"]))),
         "material_fingerprint")
    return book, _signature(book)


def _native_plan(plan):
    from research.integration.s02.i89.g3checks import pin, REGISTRATION
    need(type(plan) is dict and plan["run"]=="BS1_INDOOR_01" and
         plan["arm"]=="nav_v1_policy_e91" and plan["source_kind"]=="native_live" and
         plan["scene"]=="indoor" and ident.integer(plan["deadline_ns"])==3*T and
         pin(plan["registration"])!=REGISTRATION and
         ident.integer(plan["wall_deadline"])>monotonic_ns(), "BS1_new_domain_required")
    for k in ("arm","source"):
        ident.name(plan[k])
    need(plan["method"]=="rolling" and plan["navigation"]=="v1" and
         plan.get("level","paid")=="paid" and
         ident.integer(plan.get("limit",8))==8 and
         ident.integer(plan.get("search_budget",3000))==3000, "BS1_plan")
    return ident.digest(plan)


def open_native(*,plan,owner):
    """No factory, external signature, deployment or transport is created here."""
    seal = _native_plan(plan)
    from research.sim.s02.p69 import native69
    from research.terrain.s02.t82.world82 import World82
    need(type(owner) is native69.Native69,"P69_only")
    native69.require_owner(owner,plan)
    need(type(owner.world) is World82 and ident.digest(owner.plan)==seal,
         "owner_world_plan")
    # I116. Keep the I102 entry and one owner. The enhanced application is the only instance.
    from ..i103 import run103
    need(__name__=="research.integration.s02.i102.run102" and
         run103.__name__=="research.integration.s02.i103.run103" and
         run103._from102.__module__==run103.__name__ and run103._Native is _Native,
         "BS1_mixed_factory")
    return run103._from102(plan=deepcopy(plan),owner=owner,seal=seal)


def _guarded(fn):
    from functools import wraps
    @wraps(fn)
    def call(self,*a,**k):
        need(self.phase not in ("fault","closed"),"terminal")
        try:
            self._guard()
            return fn(self,*a,**k)
        except BaseException as e:
            # Never retry a paid or reserved operation. Keep all already recorded data.
            self.fault = (self.phase,fn.__name__,type(e).__name__,str(e))
            self.phase = "fault"
            raise
    return call


class _Payments:
    """Reuse only I98's accounting gates. I98.offer would force BR's four methods."""
    observe=ident.Session.observe
    receive=ident.Session.receive
    stop=ident.Session.stop
    report=ident.Session.report
    _same=ident.Session._same
    commit=ident.Session.commit

    def __init__(self,p):
        self.context={k:p[k] for k in ("run","arm","source")}
        self.method,self.navigation=p["method"],p["navigation"]
        self.root,self.end,self.phase,self.i=(0.,0.,0.,0),3*T,"observe",0
        self.last=self.page=self.intent=self.next_frame=None
        self.tokens,self.streams,self.logs=set(),set(),[]
        self.history=ident.digest([p["source"],ident.state(self.root)])
        self.seen,self.veto,self.used=set(),set(),set()


class _Native:
    def __init__(self,plan,owner):
        from research.navigation.s02.n95.nav95 import Planner
        self.p,self.o,self.phase = plan,owner,"new"
        self.nav = Planner(level=plan.get("level","paid"))
        self.seq = _Payments(plan)
        self.cb = self.order = self.saved = self.fault = self.previous = None
        self.seen, self.notes = frozenset(), []
        self.charged_windows=0
        self.deadline = plan["wall_deadline"]

    def _guard(self):
        need(ident.digest(self.o.plan)==ident.digest(self.p),"changed_plan")
        self.o.guard()
        need(monotonic_ns()<self.p["wall_deadline"],"expired_host")

    @_guarded
    def start(self):
        from research.integration.s02.i101.protocol101 import order_check
        need(self.phase=="new","duplicate_start")
        self.order = self.o.reserve_initial()
        self.p = dict(self.p)
        check = dict(self.p,initial_parent=self.o.link.parent)
        self.order = order_check(check,self.seq,self.order,entry=None,
                                  deadline=self.deadline,now=monotonic_ns())
        self.phase="reserved"
        return self.order["before_mono_ns"]

    def _receive(self,f,r):
        from research.integration.s02.i101 import payment101 as pay
        o,s,h = self.o,self.seq,self.order
        prev,self.cb = self.cb,ident.integer(r["callback_ns"])
        self.deadline = min(self.p["wall_deadline"],self.cb+LIMIT)
        sent = ident.integer(r["published_ns"])
        need(0<h["checked_mono_ns"]<=sent<h["before_mono_ns"] and
             sent<=self.cb<=monotonic_ns()<self.deadline, "stale_or_missing_issue")
        actual=o.install_live(f,r,deepcopy(h))
        self.deadline=min(self.deadline,o.deadline)
        need(monotonic_ns()<self.deadline,"earlier_owner_limit")
        before=pay.physical_context(self.p,s,f,h,sent)
        cert=pay.verify_frame(frame=f,receipt=r,order=h,session=s,current=o.current,
               link=o.link,installed=actual,submitted=sent,previous_callback=prev,
               now=monotonic_ns())
        pay.attest(o,before,f,h,sent,cert)
        if f.i:
            s.receive(actual)
        pay.consume_remote(o,f,h)
        note=dict(i=f.i,submitted=sent,received=f.received_mono_ns,callback=self.cb,
                  receipt=cert,prior_record=self.saved,action=ident.motion(f.effective),
                  measured_pose=f.entity_pose,root=(*f.end_pose,f.gear),stream=f.stream_sha256,
                  current_payment=actual["payment"],terminal=f.i==2)
        self.notes.append(note)
        return actual,before,cert,note

    @_guarded
    def page(self,frame,*,receipt,final):
        from research.integration.s02.i101 import payment101 as pay
        from research.navigation.s02.n95.nav95 import snapshot
        need(self.phase=="reserved" and type(final) is bool and
             frame.i==len(self.notes)==self.order["index"] and final==(frame.i==2),
             "wrong_page_or_unsettled_archive")
        self.phase="intake"
        o,s,w = self.o,self.seq,self.o.world
        actual,before,cert,note=self._receive(frame,receipt)
        self.phase="material"
        m=w.ingest(frame,parts=self.order["parts"],parent=self.order["parent"],
                   gear=frame.gear,callback=self.cb,deadline=self.deadline)
        need(o.join.i==frame.i+1 and o.join.pending is None and
             m["receipt_sha256"]==cert,"unconsumed_receipt")
        pay.map_check(o,m,before,material_token=None,now=monotonic_ns())
        book=request=None
        if not final:
            d=w.page()
            note["material_refresh"]=self.nav.refresh(snapshot(d))
            services=_services(self.nav,self.p.get("limit",8)) if m["root_stop"]["ok"] else ()
            note.update(services=services,root_stop_material=m["root_stop"]["ok"])
            if not m["root_stop"]["ok"]:
                note["stop"]="root_stop_unverified"
                raise ValueError("before_HT/root_stop_unverified")
            if not services:
                note["empty_reason"]="no_service"
            book,seal=_freeze(self.nav,services,self.p["navigation"],
                             self.p.get("search_budget",3000),owner=o)
            need(book["frozen"]["material_token"]==m["token"],"foreign_book")
            request=w.prepare(book["frozen"],enumeration_sha=book["enumeration_sha"])
            pre=w.material()
            self.charged_windows+=len(pre["full_windows"])
            need(self.charged_windows<=4096,"window_limit")
            note.update(services=services,book=seal,enumeration=book["enumeration_sha"],
                        request=request.request_id,material_windows=len(pre["full_windows"]))
        self.phase="publication"
        p=w.publish()
        pay.map_check(o,p,before,material_token=m["token"],now=monotonic_ns())
        live=o.delivered_current(frame,p,actual)
        current=o.current_i98(frame,p,actual,live)
        need(live["token"]==p["token"] and live["stream"]==p["stream"] and
             live["receipt_sha256"]==cert and
             p["published_mono_ns"]<=live["delivered_mono_ns"]<=monotonic_ns()<self.deadline,
             "current_delivery")
        status=pay.check_page(s,p,current,frame,actual,cert,self.deadline)
        coverage=w.coverage()
        note.update(page=p["token"],coverage_counts={k:len(coverage[k]) for k in
                    ("seen","veto","effective","unvisited","risk") if k in coverage},
                    root_stop=current["root_stop_ok"],
                    status=s.phase,delivered=live["delivered_mono_ns"])
        self.phase="selection"
        order=stop=None
        if not final:
            if status=="offer":
                d=w.page()
                note["published_refresh"]=self.nav.refresh(snapshot(d))
                need(_signature(book)==seal,"original_book_mutated")
                proof=o.adjudicate(book,d,deadline_ns=s.end)
                terrain=w.for_i99(current)
                need(terrain["request_id"]==request.request_id and
                     terrain["token"]==p["token"] and _signature(book)==seal,
                     "wrong_terrain_or_replaced_book")
                order=self._choose(frame,p,book,proof,terrain,note)
            if order is None:
                if s.phase!="stopped":
                    s.stop(note.get("stop","no_certified_service"))
                stop=dict(status="stop",reason=s.logs[-1]["stop"])
        self.phase="retire"
        w.retire(token=p["token"])
        self.phase="archive"
        from research.integration.s02.i89.hook89 import project
        from research.integration.s02.i89.g3checks import pin
        self.saved=pin(o.archive(frame,receipt,self.report(),deepcopy(order)))
        reply=project(dict(frame=frame.i,token=p["token"],phase="terminal" if final else "ready"),
                      self.saved,parent=p["parent"],stop=stop,envelope=order)
        self.order=order
        self.phase="await_archive"
        self._guard()
        need(monotonic_ns()<(order["before_mono_ns"] if order else self.deadline),
             "expired_archive")
        return reply

    @_guarded
    def after_archive(self,i):
        need(self.phase=="await_archive" and ident.integer(i)==len(self.notes)-1,
             "archive_order")
        result=self.o.after_archive(i)
        self.phase="closed" if self.order is None else "reserved"
        if self.order:
            need(monotonic_ns()<self.order["before_mono_ns"],"expired_after_archive")
        return result

    def report(self):
        return deepcopy(dict(plan=self.p,phase=self.phase,fault=self.fault,
                 pages=self.notes,registry=self.seq.report(),last_record=self.saved,
                 dispatched_by_integration=False))

    def _choose(self,frame,p,book,proof,terrain,note):
        from research.integration.s02.i101.menu101 import opportunity
        from research.integration.s02.i101.protocol101 import order_check
        from research.sim.s02.p56.port56 import digest as wire_digest
        o,s,w=self.o,self.seq,self.o.world
        forecast,self.seen=opportunity(frame,p,s.page,self.seen)
        rows,diag=_admit(book,proof,terrain,forecast,s.end,p["end_ns"],
                         method=self.p["navigation"],world=w)
        note.update(diagnostics=diag,forecast=forecast.summary())
        eligible=[[r["source_index"],r["count"]] for r in rows]
        o.catalog(dict(eligible=eligible,enumeration_sha=book["enumeration_sha"]),
                  book["frozen"],terrain["request_id"])
        # Capture and attest even aliases before the policy sees the first projection.
        inputs=_project(rows,s.seen,s.end-p["end_ns"],diag["enumerated"])
        links,views,requests,owners=[],[],[],{}
        for j,r in enumerate(rows):
            idx=r["source_index"]
            pk=r["packets"]
            path=tuple(inputs["words"][j]["word"])
            name=owners.setdefault(path,"w%08d"%len(owners))
            rid=r["route_id"]
            req=dict(token=p["token"],stream=p["stream"],source_index=idx,
                     route_id=rid,quote_id=o.quote_id(idx),cut_count=len(pk),owner=name,
                     terrain_id=r["uid"],kind=r["kind"],offer_ns=T*len(pk),
                     whole_ns=r["whole_ns"],request_id=terrain["request_id"],
                     full_word_sha=r["full_word_sha"],word_sha=r["word_sha"])
            checked_first=proof["rows"][idx]["first"]
            need(checked_first["stop_verified"] is True and checked_first["token"]==p["token"]
                 and checked_first["route_id"]==rid and checked_first["start_ns"]==p["end_ns"]
                 and checked_first["end_ns"]==p["end_ns"]+T,"stale_absolute_first")
            view=dict(token=p["token"],route_id=rid,packets=pk,
                      first=checked_first,goal=pk[-1]["cut"],
                      issued=False,authorized=False)
            a=o.register(deepcopy(req),deepcopy(view))
            for k in req:
                _eq(a[k],req[k],"registration_"+k)
            need(ident.name(a["registration"]) and
                 a["wire"]==ident.digest(pk[0]["parts"]) and
                 ident.literal(a["effective"])==ident.literal(pk[0]["effective"]) and
                 ident.state(a["cut"])==ident.state(pk[0]["cut"]) and
                 a["command_sha256"]==wire_digest([p["stream"],self.p["run"],frame.i+1,pk[0]["parts"]]),
                 "independent_registration")
            links.append(a)
            views.append(view)
            requests.append(req)
        need(len(set(x["registration"] for x in links))==len(links),"reused_registration")
        menu=dict(token=p["token"],stream=p["stream"],owners=list(owners.values()),
                  requests=requests,eligible=eligible,links_sha=ident.digest(links),
                  projection_sha=ident.digest(inputs))
        attested=o.attest_menu(deepcopy(menu),deepcopy(links))
        _eq(attested,menu,"menu_substitution")
        note.update(menu=menu,links=links)
        need(monotonic_ns()<self.deadline,"late_menu")
        result=offline(inputs,method=self.p["method"])
        note["legacy_check"]=legacy(rows,inputs,s.root,p["end_ns"])
        note.update(decision=result,change=transition(self.previous,inputs,result,
                        prior_paid_motion=note["action"] if frame.i else None))
        self.previous=result
        j=result["choice"]["id"]
        if j is None:
            note["stop"]=result["choice"]["reason"]
            return None
        a,v,r=links[j],views[j],rows[j]
        need(_signature(book)==note["book"] and p["token"]==s.page["token"],
             "stale_before_review")
        _review(w,book,r,terrain,p)
        now=monotonic_ns()
        need(p["published_mono_ns"]<now<min(self.deadline,s.page["expires"]),"expired")
        proposal=dict(**requests[j],**s.context,registration=a["registration"],
                      effective=a["effective"],wire=a["wire"],cut=a["cut"],
                      i=frame.i+1,start_ns=p["end_ns"],end_ns=p["end_ns"]+T,
                      root=s.root,method=self.p["method"],navigation=self.p["navigation"],
                      motion=ident.motion(a["effective"]),proposed=now,
                      offer_sha=ident.digest(menu),links_sha=menu["links_sha"])
        proposal["ticket"]=ident.digest(proposal)
        review=o.review_current(deepcopy(proposal),deepcopy(v))
        need(review["command"]==a["command_sha256"] and
             review["registration"]==a["registration"] and
             now<review["checked"]<=monotonic_ns()<min(review["expires"],self.deadline),
             "unaudited_review")
        s.intent=deepcopy(proposal)
        s.phase="review"
        bound=s.commit(review)
        order=o.reserve_checked(deepcopy(bound),deepcopy(v))
        need(order["permit_sha256"]==review["permit_sha256"], "permit_changed")
        out=order_check(self.p,s,order,entry=dict(view=v),
                        deadline=min(self.deadline,bound["expires"]),now=monotonic_ns())
        note.update(chosen=j,proposal=proposal,review=review,next_order=out)
        return out


def _services(nav,limit):
    need(limit==8,"fixed_probe_scope")
    return tuple((f"s{j}",xy) for j,xy in enumerate(nav.probes(limit=limit)))


def _route_events(forecast,packets):
    return forecast.events(packets)


def _review(world,book,r,terrain,p):
    """Both the original word and the count are required. Do not review its alias."""
    row=book["rows"][r["source_index"]]
    need(row["route_id"]==r["route_id"] and
         tuple(row["trace"]["packets"][:r["count"]])==tuple(r["packets"]) and
         world.page().token==p["token"]==terrain["token"],"wrong_selected_occurrence")
    check=world.check_trace(r["uid"],row["trace"],r["count"])
    need(check["whole"]["after"]=="allow","selected_trace_revoked")
    _trace(p["root"],r["packets"])


def _occurrences(book):
    """Check every original route and all stoppable packet indices before reduction."""
    f=book["frozen"]
    lookup={}
    rows=book["rows"]
    for idx,row in enumerate(rows):
        pk=_packets(row)
        if pk:
            need(row["trace"]["paid_ns"]==len(pk)*T and
                 row["trace"]["token"]==f["material_token"],"mixed_material_trace")
            _trace(f["root"],pk)
            for count in range(1,len(pk)+1):
                lookup[idx,count]=("full" if count==len(pk) else
                                   "packet_stop" if count==1 else "prefix_stop")
    out=[]
    ids=set()
    for item,dep,binding in zip(book["index"],f["routes"],f["identities"],strict=True):
        idx,count=ident.integer(item["source_index"]),ident.integer(item["packet_count"])
        uid=ident.name(item["uid"])
        need(uid==dep[0]==binding[0] and uid not in ids and
             lookup.pop((idx,count),None)==item["kind"], "missing_duplicate_or_foreign_cut")
        ids.add(uid)
        row=rows[idx]
        need(item["route_id"]==row["route_id"] and
             item["service_id"]==row["service_id"],"cross_source")
        out.append((item,row))
    need(not lookup,"lost_independent_stop")
    return out


def _options(book, verdicts, forecast, deadline, now):
    """Intersection only. No fabricated quote or sensor return. Keep nonwinning rows."""
    need(0<=ident.integer(now)<=ident.integer(deadline) and (deadline-now)%T==0,"clock")
    offered,ledger=[],[]
    for (item,row),v in zip(_occurrences(book),verdicts,strict=True):
        uid=item["uid"]
        idx=item["source_index"]
        count=item["packet_count"]
        need(v["uid"]==uid and v["gate"] in ("allow","reject","unknown")
             and type(v["kept"]) is bool,"unrecognized_gate")
        pk=_packets(row)
        expired=count*T>deadline-now
        wsha=ident.digest([ident.literal(p["effective"]) for p in pk])
        part=pk[:count]
        sig=ident.digest([ident.literal(p["effective"]) for p in part])
        entry=dict(source_index=idx,uid=uid,kind=item["kind"],count=count,
                   route_id=row["route_id"],service_id=item["service_id"],
                   whole_ns=T*len(pk),nominal_ns=row["trace"]["cost_ns"],offer_ns=count*T,
                   expired=expired,gate=v["gate"],kept=v["kept"],full_word_sha=wsha,
                   word_sha=sig,reason=v["reason"])
        ledger.append(entry)
        if not expired and v["kept"] and v["gate"]=="allow":
            events=_route_events(forecast,part)
            offered.append(dict(entry,packets=part,events=events))
    first={e["source_index"] for e in offered if e["count"]==1}
    need(all(e["source_index"] in first for e in offered),"unproven_first_stop")
    return offered,dict(sources=len(book["rows"]),source_status=[
        dict(index=j,status=r["status"],route_id=r.get("route_id"),
             service_id=r.get("service_id"),reason=r.get("reason"),
             packets=len(_packets(r))) for j,r in enumerate(book["rows"])],
        occurrences=len(ledger),eligible=len(offered),ledger=ledger,
        expired=sum(e["expired"] for e in ledger),
        independent_first=sum(e["count"]==1 for e in offered),
        full=sum(e["kind"]=="full" for e in offered),
        enumerated=book["complete"],all_global_ties=False,
        settled=not any(v["gate"]=="unknown" and not v["expired"] for v in ledger))


def compare_history(a,b):
    """Trusted caller supplies preverified, separately paid observations only.
    Evidence here is public-content identity, NOT opaque arm-specific hashes.
    """
    need(a["run"]!=b["run"] and a["arm"]!=b["arm"] and
         a["contract"]==b["contract"] and a["scene"]==b["scene"],"not_a_pair")
    compared=[]
    for j,(x,y) in enumerate(zip(a["steps"],b["steps"])):
        need(x["i"]==y["i"]==j and ident.name(x["payment"])!=ident.name(y["payment"]),
             "shared_payment_or_gap")
        common=("contract_input","root","clock","public_page","public_history","services")
        if any(ident.digest(x[k])!=ident.digest(y[k]) for k in common):
            return dict(reason="unpaired_information",prefix=compared)
        if a["navigation"]==b["navigation"]:
            need(x["library"]==y["library"],"different_same_navigation_menu")
        sx,sy=set(x["ties"]),set(y["ties"])
        same=bool(x["head"] and y["head"] and x["head"]==y["head"])
        known=x["settled"] and y["settled"] and x["enumerated"] and y["enumerated"]
        row=dict(i=j,physical_equal=same,literal_equal=x["wire"]==y["wire"],
                 overlap=sorted(sx&sy),intent_equal=x["plan"]==y["plan"],
                 must_change_within_menu=not (sx&sy) if known and sx and sy else None)
        compared.append(row)
        if not same or not row["literal_equal"]:
            return dict(reason="first_split_or_stop",prefix=compared)
    return dict(reason="end_of_common_evidence",prefix=compared)


def summary_step(*, i, public_input, root, current_ns, page_content, history_content,
                 services, payment, request, decision, occurrences, settled):
    """Trusted-side-only projection. Requires verified homologous public-content hashes."""
    from research.integration.s02.i89.g3checks import pin
    a=decision["choice"]
    j=a["id"]
    need(len(request["words"])==len(occurrences) and type(settled) is bool,"projection")
    need((j is None and not a["plan"]) or (type(j) is int and j in a["ties"] and
         request["words"][j]["word"]==a["plan"]),"intent")
    wires=[ident.digest([ident.literal(p["parts"]) for p in e["packets"]])
           for e in occurrences]
    return dict(i=ident.integer(i),contract_input=pin(public_input),root=ident.state(root),
                clock=ident.integer(current_ns),public_page=pin(page_content),
                public_history=pin(history_content),services=ident.digest(services),
                library=ident.digest([request,wires]),payment=ident.name(payment),
                settled=settled,enumerated=request["complete"],plan=a["plan"],
                ties=sorted({request["words"][k]["word"][0] for k in a["ties"]}),
                head=a["plan"][0] if a["plan"] else None,
                wire=ident.digest(occurrences[j]["packets"][0]["parts"]) if j is not None else None)


def legacy(rows,request,root,now):
    """Full-library crosscheck with the unchanged E79, never a fallback authorization."""
    from research.strategy.s02.e79.policy import choose
    baseline,_,_=_ordinary(request)
    need(request["complete"] and len(rows)==len(request["words"]),"legacy_domain")
    candidates=[]
    for j,(r,word) in enumerate(zip(rows,request["words"],strict=True)):
        pk=r["packets"]
        need([ident.motion(p["effective"]) for p in pk]==word["word"],"legacy_control")
        candidates.append(dict(id="c%09d"%j,goal=ident.state(pk[-1]["cut"]),
             version="current",ok=True,cost_ns=word["cost_ns"],
             events=[[t,"k%d"%k] for t,k in word["events"]],tails=[]))
    q=dict(schema="S02-choice-2",version="current",pose=ident.state(root),
           now_ns=now,budget_ns=now+request["budget_ns"],last=None,
           seen=["k%d"%k for k in request["seen"]],candidates=candidates)
    results={}
    for method in ("v1","rate","cumulative"):
        a=choose(q,method)
        ref=baseline["B4" if method=="v1" else method]
        need(a["ties"]==["c%09d"%j for j in ref["ties"]] and
             a["id"]==(None if ref["id"] is None else "c%09d"%ref["id"]) and
             a["score"]==ref["score"],"E79_full_word_drift")
        results[method]=a
    return results


def _admit(book,proof,terrain,forecast,deadline,now,*,method,world=None):
    """one arm only. Offline has no terrain authority and cannot enter P69."""
    from research.navigation.s02.n95 import book95
    book95.checked(book)
    need(proof["enumeration_sha"]==book["enumeration_sha"] and
         proof["complete"] is True and proof["issued"] is proof["authorized"] is False
         and proof["token"]!=book["frozen"]["material_token"] and
         book["scope"]["now_ns"]==now and
         tuple(proof["methods"])==("v1" if method=="single" else method,),
         "foreign_scope")
    chosen=book95.by_method(proof,method,base="v1")
    accepted={z["uid"] for z in chosen["occurrences"]}
    need((terrain is None)==(world is None),"missing_terrain_supplier")
    if world is not None:
        need(terrain["token"]==proof["token"]==world.page().token and
             terrain["authorized"] is terrain["issued"] is False and
             ident.state(terrain["root"])==ident.state(book["scope"]["root"]),
             "terrain_source")
        evidence=terrain["routes"]
    else:
        evidence=(None,)*len(book["index"])
    verdicts=[]
    for (idx,row),v,cert in zip(_occurrences(book),proof["index"],evidence,strict=True):
        _eq(idx,{k:v[k] for k in idx},"changed_occurrence")
        uid=idx["uid"]
        j,n=idx["source_index"],idx["packet_count"]
        updated=proof["rows"][j]
        need(updated["route_id"]==row["route_id"] and updated["token"]==proof["token"]
             and _packets(row)==_packets(updated) and v["offer_ns"]==n*T
             and ident.state(v["cut"])==ident.state(_packets(updated)[n-1]["cut"])
             and v["due"] is (now+n*T<=deadline),"cut_or_clock")
        gate={"verified":"allow","unknown":"unknown","rejected":"reject"}[v["qualification"]]
        need(v["eligible"] is (v["due"] and gate=="allow"),"eligibility_drift")
        if world is not None:
            need(cert["route_id"]==uid and cert["terrain"]==gate,
                 "navigation_terrain_disagreement/"+uid)
            # P69.adjudicate calls T82.match for all occurrences. _review
            # independently checks the selected prefix before reservation.
        verdicts.append(dict(uid=uid,gate=gate,kept=uid in accepted,
            reason=(v["qualification"] if not v["eligible"] else
                    "kept" if uid in accepted else "single_reduction")))
    rows,diag=_options(book,verdicts,forecast,deadline,now)
    need([r["uid"] for r in rows]==[a["uid"] for a in chosen["occurrences"]],
         "lost_stops_or_added_word")
    diag.update(terrain_source="T82" if world is not None else "none_offline",
                search=book["ledger"],method=method,minimum=chosen["first_min"],
                ties=chosen["ties"],all_global_ties=False)
    return rows,diag


def long_offer(book,published,*,method,deadline_ns,now_ns,forecast,seen=()):
    """Offline pricing at an independent BSL horizon. Never mutate a BS1 report.

    published is the complete N95 adjudication, not a raw map. The original
    due flags apply only in their own horizon. Recompute affordability and the
    single-source reduction, not the already established geometric evidence.
    No observation, authorization, wall clock or arrival is manufactured.
    """
    from research.navigation.s02.n95 import book95
    book95.checked(book)
    need(ident.integer(now_ns)==book["scope"]["now_ns"] and now_ns%T==0 and
         now_ns<=ident.integer(deadline_ns)<=2400*T and deadline_ns%T==0 and
         published["token"]==forecast.source and
         published["enumeration_sha"]==book["enumeration_sha"],"time_or_publication")
    inverse=[]
    for v in published["index"]:
        due=now_ns+v["packet_count"]*T<=deadline_ns
        inverse.append(dict(v,due=due,eligible=due and v["qualification"]=="verified"))
    priced=dict(published,index=tuple(inverse))
    rows,diag=_admit(book,priced,None,forecast,deadline_ns,now_ns,method=method)
    q=_project(rows,seen,deadline_ns-now_ns,diag["enumerated"])
    return dict(request=q,rows=rows,diagnostic=diag,analysis_only=True,
                issued=False,authorized=False,publication=published["token"])


def long_clock(i,count=0):
    """No modulo reset, no automatic return extension."""
    from research.navigation.s02.n95.long95 import clock
    c=clock(i,count)
    need(c==dict(now_ns=(i+1)*T,decision=i<2399,remaining_ns=(2399-i)*T,
                 due=0<count<=2399-i),"N95L_clock")
    return c


def rolling_offer(nav, publication, *, forecast, seen):
    """Strict bridge from a new BSL Rolling.publish; never a BS1 repricing."""
    from research.navigation.s02.n95 import long95,book95
    need(type(nav) is long95.Rolling and nav.phase=="next","long_issuer")
    d,b,a=nav.d,nav.book,publication
    clk=long_clock(d.i)
    mode=nav.r["navigation"]
    need(clk["decision"] and b["scope"]["schema"]=="N95L/1" and
         b["scope"]["method"]==mode and b["scope"]["binding"]==nav.binding and
         nav._signature==_signature(b) and nav.previous["token"]==a["token"]==d.token
         and forecast.source==d.token and nav.previous["offers"]==a["offers"]
         and b["complete"] is a["complete"] is True and a["methods"]==(mode,)
         and a["registered"] is a["authorized"] is a["issued"] is False
         and nav.auth("current",d,nav.binding) is True,"BSL_mixed_delivery")
    pick=book95.by_method(a,mode,base=mode)
    keep={x["uid"] for x in pick["occurrences"]}
    need(pick["occurrences"]==a["selected"] and keep==set(a["offers"]),
         "wrong_long_method_or_omission")
    marks=[]
    for raw,checked in zip(b["rows"],a["rows"],strict=True):
        need(all(checked[k]==v for k,v in raw.items() if k!="status"),"different_BSL_word")
    for item,v in zip(b["index"],a["index"],strict=True):
        n,j=item["packet_count"],item["source_index"]
        due=long_clock(d.i,n)["due"]
        uid=item["uid"]
        need(all(v[k]==x for k,x in item.items()) and v["due"] is due and
             v["offer_ns"]==n*T and v["eligible"] is (due and v["qualification"]=="verified"),
             "long_cut")
        if uid in keep:
            p=_packets(b["rows"][j])[0]
            offer=a["offers"][uid]
            need(offer["parts"]==p["parts"] and offer["effective"]==p["effective"] and
                 offer["command_sha"]==long95.wire.digest(("BSL/1",nav.r["registration_sha"],
                 d.ref["stream"],d.run_id,d.arm,d.i+1,uid,p["parts"])),"long_command")
        marks.append(dict(uid=uid,kept=uid in keep,
              gate={"verified":"allow","unknown":"unknown","rejected":"reject"}[v["qualification"]],
              reason=v["qualification"] if not v["eligible"] else
                     "kept" if uid in keep else "single_reduction"))
    rows,diag=_options(b,marks,forecast,long95.END,d.end_ns)
    need([r["uid"] for r in rows]==[x["uid"] for x in a["selected"]] and
         nav.auth("current",d,nav.binding) is True,"long_selection_order")
    diag.update(method=mode,minimum=pick["first_min"],ties=pick["ties"],
                search=b["ledger"],enumeration=b["enumeration_sha"])
    return dict(request=_project(rows,seen,clk["remaining_ns"],True),rows=rows,diagnostic=diag,
                publication=d.token,analysis_only=True,issued=False,authorized=False,
                provenance="N95L/1",registration=nav.r["registration_sha"],run=d.run_id,
                arm=d.arm,scene=d.scene,stream=d.ref["stream"],i=d.i,root=d.root,
                commands={k:e["command_sha"] for k,e in a["offers"].items()})



class LongWindow:
    """Separate BSL pre-decision reducer. No live mount or start authority.

    Receipts are independently checked by a future host. A non-initial page
    cannot be offered until its same-branch predecessor and paid wire match.
    No opaque tokens, maps, future facts or payment data go to policy.
    """
    def __init__(self,*,run,arm,scene,navigation,method):
        need(ident.name(run).startswith("BSL_") and scene in ("indoor","tunnel") and
             navigation in NAV and method in STRATEGIES,"long_profile")
        self.run,self.arm,self.scene=run,ident.name(arm),scene
        self.nav,self.method=navigation,method
        self.history=[]
        self.pending=self.last=self.prev=None
        self.tokens,self.payments,self.streams=set(),set(),set()
        self.registration=None
        self.seen,self.veto=set(),set()
        self.state="intake"

    def _intake(self,p):
        need(self.state=="intake" and p["run"]==self.run and p["arm"]==self.arm and
             p["scene"]==self.scene and p["i"]==len(self.history),"long_branch")
        j=ident.integer(p["i"])
        from research.integration.s02.i89.g3checks import pin
        from research.sim.s02.p56.port56 import wire_parts
        if not j:
            self.registration=pin(p["registration"])
        need(p["registration"]==self.registration and
             ident.literal(wire_parts(p["parts"]))==ident.literal(p["effective"]) and
             ident.state(ident.trace(p["start"],p["effective"])["end"])==ident.state(p["root"])
             and p["start_ns"]==j*T and p["end_ns"]==long_clock(j)["now_ns"] and
             ident.name(p["stream"]) not in self.streams and
             ident.name(p["token"]) not in self.tokens and
             ident.name(p["payment"]) not in self.payments,"long_duplicate_or_time")
        need(0<p["submitted"]<=p["callback"]<=p["received"]<=p["delivered"] and
             p["delivered"]<min(p["expires"],p["callback"]+LIMIT),"long_clock")
        seen,veto=set(p["seen"]),set(p["veto"])
        need(self.seen<=seen and self.veto<=veto,"long_rollback")
        if j:
            h=self.pending
            need(h is not None and p["parent"]==h["token"] and
                 p["command_sha"]==h["command_sha"] and p["uid"]==h["occurrence"] and
                 p["previous_stream"]==h["stream"] and h["cut_id"]==p["cut_id"] and
                 h["decision"]<=p["reviewed"]<=p["reserved"]<=p["submitted"]<h["expires"]
                 and ident.state(h["cut"])==ident.state(p["root"]) and
                 ident.state(h["start"])==ident.state(p["start"]) and
                 ident.literal(h["effective"])==ident.literal(p["effective"]) and
                 ident.literal(h["parts"])==ident.literal(p["parts"]),"long_receipt_mismatch")
        else:
            need(p["root"][3]==0 and p["parent"] is p["previous_stream"] is None and
                 ident.state(p["root"])==ident.state(p["start"]) and
                 ident.literal(p["effective"])==ident.literal(((T,0.,0.),)),"missing_first_scan")
        self.tokens.add(p["token"])
        self.payments.add(p["payment"])
        self.streams.add(p["stream"])
        new=(seen-veto)-(self.seen-self.veto)
        revoked=(self.seen-self.veto)&veto
        self.history.append(dict(i=j,payment=p["payment"],token=p["token"],stream=p["stream"],
              delivered=p["delivered"],new_direct=len(seen-self.seen),
              new_effective=len(new),revoked=len(revoked),paid_action=ident.motion(p["effective"]),
              physical=ident.trace(p["start"],p["effective"]),root=p["root"]))
        self.seen,self.veto,self.pending=seen,veto,None

    def reduce(self,page,*,packet=None):
        """Only derived analysis. Caller may not convert this into an issue."""
        try:
            self._intake(page)
            self.state="stopped"
            entry=self.history[-1]
            j=entry["i"]
            if j==2399 or page["root_stop_ok"] is not True:
                need(packet is None,"terminal_or_unsupported_offer")
                entry["stop"]="root_stop_unverified" if not page["root_stop_ok"] else "end_exploration"
                return deepcopy(entry)
            need(packet is not None and packet.get("provenance")=="N95L/1" and
                 packet["publication"]==page["token"] and
                 all(page[k]==packet[k] for k in ("registration","run","scene","arm","stream","i"))
                 and ident.state(packet["root"])==ident.state(page["root"]) and
                 packet["diagnostic"]["method"]==self.nav and
                 packet["request"]["budget_ns"]==(2399-j)*T,"long_interface")
            rows=packet["rows"]
            for row in rows:
                _trace(page["root"],row["packets"])
                need(not self.veto.intersection(k for _,k in row["events"]),"veto_prediction")
            q=_project(rows,self.seen,(2399-j)*T,packet["diagnostic"]["enumerated"])
            _eq(q,packet["request"],"request_not_bound")
            result=offline(q,method=self.method)
            change=transition(self.prev,q,result,
                     prior_paid_motion=entry["paid_action"] if j else None)
            self.prev=result
            entry.update(assessment=result,transition=change)
            winner=result["choice"]["id"]
            if winner is None:
                entry["stop"]=result["choice"]["reason"]
            else:
                row=rows[winner]
                self.state="proposal"
                self.last=dict(token=page["token"],stream=page["stream"],
                   occurrence=row["uid"],command_sha=packet["commands"][row["uid"]],
                   decision=monotonic_ns(),
                   expires=min(page["expires"],page["callback"]+LIMIT),
                   **{k:row["packets"][0][k] for k in ("parts","effective","start","cut")})
                need(page["delivered"]<=self.last["decision"]<self.last["expires"],"late_proposal")
                entry["proposal"]=deepcopy(self.last)
            return deepcopy(entry)
        except BaseException:
            self.state="fault"
            raise

    def bind_reservation(self, *, occurrence, token, cut_id):
        # A lookup hint, not a signed cut. Requires an independently trusted host.
        need(self.state=="proposal","no_pending_intent")
        self.state="fault"
        need(occurrence==self.last["occurrence"] and token==self.last["token"] and
             monotonic_ns()<self.last["expires"],"stale_cut")
        self.pending=dict(self.last,cut_id=ident.name(cut_id))
        self.state="intake"


def _field_crosscheck(material,current,book,review):
    """Use actual T82 occurrence algebra on the signed N95 offline fixture only.
    No request, signature, HT inference, or paid status is created here.
    """
    from research.navigation.s02.n95.unit95 import Fixture
    from research.terrain.s02.t82.ledger82 import occurrence
    need(type(material) is type(current) is Fixture and
         material.analysis_only and current.analysis_only and
         material.phase=="material" and current.phase=="published" and
         current.owner is material.owner and current.token==review["token"] and
         material.token==book["scope"]["material_token"], "offline_only")
    def tags(d):
        f=book["frozen"]
        gates={}
        for key in f["keys"]:
            tag,value=d.read(key)
            old=key in material.risk
            low=value is not None and value<key[3]/100
            # Counterfactual for the unchanged support of the bounded Fixture.
            other=tag
            if low:
                from research.navigation.s02.n84.access import centre
                need(d.source(key[:2])==d.source(centre(key))=="direct","masked_fixture")
                other="input_pass"
            gates[key]=dict(status=tag,history_low=old,evaluated=value is not None,
                            current_low=low,base_without_lows=other)
        return dict(request_id=("offline-only",book["enumeration_sha"]),
                    gates=gates,spots={q:d.source(q) for q in f["cells"]})
    pre,post=tags(material),tags(current)
    audit=[]
    for (uid,level,body,keys),v in zip(book["frozen"]["routes"],review["index"],strict=True):
        r=occurrence(pre,post,level,body,keys)
        need(uid==v["uid"] and r["after"]=={"verified":"allow","unknown":"unknown",
             "rejected":"reject"}[v["qualification"]],"T82_vs_N95")
        audit.append(dict(uid=uid,before=r["before"],after=r["after"],
                          decisive=r["decisive"],unlocked=r["unlocked"]))
    return audit


class _Boundary:
    """Unit-only I87 geometric proxy. No known-free assignment from startup prior."""
    def __init__(self,d):
        from research.integration.s02.i87.frontier87 import Frontier
        self.source=d.token
        unknown={(i+u,j+v) for i,j in d.direct for u,v in ((1,0),(-1,0),(0,1),(0,-1))}
        unknown-=d.direct|d.latched
        self.detector=Frontier(direct=d.direct,unknown=unknown,veto=d.latched,
                               seen=d.direct,centre00=(0.,0.))
    def events(self,packets):
        return self.detector.events([dict(end=q["cut"]) for q in packets])


def mechanism(*, use_e91=True, checkpoint=None):
    """Only a frozen public N95 development fixture. Does not make a live page."""
    from research.navigation.s02.n95 import book95,unit95
    from collections import Counter
    nav=unit95.Harness(level="paid")
    if checkpoint: checkpoint()
    d=unit95.Fixture(phase="material")
    upd=nav.refresh(d)
    services=(("s0",(20,0)),("s1",(21,0)))
    book=book95._collect(nav,services,("v1",),3000)
    result=dict(services=services,budget=3000,enumeration=book["enumeration_sha"],
                sources=len(book["rows"]),occurrences=len(book["index"]),
                ledger=book["ledger"],material_edges=upd["active_edges"],
                native=False,HT=False,physical_measurements=0,conditions=[],
                complete=book["complete"])
    if not book["complete"] or not book["index"]:
        return dict(result,stop="incomplete_or_empty")
    seal=book["enumeration_sha"]
    result["frozen_sources"]=[dict(index=j,service=r["service_id"],route_id=r["route_id"],
            paid=r["paid_ns"],price=r["cost_ns"],head=ident.motion(_packets(r)[0]["effective"])
            if _packets(r) else None) for j,r in enumerate(book["rows"])]
    if checkpoint: checkpoint()
    items=_occurrences(book)
    trace=next(r["trace"] for x,r in items if x["kind"]=="full" and
               any(p["ds_m"] for p in r["trace"]["primitives"]))
    keys=tuple(dict.fromkeys(k[:3] for k in trace["demand"]["keys"]))
    need(keys,"missing_direction_dependency")
    for name,kw in (("base",{}),("missing",dict(unpaid=(keys[0][:2],))),
                    ("middle",dict(changes=((keys[len(keys)//2],0.),))),
                    ("last",dict(changes=((keys[-1],0.),)))):
        pub=unit95.Fixture(material=d,**kw)
        proof=book95._adjudicate(book,pub,3*T)
        cross=_field_crosscheck(d,pub,book,proof)
        need(book95.checked(book)["enumeration_sha"]==seal,"book_changed_after_scores")
        if checkpoint: checkpoint()
        fore=_Boundary(pub)
        group=dict(condition=name,logic=kw,token=pub.token,
                   independent_checks=len(cross),gates=dict(Counter(r["after"] for r in cross)),
                   decisive=sum(r["decisive"] for r in cross),reports=[],
                   checked_ids=ident.digest([r["uid"] for r in cross]))
        group["source_gate"]=[r["status"] for r in proof["rows"]]
        group["occurrence_gate"]=[(v["source_index"],v["packet_count"],v["qualification"])
                                  for v in proof["index"]]
        for method in ("single","v1"):
            for horizon in (3*T,2400*T):
                if checkpoint: checkpoint()
                packet=long_offer(book,proof,method=method,deadline_ns=horizon,
                                  now_ns=d.end_ns,forecast=fore)
                rows,q,diag=packet["rows"],packet["request"],packet["diagnostic"]
                if horizon==3*T:
                    need([r["uid"] for r in rows]==[r["uid"] for r in
                         book95.by_method(proof,method)["occurrences"]],"short_horizon_disagrees")
                old=legacy(rows,q,d.root,d.end_ns)
                ordinary,features,aliases=_ordinary(q)
                calls={}
                if use_e91:
                    for m in STRATEGIES:
                        calls[m]=offline(q,method=m)["choice"]
                choose=ordinary["B4"]
                physical=sorted({s["word"][0] for s in q["words"]})
                known_full=[r["source_index"] for r in rows if r["kind"]=="full"]
                allow_full=[j for j,r in enumerate(proof["rows"]) if r["status"]=="verified"]
                flag=("no_motion" if not rows else "only_stops" if not known_full else
                      "frozen_alternative" if 0 not in known_full else "original_available")
                by_service=[]
                for sid,xy in services:
                    src=[r for r in result["frozen_sources"] if r["service"]==sid]
                    primary=min(src,key=lambda x:(x["paid"],x["price"],x["index"]))
                    ix=[x["index"] for x in src]
                    live=[i for i in ix if i in allow_full]
                    payable=[i for i in live if i in known_full]
                    first=[r["source_index"] for r in rows if r["service_id"]==sid and r["count"]==1]
                    best=min(live,key=lambda j:(book["rows"][j]["paid_ns"],
                             book["rows"][j]["cost_ns"],j),default=None)
                    by_service.append(dict(service=sid,primary=primary["index"],after=best,
                          no_verified_backup=not live,remaining_unknown=any(
                          proof["rows"][i]["status"]=="unknown" for i in ix),
                          changed_lowest=best is not None and best!=primary["index"],
                          first=first,full=payable,only_stops=bool(first) and not payable,
                          only_first=bool(first) and not any(r["count"]>1 and
                              r["service_id"]==sid for r in rows)))
                if checkpoint: checkpoint()
                group["reports"].append(dict(method=method,end_ns=horizon,
                    service_detail=by_service,request=q,request_sha=ident.digest(q),
                    classification=flag,allowed_full_sources=allow_full,
                    admitted_full_sources=known_full,eligible=len(rows),
                    head_count=len(physical),first=diag["independent_first"],expired=diag["expired"],
                    full=diag["full"],settled=diag["settled"],legacy=old,
                    source_indices=[(r["source_index"],r["count"]) for r in rows],
                    aliases=aliases,firsts=features,ordinary=ordinary,selected=calls,
                    b4_intent=None if choose["id"] is None else
                        [rows[choose["id"]][k] for k in ("source_index","count")],
                    same_B4_rate=bool(set(choose["heads"])&set(ordinary["rate"]["heads"]))))
        result["conditions"].append(group)
    return result


def _pure_unit():
    """Q83 only. Algebra/representation checks; no fabricated receipt or score gate."""
    def word(seq,*events):
        return dict(word=list(seq),cost_ns=T*len(seq),events=[[n*T,k] for n,k in events])
    a=word("ALL",(1,0),(2,1))
    b=word("BRR",(3,2),(3,3),(3,4))
    q=dict(budget_ns=3*T,seen=[],complete=True,
           words=[word("A",(1,0)),word("B"),a,b,deepcopy(a),word("ALR",(1,0),(2,1))])
    base,metrics,aliases=_ordinary(q)
    need(base["B4"]["ties"]==[2,4,5] and base["cumulative"]["ties"]==[3] and
         base["rate"]["ties"]==[0,3],"all_ties")
    need(aliases==[[0],[1],[2,4],[3],[5]] and base["B4"]["heads"]==["A"],"alias")
    late=_ordinary(dict(q,budget_ns=9*T))[0]
    need(late["B4"]["heads"]==["B"] and late["B4"]["score"]==[18*T,1],"long")
    short,shortmetrics,_=_ordinary(dict(q,budget_ns=T))
    need(short["B4"]["score"]==[0,1] and short["B4"]["id"]==0 and
         shortmetrics[2]["expired"] and _ordinary(dict(q,budget_ns=0))[0]["B4"]["id"] is None,
         "deadline")
    need(_ordinary(dict(q,complete=False))[0]["B4"]["id"] is None and
         _ordinary(dict(q,seen=list(range(5))))[0]["B4"]["id"] is None,"no_service")
    x=((T,.0625,0.),)
    y=((T//2,.03125,0.),(T,.03125,0.))
    need(ident.motion(x)==ident.motion(y) and ident.literal(x)!=ident.literal(y) and
         ident.motion(x)!=ident.motion(((T//2,.03125,0.),(T,0.,0.))),"speed_identity")
    prev=dict(choice=base["B4"])
    after=dict(q,words=[word("LL",(2,1)),word("RR",(1,3))])
    ch=transition(prev,after,dict(choice=_ordinary(after)[0]["B4"]),prior_paid_motion="A")
    need(ch["forced"] and ch["reason"]=="preference_changed","reroute")
    tests=(
        lambda:_ordinary(dict(q,oracle={})),
        lambda:_ordinary(dict(q,seen=[True])),
        lambda:_ordinary(dict(q,words=[a,word("AZ",(1,1))])),
        lambda:_ordinary(dict(q,words=[dict(a,cost_ns=T)])),
        lambda:transition(prev,after,dict(choice=base["B4"]),prior_paid_motion="B"),
        lambda:open_native(plan={"run":"c73g3_a01"},owner=None),
        lambda:open_native(plan={"run":"BSL_new"},owner=None))
    fail=[]
    for f in tests:
        try: f()
        except ValueError as e: fail.append(str(e))
        else: raise AssertionError("negative escaped")
    need(len(matrix())==32 and sum(a["primary"] for a in matrix())==8,"matrix")
    return dict(groups=7,rejections=fail,short_area=base["B4"],short_count=base["cumulative"],
                short_rate=base["rate"],long_area=late["B4"],change=ch,
                measured_observations=0,native_runs=0)


def _packet_readback():
    """Research-only. Read our own sealed anonymous projection, never rerun navigation."""
    from pathlib import Path
    from research.scheduler.s02.q83.audit83 import audit
    folder=Path(__file__).parent
    raw=(folder/"02.out").read_bytes()
    need(sha256(raw).hexdigest()=="e1d908e74790c71ead95277a68096d7d94be976f3a78a8b29f4e5ec571facf79",
         "not_frozen_02")
    msg=(folder/"02.err").read_text().splitlines()
    need(len(msg)==1 and msg[0].startswith("Q83 "),"not_one_receipt")
    meter=audit(json.loads(msg[0][4:]),exitcode=int((folder/"02.exit").read_text()),
          job="I102.02",source="948d48f740558ae6fe42580dafbc2f0258e928205b3fbdec73c5bd0fbbce151f",
          core=1,wall=1200)
    return json.loads(raw),meter


def _relation(x,y):
    a,b=set(x),set(y)
    if not a or not b:return "empty"
    return "shared" if a&b else "disjoint"


def _readback(data,check):
    from collections import Counter
    lib=data["frozen_sources"]
    result={"rows":[],"services":[],"by_gate":[]}
    need(data["complete"] and len(lib)==14 and data["occurrences"]==406 and
         [g["condition"] for g in data["conditions"]]==["base","missing","middle","last"],
         "denominator")
    current={}
    for g in data["conditions"]:
        check()
        state=g["condition"]
        gates={(j,n):s for j,n,s in g["occurrence_gate"]}
        need(len(gates)==g["independent_checks"]==406,"coverage")
        result["by_gate"].append([state,g["logic"],g["gates"],g["decisive"]])
        for sid,_ in data["services"]:
            choices=[v for v in lib if v["service"]==sid]
            rows=sorted(choices,key=lambda r:(r["paid"],r["price"],r["index"]))
            pick=rows[0]
            def ok(r,n):return gates[r["index"],n]=="verified"
            good=[r for r in rows if ok(r,r["paid"]//T)]
            unknown=[r["index"] for r in rows if g["source_gate"][r["index"]]=="unknown"]
            v=good[0] if good else None
            maxes=[max((n for n in range(1,r["paid"]//T+1) if ok(r,n)),default=0)
                   for r in rows]
            label=("kept" if v==pick else "changed" if v else "unknown" if unknown else "loss")
            result["services"].append(dict(group=state,service=sid,nominal=pick["index"],
              status=label,observed_alternative=v["index"] if v else None,
              original_paid_ns=pick["paid"],new_paid_ns=v["paid"] if v else None,
              same_first=pick["head"]==v["head"] if v else None,
              eligible_full=[r["index"] for r in good],unknown_full=unknown,
              max_verified_prefix=max(maxes),original_max=maxes[0]))
        for r in g["reports"]:
            method,h=r["method"],r["end_ns"]
            key=(state,method,h)
            need(key not in current and method in ("single","v1") and h in (3*T,2400*T),
                 "duplicate_scope")
            current[key]=r
            q=r["request"]
            need(ident.digest(q)==r["request_sha"] and q["budget_ns"]==h-T,"readback")
            ids=r["source_indices"]
            need(len(q["words"])==r["eligible"]==len(ids) and all(
                gates[j,n]=="verified" and n*T<=h-T and
                q["words"][i]["word"][0]==lib[j]["head"] for i,(j,n) in enumerate(ids)),
                "not_in_prebook")
            if method=="v1":
                need({tuple(z) for z in ids}=={k for k,v in gates.items()
                     if v=="verified" and k[1]*T<=h-T},"missing_original_cut")
                cheap=current[state,"single",h]
                need(all(z in ids for z in cheap["source_indices"]),"mixed_comparator")
            stats={}
            for m in ("B4","rate","cumulative"):
                a=r["ordinary"][m]; ix=a["id"]
                before=current["base",method,h]["ordinary"][m]
                one=current[state,"single",h]["ordinary"][m]
                stats[m]=[None if ix is None else ids[ix],len(a["ties"]),len(a["heads"]),
                  _relation(before["heads"],a["heads"]),_relation(one["heads"],a["heads"]),
                  None if ix is None else r["firsts"][ix]["new_count"]]
            result["rows"].append([state,method,h//T,r["eligible"],r["first"],r["full"],
                r["head_count"],r["settled"],stats,r["same_B4_rate"]])
    need(len(current)==16,"lost_condition")
    result["lowest_outcomes"]=dict(Counter(x["status"] for x in result["services"]))
    return result


def _bs_clock_check():
    # Pure calendar. No new receipt, frame, map or admission.
    cases=[(0,1),(1,1),(2,1),(2398,1),(2398,2),(2399,1)]
    xs=[long_clock(*args) for args in cases]
    need([x["due"] for x in xs]==[True,True,True,True,False,False]
          and not xs[-1]["decision"],"bad_long_boundary")
    for args in [(2400,1),(-1,1),(0,129),(True,1)]:
        try: long_clock(*args)
        except ValueError: pass
        else: raise AssertionError("bad clock")
    return dict(valid=xs,refused=4,armed=False)



if __name__=="__main__":
    q83_check()
    data,previous_meter=_packet_readback()
    result=dict(audit=previous_meter,comparison=_readback(data,q83_check),clock=_bs_clock_check())
    print(json.dumps(result,sort_keys=True,separators=(",",":"),allow_nan=False))
    q83_check()
