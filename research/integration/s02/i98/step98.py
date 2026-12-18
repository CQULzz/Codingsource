"""BQ public I98. Trusted in-memory data adapter, no hardware or I/O."""
from copy import deepcopy
from functools import wraps
from hashlib import sha256
import json
import struct

from ..i87.contract87 import T, pose, trace
from ..i97.fork97 import _packet, audit_menu

LIMIT = 30_000_000_000


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def name(x):
    require(type(x) is str and x.strip(), "empty identity")
    return x


def integer(x):
    require(type(x) is int and x >= 0, "integer required")
    return x


def digest(x):
    return sha256(json.dumps(x, sort_keys=True, allow_nan=False,
                             separators=(",", ":")).encode()).hexdigest()


def state(p):
    x, y, a, g = pose(p)
    return [*(struct.unpack(">Q", struct.pack(">d", z))[0] for z in (x, y, a)), g]


def motion(packet):
    # Validate elementary dynamics and keep the final paid standstill.
    trace((0., 0., 0., 0), packet)
    return sha256(repr(_packet(packet)[1]).encode("ascii")).hexdigest()


def literal(packet):
    return _packet(packet)[0]


def public_request(req):
    """Only the E79 allowlist, opaque IDs in the original tie order."""
    ids = {u: "c%09d" % i for i, u in enumerate(sorted(r["id"] for r in req["candidates"]))}
    keys = set(req["seen"])
    for row in req["candidates"]:
        for r in [row] + list(row["tails"]):
            keys.update(k for t, k in r["events"])
    keys = {k: "k%d" % j for j, k in enumerate(sorted(keys))}
    def item(r):
        return dict(id=ids[r["id"]], goal=state(r["goal"]), version="current",
                    ok=True, cost_ns=r["cost_ns"],
                    events=[[t, keys[k]] for t, k in r["events"]],
                    tails=[item(a) for a in r["tails"]])
    return dict(schema="S02-choice-2", version="current", pose=state(req["pose"]),
                now_ns=req["now_ns"], budget_ns=req["budget_ns"],
                seen=[keys[k] for k in req["seen"]],
                last=ids.get(req["last"], "past") if req["last"] is not None else None,
                candidates=[item(r) for r in req["candidates"]]), ids


def baseline(req, method):
    """Adapter for public E79 plus the complete-word receding-horizon baseline."""
    if method == "ordinary":
        from ..i95.offers95 import ordinary
        return ordinary(req)
    from research.strategy.s02.e79.policy import choose
    return choose(req, method)


def guarded(fn):
    @wraps(fn)
    def step(self, *a, **kw):
        try:
            return fn(self, *a, **kw)
        except Exception as exc:
            if self.phase not in ("stopped", "terminal"):
                self.stop(fn.__name__ + "/" + str(exc))
            raise
    return step


def _occ(x):
    return (name(x["owner"]), name(x["quote_id"]), name(x["kind"]),
            integer(x["source_index"]), name(x["connector"]))


def bind(menu, links, page, navigation):
    req, controls = menu["request"], menu["control"]
    token = page["token"]
    require(menu["token"] == token == req["version"] and
            menu["navigation"] == navigation and menu["stream"] == page["stream"] and
            req["now_ns"] == page["end_ns"] and state(req["pose"]) == state(page["root"]),
            "foreign menu")
    audit = audit_menu(req, controls)
    require(audit["status"] == "composable", audit.get("reason", "bad menu"))
    owners = menu["bindings"]
    require(set(owners) == set(controls), "owner denominator")
    expected = [(u, q, kind, i, c) for u, (q, kind, i, c) in owners.items()]
    expected += [(u, q, kind, i, c) for u, i, c, kind, q in menu["aliases"]]
    require(len(set(expected)) == len(expected) == len(links) and
            set(map(_occ, links)) == set(expected), "occurrence denominator")
    groups, registered, by_owner = {}, {}, {}
    for link in links:
        u, q, kind, idx, c = _occ(link)
        rid, reg = name(link["route_id"]), name(link["registration"])
        require(link["token"] == token and link["stream"] == page["stream"] and
                state(link["root"]) == state(page["root"]) and
                integer(link["now_ns"]) == page["end_ns"] and
                link["navigation"] == navigation, "mixed link")
        require(link["registered"] is True and link["reviewed"] is True and
                link["stop_verified"] is True and link["revoked"] is False and
                link["analysis_only"] is False, "uncertified route")
        blocks = controls[u]
        whole = integer(link["whole_ns"])
        require((kind == "full" and whole == len(blocks)*T) or
                (kind == "packet_stop" and len(blocks) == 1 and whole > T and whole % T == 0),
                "cut price")
        word = [literal(b) for b in blocks]
        require(link["word_sha"] == digest(word), "registered word")
        pkt = blocks[0]
        require(literal(link["effective"]) == word[0] and
                state(trace(page["root"], pkt)["end"]) == state(link["cut"]), "cut")
        p = pose(page["root"])
        for b in blocks:
            p = trace(p, b)["end"]
        require(state(p) == state(link["goal"]), "link goal")
        name(link["wire"])
        require(reg not in registered or
                registered.get(reg) == (rid, q, whole, link["wire"], word[0]), "registration collision")
        registered[reg] = (rid, q, whole, link["wire"], word[0])
        if (q, kind, idx, c) == tuple(owners[u]):
            by_owner[u] = link
        groups.setdefault(motion(pkt), []).append((u, rid, q, kind, idx, c, reg))
    for row in req["candidates"]:
        u = row["id"]
        require(state(row["goal"]) == state(by_owner[u]["goal"]), "candidate goal")
    for link in links:
        require(link["wire"] == by_owner[link["owner"]]["wire"], "alias wire")
    return audit, by_owner, groups


def route_link(*, route_id, first, authority):
    """Bind the public N92 first view to a separate trusted registration.

    Never supply a registration based on correlation. 'first' is the agreed
    projection, not a shortcut around custody, review or stop inspection.
    """
    a = deepcopy(authority)
    require(a["registered"] is True and a["analysis_only"] is False and
            a["route_id"] == name(route_id) and first["stop_verified"] is True,
            "not registered")
    require(literal(first["effective"]) == literal(a["effective"]) and
            state(first["cut"]) == state(a["cut"]) and
            digest(first["parts"]) == a["wire"], "first witness drift")
    return a


def prefix_groups(control):
    """Radix trie over exact velocity functions. Include exits and ended words."""
    trie = [{"parent": None, "edge": None, "end": [], "next": {}}]
    for uid in sorted(control):
        node = 0
        for b in control[uid]:
            k = motion(b)
            children = trie[node]["next"]
            if k not in children:
                children[k] = len(trie)
                trie.append(dict(parent=node, edge=k, end=[], next={}))
            node = children[k]
        trie[node]["end"].append(uid)
    return trie


class Session:
    """Single branch. Inputs are attestations by an external trusted host."""
    def __init__(self, *, run, arm, source, navigation, method, deadline_ns, root):
        require(navigation in ("old", "new") and method in
                ("rate", "v1", "ordinary", "cumulative"), "comparison")
        require(integer(deadline_ns) >= T and deadline_ns % T == 0, "horizon")
        self.context = dict(run=name(run), arm=name(arm), source=name(source))
        self.navigation, self.method, self.end = navigation, method, deadline_ns
        self.root, self.phase, self.i = pose(root), "observe", 0
        self.page = self.next_frame = self.intent = self.last = None
        self.tokens, self.streams, self.logs = set(), set(), []
        self.history = digest([source, state(root)])
        self.seen, self.veto, self.used = set(), set(), set()

    def stop(self, reason):
        require(self.phase not in ("terminal", "stopped"), "closed")
        self.logs.append(dict(i=self.i, stop=name(reason), phase=self.phase,
                              payment_unresolved=self.phase == "receipt"))
        self.phase = "stopped"
        return deepcopy(self.logs[-1])

    def _same(self, x, phase):
        require(self.phase == phase, "sequence")
        require(all(x[k] == v for k, v in self.context.items()) and
                x["verified"] is True, "foreign or unverified")

    @guarded
    def observe(self, page):
        self._same(page, "observe")
        p = deepcopy(page)
        i = self.i
        require(integer(p["i"]) == i and integer(p["version"]) == i+1 and
                integer(p["source_ns"]) == i*T and integer(p["end_ns"]) == (i+1)*T
                <= self.end, "frame clock")
        require(name(p["token"]) not in self.tokens and name(p["stream"]) not in self.streams
                and p["parent"] == (self.page["token"] if i else None)
                and p["previous_stream"] == (self.page["stream"] if i else None),
                "parent or replay")
        require(state(p["root"]) == state(self.root), "actual root")
        require(0 < integer(p["received"]) <= integer(p["ready"]) <= integer(p["published"])
                < integer(p["expires"]), "delivery order")
        if i:
            require(all(p[k] == self.next_frame[k] for k in
                        ("stream","received","observation","payment","wire","command")),
                    "not paid successor")
        else:
            require(p["stationary_first_scan"] is True, "not initial scan")
        require(integer(p["observed_i"]) == i and p["origin_stream"] == p["stream"], "stale observation")
        for k in ("observation", "payment", "wire", "command"):
            name(p[k])
        seen = {name(x) for x in p["seen"]}
        require(len(seen) == len(p["seen"]) and self.seen <= seen, "seen history")
        veto = {name(x) for x in p["veto"]}
        require(self.veto <= veto and len(veto) == len(p["veto"]), "veto rollback")
        prior_credit, credit = self.seen - self.veto, seen - veto
        require(name(p["payment"]) not in self.used and p["previous_token_retired"] is bool(i), "stale page")
        self.used.add(p["payment"])
        self.veto = veto
        self.history = digest([self.history, p["wire"], p["observation"], state(self.root)])
        self.logs.append(dict(i=i, token=p["token"], stream=p["stream"], parent=p["parent"],
                              observation=p["observation"], history=self.history,
                              new_effective=len(credit-prior_credit), revoked=len(prior_credit-credit),
                              effective_total=len(credit), root=list(self.root), received=p["received"],
                              ready=p["ready"], published=p["published"], payment=p["payment"],
                              new_direct=len(seen-self.seen), startup=i==0))
        self.seen = seen
        self.tokens.add(p["token"])
        self.streams.add(p["stream"])
        self.page, self.next_frame, self.intent = p, None, None
        if p["root_stop_ok"] is not True:
            return self.stop("root_stop_unverified")
        self.phase = "terminal" if p["end_ns"] == self.end else "offer"
        return self.phase

    @guarded
    def offer(self, menu, links, *, choose, now):
        self._same(menu, "offer")
        p = self.page
        require(p["published"] < integer(now) < min(p["expires"], p["received"]+LIMIT),
                "late menu")
        menu, links = deepcopy((menu, links))
        req = menu["request"]
        require(integer(req["budget_ns"]) == self.end and req["last"] == self.last
                and set(req["seen"]) == self.seen and len(req["seen"]) == len(self.seen),
                "horizon or seen")
        require(menu["page_binding"] == page_binding(p, self.navigation) and
                menu["offer_sha"] == digest([req, menu["control"], menu["bindings"], menu["aliases"]]) and
                menu["links_sha"] == digest(links), "unbound registry")
        require(not any(a["registration"] in self.used for a in links), "reused registration")
        self.used.update(a["registration"] for a in links)
        audit, owners, groups = bind(menu, links, p, self.navigation)
        for row in req["candidates"]:
            for stage in [row] + list(row["tails"]):
                require(not any(k in self.veto for t,k in stage["events"]), "veto forecast")
        public, ids = public_request(req)
        answer = choose(public, self.method)
        ref = audit["methods"][self.method]
        u = ref["representative"]
        tied = sorted(ids[x["id"]] for x in ref["heads"])
        tail = ref["heads"][0]["advisory"] if u else None
        plan = ([ids[u]] if u else []) + ([ids[tail]] if tail else [])
        require(answer["id"] == ids.get(u) and answer["ties"] == tied and
                answer["plan"] == plan and answer["score"] == ref["score"], "choice drift")
        self.logs[-1].update(groups=groups, ties=ref["packets"], aliases=menu["aliases"],
                             prefixes=prefix_groups(menu["control"]), methods=audit["methods"],
                             request_sha=digest(req), page_binding=menu["page_binding"],
                             links=links, rejected=menu["rejected"], owner=u, advisory=tail)
        if u is None:
            return self.stop("no_service" if owners else "no_certified_offer")
        a = owners[u]
        identity = {k:a[k] for k in ("route_id","registration","quote_id","kind","owner",
                                     "source_index","connector","wire","word_sha")}
        identity.update(**self.context, token=p["token"], stream=p["stream"],
                        offer_sha=menu["offer_sha"], links_sha=menu["links_sha"],
                        i=self.i+1, start_ns=p["end_ns"], end_ns=p["end_ns"]+T,
                        root=list(pose(self.root)), cut=list(pose(a["cut"])),
                        motion=motion(a["effective"]), effective=a["effective"],
                        navigation=self.navigation, method=self.method, proposed=now)
        self.intent = dict(identity, ticket=digest(identity))
        self.phase = "review"
        return deepcopy(self.intent)

    @guarded
    def commit(self, review):
        self._same(review, "review")
        p, x = self.page, self.intent
        require(review["ticket"] == x["ticket"] and review["token"] == p["token"]
                and state(review["root"]) == state(self.root)
                and review["registration"] == x["registration"], "stale review")
        require(review["current"] is True and review["revoked"] is False and
                review["route_ok"] is True and review["stop_verified"] is True
                and review["geometry_ok"] is True, "retired or unsafe")
        require(review["page_binding"] == page_binding(p, self.navigation), "review page")
        name(review["command"])
        expiry = min(p["received"]+LIMIT, p["expires"], integer(review["expires"]))
        require(x["proposed"] < integer(review["checked"]) < expiry, "late review")
        self.phase = "receipt"
        self.bound = dict(x, command=review["command"], expires=expiry, checked=review["checked"], issued=False,
                          authorized=False)
        self.logs[-1]["review"] = deepcopy(self.bound)
        return deepcopy(self.bound)

    @guarded
    def receive(self, receipt):
        self._same(receipt, "receipt")
        r, x, p = deepcopy(receipt), self.bound, self.page
        require(all(r[k] == x[k] for k in ("ticket", "token", "registration", "wire", "command",
                                            "i", "start_ns", "end_ns")), "wrong payment")
        for k in ("i", "start_ns", "end_ns"):
            integer(r[k])
        require(r["paid"] is True and r["independent_ok"] is True and
                state(r["root"]) == state(self.root) and
                literal(r["effective"]) == literal(x["effective"]), "wrong actual control")
        require(x["checked"] <= integer(r["submitted"]) < x["expires"] and
                r["submitted"] < integer(r["received"]), "late or missing receipt")
        require(integer(r["observed_i"]) == self.i+1 and r["origin_stream"] == r["stream"], "old acquisition")
        require(r["previous_stream"] == p["stream"] and
                name(r["stream"]) not in self.streams, "receipt stream")
        require(r["payment"] not in self.used and r["command"] not in self.used, "duplicate receipt")
        self.used.add(r["command"])
        require(state(r["arrived"]) == state(x["cut"]), "arrival mismatch")
        for k in ("command", "payment", "observation"):
            name(r[k])
        self.logs[-1]["receipt"] = r
        self.root, self.last, self.next_frame = pose(r["arrived"]), x["owner"], r
        self.i += 1
        self.phase = "observe"
        return self.phase

    def report(self):
        return deepcopy(dict(**self.context, navigation=self.navigation, method=self.method,
                             phase=self.phase, deadline_ns=self.end, pages=self.logs))


def page_binding(p, navigation):
    return digest([navigation, p["run"], p["arm"], p["source"], p["token"], p["stream"],
                   p["parent"], p["version"], p["end_ns"], state(p["root"]), p["observation"],
                   p["payment"], p["published"]])
