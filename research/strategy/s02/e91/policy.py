"""E91-BS1 v1. Anonymous one-stream decision support, never an actuator."""
from fractions import Fraction

METHODS = ("B4", "ordinary", "rolling", "cumulative", "full_count", "rate",
           "full_rate", "nearest", "head_count", "head_rate", "two_count")


def _check(test, reason):
    if not test:
        raise ValueError(reason)


def _ns(x, lower=0):
    _check(type(x) is int and x >= lower, "invalid time")
    return x


def _keys(xs):
    _check(type(xs) is list and all(type(k) is int for k in xs), "integer keys")
    return set(xs)


def _parse(req):
    _check(type(req) is dict and set(req)=={"budget_ns","seen","complete","words"},
           "request fields")
    H, seen = _ns(req["budget_ns"]), _keys(req["seen"])
    _check(type(req["complete"]) is bool and type(req["words"]) is list, "menu")
    rows, alias = [], {}
    for i,x in enumerate(req["words"]):
        _check(type(x) is dict and set(x)=={"word","cost_ns","events"}, "row fields")
        w = x["word"]
        _check(type(w) is list and w and all(type(a) is str and a for a in w), "word")
        w, c = tuple(w), _ns(x["cost_ns"],1)
        first = {}
        _check(type(x["events"]) is list, "events")
        for pair in x["events"]:
            _check(type(pair) is list and len(pair)==2, "event")
            t,k = pair
            _check(_ns(t,1)<=c and type(k) is int, "delivery")
            first[k] = min(t,first.get(k,t))
        if w in alias:
            j = alias[w][0]
            _check(rows[j][1:]==(c,first), "conflicting physical alias")
        alias.setdefault(w,[]).append(i)
        rows.append((w,c,first))
    for w,indices in alias.items():
        c,f = rows[indices[0]][1:]
        for d in range(len(w)-1,0,-1):
            if w[:d] in alias:
                b,g = rows[alias[w[:d]][0]][1:]
                _check(b<c and g=={k:t for k,t in f.items() if t<=b}, "prefix")
                break
    return H,seen,rows,alias


def _rank(H,seen,rows,complete,methods):
    scores = {m:{} for m in methods}
    curves, excluded = [], []
    for i,(w,c,f) in enumerate(rows):
        ts = sorted((t,k) for k,t in f.items() if k not in seen)
        curves.append([[t,k] for t,k in ts])
        if c>H or not ts:
            excluded.append([i,"over_budget" if c>H else "no_new_service"])
            continue
        n = len(ts)
        area = n*H-sum(t for t,k in ts)
        # Independently integrate the deduplicated staircase.
        integral = sum((j+1)*((ts[j+1][0] if j+1<n else H)-t)
                       for j,(t,k) in enumerate(ts))
        _check(area==integral, "inconsistent B4")
        for m in scores:
            if (m.startswith("head_") and len(w)!=1) or (m=="two_count" and len(w)>2):
                continue
            if m in ("ordinary","rolling"):
                v = integral
            elif m=="B4":
                v = area
            elif m in ("rate","head_rate","full_rate"):
                v = Fraction(n,c)
            elif m=="nearest":
                v = -c
            else:
                v = n
            scores[m][i] = v
    out = {}
    for m,values in scores.items():
        best = max(values.values()) if complete and values else None
        ties = sorted(i for i in values if values[i]==best)
        chosen = min(ties,key=lambda i:(rows[i][1],i),default=None)
        reason = ("incomplete" if not complete else "empty" if not rows else
                  "over_budget" if all(c>H for w,c,f in rows) else
                  "no_eligible_service" if chosen is None else m)
        out[m] = dict(id=chosen, ties=ties, reason=reason,
                      plan=[] if chosen is None else list(rows[chosen][0]),
                      score=None if best is None else [best.numerator,best.denominator])
    return out,curves,excluded


def choose(request, method):
    _check(method in METHODS, "method")
    H,seen,rows,_ = _parse(request)
    return _rank(H,seen,rows,request["complete"],[method])[0][method]


def _heads(rows,decisions):
    return {m:sorted({rows[i][0][0] for i in r["ties"]})
            for m,r in decisions.items()}


def compare(request):
    H,seen,rows,alias = _parse(request)
    decisions,curves,excluded = _rank(H,seen,rows,request["complete"],METHODS)
    return dict(methods=decisions,heads=_heads(rows,decisions),
                aliases=list(alias.values()), first=curves, excluded=excluded,
                n=len(rows), complete=request["complete"])


def charges(cost_ns, split=None):
    _ns(cost_ns)
    if split is None:
        split = [None]*3
    else:
        _check(len(split)==3 and sum(_ns(v) for v in split)==cost_ns, "cost split")
    return dict(paid_ns=cost_ns,motion_ns=split[0],blocking_ns=split[1],wait_ns=split[2])


def step(request, previous=None, method="B4"):
    """Only after an actual decision boundary. See PORT for previous."""
    _check(method in METHODS, "method")
    H,seen,rows,_ = _parse(request)
    now = compare(request)
    answer = now["methods"][method]
    result = dict(decision=answer, summary=now, status="initial", cause="unknown")
    if previous is None:
        return result
    p = previous
    _check(_ns(p["previous_dispatch_ns"]) < _ns(p["ready_ns"]) <=
           _ns(p["now_ns"]) < _ns(p["dispatch_ns"]), "no timely fresh report")
    _check(_ns(p["deadline_ns"])-p["dispatch_ns"]==H, "budget mismatch")
    old = _keys(p["seen"])
    _check(old<=seen, "ledger rollback")
    plan,paid = p["plan"],p["paid"]
    _check(type(plan) is list and type(paid) is list and paid and
           all(type(a) is str and a for a in plan+paid), "physical receipt")
    same = plan[:len(paid)]==paid
    rest = plan[len(paid):] if same else []
    heads = now["heads"][method]
    present = {w[0] for w,c,f in rows if c<=H}
    status = ("execution_mismatch" if not same else
              "no_choice" if not heads else "new_target" if not rest else
              "not_in_payable_menu" if rest[0] not in present else
              "forced_switch" if rest[0] not in heads else
              "retain" if rest[0]==answer["plan"][0] else "tie_switch")
    result.update(status=status, remaining_plan=rest,
                  remaining_listed=bool(rest and any(list(w)==rest and c<=H
                                                     for w,c,f in rows)),
                  new_keys=sorted(seen-old),
                  reserve_ns=p["dispatch_ns"]-p["now_ns"])
    if not same:
        result["decision"] = dict(id=None,ties=[],plan=[],score=None,reason=status)
        return result
    if not request["complete"] or p.get("unfiltered") is not True:
        return result
    before = _rank(H,old,rows,True,[method])[0]
    prior = _heads(rows,before)[method]
    result["shadow_heads"] = prior
    result["cause"] = ("unidentified" if not prior or not heads else
                       "disjoint" if set(prior).isdisjoint(heads) else "overlap")
    # Test whether a cached best word spuriously discards a still-optimal head.
    old_ids = set(before[method]["ties"])
    new_ids = set(answer["ties"])
    result["rescued_heads"] = sorted(
        a for a in set(prior)&set(heads)
        if not any(rows[i][0][0]==a for i in old_ids&new_ids))
    return result


def selftest(check):
    from time import process_time_ns, monotonic_ns
    check()
    def row(w,c,pairs):
        return {"word":list(w),"cost_ns":c,"events":[list(x) for x in pairs]}
    rows = [row("L",1,[(1,0)]),row("R",1,[(1,7)]),
            row("Ll",6,[(1,0),(2,1),(2,2),(3,3),(5,1)]),
            row("Lm",7,[(1,0),(2,4),(3,5),(5,6)]),
            row("Rr",5,[(1,7),(2,8),(3,9)]),
            row("S",10,[(7,k) for k in range(10,15)])]
    rows.append(rows[3])
    q = dict(complete=True,seen=[],budget_ns=12,words=rows)
    p = dict(plan=["P","L","l"],paid=["P"],seen=[],previous_dispatch_ns=1,
             ready_ns=8,now_ns=9,dispatch_ns=10,deadline_ns=22,unfiltered=True)
    tests = []
    cpu = process_time_ns()
    wall = monotonic_ns()
    for s in ([],[1,2],[4],[1,2,4]):
        out = step(dict(q,seen=s),p)
        a = out["decision"]
        r = out["summary"]
        assert r["heads"]["ordinary"]==r["heads"]["B4"]
        assert r["methods"]["ordinary"]["score"]==a["score"]
        assert r["aliases"]==[[0],[1],[2],[3,6],[4],[5]]
        def payoff(m):
            i = r["methods"][m]["id"]
            hits = r["first"][i]
            return [i,sum(12-t for t,k in hits),len(hits),rows[i]["cost_ns"]]
        tests.append([s,out["status"],out["cause"],out["rescued_heads"],
                      a["ties"],[payoff(m) for m in ("B4","ordinary","cumulative","rate")]])
    times = [process_time_ns()-cpu, monotonic_ns()-wall]
    assert [x[4] for x in tests]==[[2],[3,6],[2],[4]]
    assert tests[1][3]==["L"] and tests[3][1:3]==["forced_switch","disjoint"]
    assert tests[1][5][0]==[3,37,4,7]
    check()
    assert choose(dict(q,words=[]),"B4")["id"] is None
    assert choose(dict(q,complete=False),"B4")["id"] is None
    assert choose(dict(q,budget_ns=0),"rate")["id"] is None
    assert choose(dict(q,words=[row("V",12,[(12,1)])]),"B4")["score"]==[0,1]
    assert choose(dict(q,words=[row("V",12,[])]),"B4")["score"] is None
    assert step(q,dict(p,paid=["X"]))["status"]=="execution_mismatch"
    assert step(q,dict(p,plan=["P","Z"]))["status"]=="not_in_payable_menu"
    assert charges(10,[7,1,2])["wait_ns"]==2 and charges(10)["wait_ns"] is None
    bad = [lambda:step(q,dict(p,ready_ns=10)),lambda:step(q,dict(p,seen=[99])),
           lambda:choose(dict(q,words=rows+[row("L",1,[])]),"B4"),
           lambda:choose(dict(q,words=[row("V",1,[(2,1)])]),"B4")]
    for test in bad:
        try:
            test()
        except ValueError:
            continue
        raise AssertionError("invalid input accepted")
    check()
    return dict(predicted=tests,negative=len(bad),cpu_wall_ns=times)


if __name__=="__main__":
    import json
    print(json.dumps(selftest(q83_check),sort_keys=True,separators=(",",":")))
