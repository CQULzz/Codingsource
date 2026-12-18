def e111_score(request):
    T = 100000000

    def fail(reason):
        return {"status": "ABSTAIN", "reason": reason}

    if type(request) is not dict or set(request) != {
        "budget_ns", "seen", "complete", "words"
    }:
        return fail("request_fields")

    H = request["budget_ns"]
    if type(H) is not int or H < 0:
        return fail("budget")
    if request["complete"] is not True:
        return fail("incomplete")
    if type(request["seen"]) is not list or not all(
        type(k) is int for k in request["seen"]
    ):
        return fail("seen")
    if type(request["words"]) is not list:
        return fail("words")

    seen = set(request["seen"])
    aliases = {}
    prefixes = {}
    rows = []

    for i, row in enumerate(request["words"]):
        if type(row) is not dict or set(row) != {
            "word", "cost_ns", "events"
        }:
            return fail("row_fields")
        seq = row["word"]
        c = row["cost_ns"]
        if type(seq) is not list or not seq or not all(
            type(a) is str and a for a in seq
        ):
            return fail("physical_word")
        w = tuple(seq)
        if type(c) is not int or c != len(w) * T:
            return fail("packet_cost")
        if type(row["events"]) is not list:
            return fail("events")

        f = {}
        for pair in row["events"]:
            if type(pair) is not list or len(pair) != 2:
                return fail("event")
            t, k = pair
            if (type(t) is not int or type(k) is not int or
                    t <= 0 or t > c or t % T):
                return fail("event_clock")
            if k not in f or t < f[k]:
                f[k] = t

        if w in aliases and aliases[w] != f:
            return fail("alias_conflict")
        aliases[w] = f

        for d in range(1, len(w) + 1):
            p = w[:d]
            z = {k: t for k, t in f.items() if t <= d * T}
            if p in prefixes and prefixes[p] != z:
                return fail("prefix_conflict")
            prefixes[p] = z

        ts = [t for k, t in f.items() if k not in seen]
        rows.append({
            "index": i,
            "word": list(w),
            "cost_ns": c,
            "count": len(ts),
            "area_key_ns": sum(H - t for t in ts) if c <= H else None
        })

    return {
        "status": "OK",
        "version": "E111-v1",
        "budget_ns": H,
        "rows": rows
    }


def e111_decide(before, after, old_tail, review):
    T = 100000000

    def fail(reason):
        return {
            "status": "ABSTAIN",
            "reason": reason,
            "recommended_word": None,
            "execution_authority": False
        }

    if type(review) is not dict or set(review) != {
        "same_context", "isolated_update", "tail_status"
    }:
        return fail("review_fields")
    if review["same_context"] is not True:
        return fail("same_context_unconfirmed")
    if review["isolated_update"] is not True:
        return fail("update_isolation_unconfirmed")

    safety = review["tail_status"]
    if safety not in (
        "VALID", "REVOKED", "REJECTED", "UNVERIFIED", "FINISHED"
    ):
        return fail("tail_status")

    if type(old_tail) is not list or not all(
        type(a) is str and a for a in old_tail
    ):
        return fail("old_tail")
    old = tuple(old_tail)
    if (safety == "FINISHED") != (not old):
        return fail("finished_tail_mismatch")

    for table in (before, after):
        if type(table) is not dict or set(table) != {
            "status", "version", "budget_ns", "rows"
        }:
            return fail("score_table")
        if (table["status"] != "OK" or
                table["version"] != "E111-v1" or
                type(table["budget_ns"]) is not int or
                table["budget_ns"] < 0 or type(table["rows"]) is not list):
            return fail("invalid_table")

    H = before["budget_ns"]
    if H != after["budget_ns"]:
        return fail("budget_mismatch")
    if len(before["rows"]) != len(after["rows"]):
        return fail("menu_length_mismatch")

    aliases = {}
    tables = [{}, {}]

    for i, pair in enumerate(zip(before["rows"], after["rows"])):
        for s, row in enumerate(pair):
            if type(row) is not dict or set(row) != {
                "index", "word", "cost_ns", "count", "area_key_ns"
            }:
                return fail("row_fields")
            seq = row["word"]
            if type(seq) is not list or not seq or not all(
                type(a) is str and a for a in seq
            ):
                return fail("word")
            w = tuple(seq)
            c, n, v = row["cost_ns"], row["count"], row["area_key_ns"]
            if type(row["index"]) is not int or row["index"] != i:
                return fail("index")
            if type(c) is not int or c != len(w) * T:
                return fail("cost")
            if type(n) is not int or n < 0:
                return fail("count")
            if c <= H:
                if (type(v) is not int or
                        not n * (H - c) <= v <= n * (H - T) or
                        (n * H - v) % T):
                    return fail("area")
            elif v is not None:
                return fail("over_budget_area")
            value = (c, n, v)
            if w in tables[s] and tables[s][w] != value:
                return fail("alias_score_conflict")
            tables[s][w] = value

        if (pair[0]["word"] != pair[1]["word"] or
                pair[0]["cost_ns"] != pair[1]["cost_ns"]):
            return fail("different_current_menu")
        aliases.setdefault(tuple(pair[0]["word"]), []).append(i)

    def rank(s, head=None):
        data = tables[s]
        pool = [
            w for w, (c, n, v) in data.items()
            if c <= H and n > 0 and (head is None or w[0] == head)
        ]
        if not pool:
            return {
                "value": None, "words": [], "heads": [],
                "indices": [], "representative": None
            }
        v = max(data[w][2] for w in pool)
        winners = [w for w in pool if data[w][2] == v]
        rep = min(winners, key=lambda w: (len(w), aliases[w][0]))
        return {
            "value": v,
            "words": [list(w) for w in winners],
            "heads": list(dict.fromkeys(w[0] for w in winners)),
            "indices": sorted(i for w in winners for i in aliases[w]),
            "representative": list(rep)
        }

    b = rank(0)
    a = rank(1)
    data = tables[1]
    listed = old in data
    affordable = listed and data[old][0] <= H
    active = affordable and data[old][1] > 0
    head = old[0] if old else None

    result = {
        "status": None,
        "reason": None,
        "recommended_word": None,
        "execution_authority": False,
        "physical_safety_checked_by_function": False,
        "before": b,
        "after": a,
        "old_tail": list(old),
        "old_tail_indices": aliases.get(old, []),
        "old_tail_status": safety,
        "old_tail_listed": listed,
        "old_tail_affordable": affordable,
        "old_tail_current_service": active,
        "old_tail_terminal_only": active and data[old][2] == 0,
        "best_heads_disjoint": (
            bool(b["heads"]) and bool(a["heads"]) and
            set(b["heads"]).isdisjoint(a["heads"])
        ),
        "old_head_before_optimal": head in b["heads"],
        "old_head_after_optimal": head in a["heads"],
        "old_word_before_optimal": list(old) in b["words"],
        "old_word_after_optimal": list(old) in a["words"],
        "same_head_current_best": rank(1, head) if old else None,
        "same_head_retail_available": (
            head in a["heads"] and list(old) not in a["words"]
        ),
        "ordinary_replan": a["representative"],
        "conservative_head_tie": (
            rank(1, head)["representative"]
            if head in a["heads"] else a["representative"]
        ),
        "nominal_loss_if_keep": (
            a["value"] - data[old][2]
            if a["value"] is not None and affordable else None
        ),
        "active_switch": False,
        "physical_head_change": None
    }

    def finish(status, reason, recommendation=None):
        result["status"] = status
        result["reason"] = reason
        result["recommended_word"] = recommendation
        if old and recommendation:
            result["physical_head_change"] = recommendation[0] != head
        return result

    if safety == "UNVERIFIED":
        return finish("ABSTAIN", "independent_review_unknown")

    if safety in ("REVOKED", "REJECTED"):
        if affordable:
            return finish("ABSTAIN", "safety_menu_contradiction")
        if not a["words"]:
            return finish("FORCED_NO_SERVICE", "old_tail_not_safe")
        return finish("FORCED_RESELECT", "old_tail_not_safe",
                      a["representative"])

    if safety == "FINISHED":
        if not a["words"]:
            return finish("FINISHED_NO_SERVICE", "old_word_finished")
        return finish("FORCED_RESELECT", "old_word_finished",
                      a["representative"])

    if not listed:
        return finish("ABSTAIN", "valid_but_unlisted")
    if not affordable:
        if not a["words"]:
            return finish("FORCED_NO_SERVICE", "old_tail_over_budget")
        return finish("FORCED_RESELECT", "old_tail_over_budget",
                      a["representative"])

    if not b["words"] or not a["words"]:
        return finish("KEEP_TRANSIT" if not active else "KEEP",
                      "missing_nonempty_comparison", list(old))

    if head in b["heads"] and head not in a["heads"]:
        result["active_switch"] = True
        return finish("ACTIVE_SWITCH", "latest_update_excludes_old_head",
                      a["representative"])

    if not active:
        return finish("KEEP_TRANSIT", "no_new_service_not_a_revocation",
                      list(old))
    if head in a["heads"] and list(old) not in a["words"]:
        return finish("KEEP", "same_head_better_tail_exists", list(old))
    if head not in b["heads"] and head not in a["heads"]:
        return finish("KEEP", "old_head_already_nonoptimal", list(old))
    if head not in b["heads"] and head in a["heads"]:
        return finish("KEEP", "old_head_became_optimal", list(old))
    return finish("KEEP", "old_head_remains_optimal", list(old))
