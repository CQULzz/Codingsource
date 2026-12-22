"""Optional recovery policy. No new graph, no symmetry or future-scan assumption."""
from math import hypot

from scout_navigation import lattice as T
from scout_navigation.connect import lower


def _departure(u, word, distance=0.):
    """Vector at the first nontrivial displacement, ignoring in-place turns."""
    p = u
    for c in word:
        p = T.next_state(p, c)
        dx, dy = p[0]-u[0], p[1]-u[1]
        if (dx or dy) and hypot(dx, dy)*T.S >= distance:
            return dx, dy
    return None


def _local_exit(m, u, back):
    """Exhaust all in-place headings before the first non-retracing step.

    A denial is definitive only for this discrete first-step test on this map.
    Unknown terrain or a temporary veto leaves the test unresolved.
    """
    queue, reached, missing = [u], {u}, False
    for p in queue:
        for cmd in T.CMDS:
            q = T.next_state(p, cmd)
            if cmd in "FR" and (q[0]-u[0], q[1]-u[1]) == back:
                continue
            if cmd in "+-" and q in reached:
                continue
            reason, key = m.layer.why(p, cmd)
            if reason != "ok":
                if (reason in ("unknown", "no_score", "unpaid_score")
                        or (reason == "obstacle" and key not in m.hard)):
                    missing = True
                continue
            if cmd in "FR":
                return "step_available"
            reached.add(q)
            queue.append(q)
    return "unknown_evidence" if missing else "no_other_first_step"


def _bypasses_goal(u, follow, ret, root, radius):
    """Exclude a spur, or a path back to the anchor before visiting station 2."""
    p, left = u, False
    for k, c in enumerate(follow + ret):
        p = T.next_state(p, c)
        if k < len(follow) and hypot(p[0]-root[0], p[1]-root[1])*T.S <= radius:
            return False
        if hypot(p[0]-u[0], p[1]-u[1])*T.S >= radius:
            left = True
        elif left:
            return False
    return left


def _check_return(m, start, word):
    proof = m.layer.replay(start, word, audit=True)
    if not proof["ok"]:
        reason, key = proof["reason"], proof["key"]
        uncertain = (reason in ("unknown", "no_score", "unpaid_score") or
                     (reason == "obstacle" and key not in m.hard))
        return dict(status="unknown_evidence" if uncertain else "word_rejected",
                    reason=reason, key=key)
    if proof["end"][:3] != m.root[:3]:
        raise ValueError("return missed the departure pose")
    return dict(status="verified", word=word, **proof)


def choose_escape(m, out, plans, gains, query, max_trials, min_step):
    """Prefer a certified circuit via a distinct view, else a verified retreat.

    Return means the current lattice entry pose, not the mission's original home.
    A route hypothesis is never dispatched. All stamps and goals belong to m.
    """
    rows, budget, sense = out["candidates"], out["budget_ns"], out["sense_ns"]
    out.update(return_anchor=m.root[:3], escape_trials=0, escape_truncated=False)
    trials = []
    for i, (row, plan) in enumerate(zip(rows, plans)):
        u = row["end"]
        reverse = T.invert(plan["word"])
        ret = _check_return(m, u, reverse)
        row["retreat"] = ret
        row["departure"] = _local_exit(m, u, _departure(u, reverse))
        row["escape"] = "unknown"
        row["escape_causes"] = []
        row["return_verified"] = False
        if ret["status"] == "verified":
            total = row["ns"] + ret["ns"]
            ret["within_budget"] = total <= budget
            if total <= budget:
                row.update(return_verified=True, return_word=reverse,
                           total_ns=total, score=row["gain"]*1e9/total)
            else:
                row["escape"] = "time_budget"
        if row["departure"] != "step_available":
            row["escape"] = row["departure"]
            continue
        # A second paid first leg supplies only a candidate reverse word.
        # Its return will be replayed from the second leg's *actual* final gear.
        for j, target in enumerate(rows):
            v = target["goal"]
            if hypot(u[0]-v[0], u[1]-v[1])*T.S <= min_step:
                continue
            new = gains[v[:2]] - gains[u[:2]]
            if not new:
                continue
            count = row["gain"] + len(new)
            optimistic = row["ns"] + lower(u, v) + sense + plans[j]["ns"]
            if optimistic <= budget:
                trials.append((-count*1e9/optimistic, i, j, count))
            else:
                row["budget_exclusions"] = row.get("budget_exclusions", 0) + 1
    best_loop = None
    for neg_bound, i, j, count in sorted(trials):
        if best_loop is not None and -neg_bound < best_loop:
            break
        if out["escape_trials"] >= max_trials:
            out["escape_truncated"] = True
            break
        row, v = rows[i], rows[j]["goal"]
        u = row["end"]
        out["escape_trials"] += 1
        out["continuation_trials"] += 1
        row["escape_trials"] = row.get("escape_trials", 0) + 1
        follow = query(v, start=u)
        if not follow:
            failure = out["failures"][-1]
            row["escape_causes"].extend(failure.get("causes", [failure["status"]]))
            continue
        reverse = T.invert(plans[i]["word"])
        back = _departure(u, reverse, min_step)
        away = _departure(u, follow["word"], min_step)
        # Compare the *motion*, not just the endpoint. Leaving via the same
        # corridor and then turning elsewhere is not a second local exit.
        if (not away or not back or back[0]*away[0] + back[1]*away[1] > 0
                or _departure(u, follow["word"]) == _departure(u, reverse)):
            row["retrace_exclusions"] = row.get("retrace_exclusions", 0) + 1
            continue
        ret = _check_return(m, follow["end"], T.invert(plans[j]["word"]))
        if ret["status"] != "verified":
            row.setdefault("rejected_returns", []).append(ret)
            row["escape_causes"].append(ret["status"])
            continue
        if not _bypasses_goal(u, follow["word"], ret["word"], m.root, min_step):
            row["retrace_exclusions"] = row.get("retrace_exclusions", 0) + 1
            continue
        total = row["ns"] + follow["ns"] + sense + ret["ns"]
        if total > budget:
            row["escape_causes"].append("time_budget")
            continue
        out["verified_continuations"] += 1
        out["continuation_checks"].append(dict(start=u, goal=v, end=follow["end"],
                                                total_ns=total, return_end=ret["end"],
                                                within_budget=True))
        score = count*1e9/total
        if row["escape"] != "verified" or score > row["score"]:
            row.update(escape="verified", return_verified=True, return_word=ret["word"],
                       next_goal=v, next_word=follow["word"], next_end=follow["end"],
                       continuation="verified", total_ns=total, predicted_union=count,
                       score=score, next_margin=follow["margin"], loop_return=ret)
            best_loop = max(best_loop or 0., score)
    out["continuations_truncated"] = out["escape_truncated"]
    for i, row in enumerate(rows):
        if row.get("budget_exclusions"):
            row["escape_causes"].append("time_budget")
        if row.get("retrace_exclusions"):
            row["escape_causes"].append("retrace_or_anchor")
        if sum(t[1] == i for t in trials) > row.get("escape_trials", 0):
            row["escape_causes"].append("query_limit" if out["escape_truncated"]
                                        else "rate_bound")
        row["escape_causes"] = sorted(set(row["escape_causes"]))
        if row["escape"] == "unknown":
            causes = row["escape_causes"]
            if "search_budget" in causes or "query_limit" in causes:
                row["escape"] = "search_budget"
            elif "unknown_evidence" in causes or "insufficient_evidence" in causes:
                row["escape"] = "unknown_evidence"
            elif causes == ["time_budget"]:
                row["escape"] = "time_budget"
            elif "rate_bound" in causes and not row.get("escape_trials"):
                row["escape"] = "not_evaluated"
        row["only_retreat_verified"] = row["return_verified"] and row["escape"] != "verified"
    eligible = [i for i, r in enumerate(rows) if r["return_verified"]]
    if not eligible:
        out["causes"] = sorted({r["retreat"]["status"] if r["retreat"]["status"] != "verified"
                                else "time_budget" for r in rows})
        return None
    return min(eligible, key=lambda i: (rows[i]["escape"] != "verified",
                                        -rows[i]["score"], rows[i]["ns"],
                                        -rows[i]["margin"], rows[i]["end"]))
