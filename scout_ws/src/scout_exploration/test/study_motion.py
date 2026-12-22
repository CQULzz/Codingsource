"""Offline motion and arrival accounting for the three path-timed policies."""
from collections import Counter, defaultdict
from math import cos, dist, hypot, sin

if __package__:
    from .compare_closed_loop import TICK, check, expand, metrics, near, retrace
else:
    from compare_closed_loop import TICK, check, expand, metrics, near, retrace


def _prior_exit(track):
    """Use the sampled entity transform, with the prior fixed at the map origin."""
    def first(a, b):
        for i, q in enumerate(track, 1):
            c, s = cos(q["yaw"]), sin(q["yaw"])
            x = abs(q["x"]*c + q["y"]*s)
            y = abs(-q["x"]*s + q["y"]*c)
            nearest = hypot(max(0., x-a), max(0., y-b))
            if nearest > 3. + 1.e-9:
                return dict(tick=i, stamp_ns=q["stamp_ns"], nearest_m=nearest,
                            pose=[q["x"], q["y"], q["yaw"]])
        return None

    return dict(origin_m=[0., 0.], radius_m=3., body_m=[.93, .70], planner_m=[.97, .74],
                criterion="First measured pose with minimum origin-to-rectangle distance > 3 m + 1e-9 m",
                center=first(0., 0.), whole_body=first(.465, .35), planner_envelope=first(.485, .37))


def _forecast(policy, x, choice):
    if policy.endswith("_ticks"):
        check(choice["ns"] > 0 and choice["ns"] % TICK == 0, "invalid first-leg tick forecast")
        return choice["ns"] // TICK
    # The sealed pair/rate runs logged nominal ns. Recover the control model
    # only for their lattice words, never treating nominal time as actual ticks.
    if x.get("ingress"):
        return None
    _, ticks, endpoint = expand(x["grid_root"], x["word"])
    check(tuple(endpoint) == tuple(choice["end"]), "legacy endpoint mismatch")
    return ticks


def summarize(run, stop):
    """Compare measurements and selections through stop, motion through the last entity pose.

    An entity step belongs to its acknowledged source decision, including the
    stationary 'reached' step. A new selection at that same instant owns only
    subsequent steps. Repeated revalidation never creates a decision or receipt.
    """
    track, policy = run["track"], run["policy"]
    check(1 <= stop <= min(len(run["nav"]), len(track)) <= 390 and len(track) <= 390,
          "invalid common measurement or motion horizon")
    nav = run["nav"][:stop]
    check(all(x["version"] == i and x["stamp_ns"] == i*TICK for i, x in enumerate(nav, 1))
          and all(q["stamp_ns"] == i*TICK for i, q in enumerate(track, 1)), "nonconsecutive frames")
    repeated = retrace(track)
    whole = metrics(dict(run, repeat=repeated), 1, stop, last_motion=len(track))
    fresh = [x for x in nav if x.get("decision_version") == x["version"]]
    choices = [x for x in fresh if x.get("decision_status") == "selected" and x["ok"]]
    starts = {x["decision_id"]: x for x in choices}
    check(len(starts) == len(choices) and None not in starts, "ambiguous decision IDs")
    feedback, steps = {}, defaultdict(list)
    for x in nav:
        f = x.get("last_feedback")
        if f:
            check(feedback.setdefault(f["decision_id"], f) == f, "conflicting terminal feedback")
    for tick, q in enumerate(track[1:], 2):
        v = q["source_version"]
        if v is None or not 1 <= v <= len(run["nav"]):
            check(not (q["signed_m"] or q["turn_rad"] or q["state"] == "reached"),
                  "unbound motion or arrival")
            continue
        src = run["nav"][v-1]
        did = src.get("decision_id")
        if did not in starts:
            check(v > stop or not (q["signed_m"] or q["turn_rad"] or q["state"] == "reached"),
                  "motion or arrival without a selected decision")
            continue
        check(v == tick-1 and q["source_plan_ns"] == q["nav_ack_ns"] == src["plan_ns"]
              and src["decision_version"] == starts[did]["version"], "mismatched source plan")
        steps[did].append((tick, q))

    rows, errors = [], []
    for i, x in enumerate(choices):
        did, v, c = x["decision_id"], x["version"], x["exploration_choice"]
        segment = steps[did]
        receipts = [(t, q) for t, q in segment if q["state"] == "reached"]
        check(len(receipts) <= 1 and all(near((q["x"], q["y"], q["yaw"]), x["target"])
                                        for t, q in receipts), "ambiguous or off-target arrival")
        arrival = receipts[0][0] if receipts else None
        fb = feedback.get(did)
        failed = next((q["state"] for _, q in segment if q["state"] in
                       ("failed", "stopped", "rejected", "invalidated", "fault", "stalled")), None)
        if fb and fb["outcome"] != "reached":
            failed = fb["outcome"]
        check(not (arrival and failed), "conflicting execution outcomes")
        nxt = choices[i+1] if i+1 < len(choices) else None
        if arrival:
            outcome = "reached"
        elif failed:
            outcome = "failed"
        elif nxt or (fb and fb["outcome"] == "reached") or (segment and segment[-1][0] < stop):
            outcome = "unconfirmed"
        else:
            outcome = "censored"
        forecast = _forecast(policy, x, c)
        actual = arrival-v if arrival else None
        error = actual-forecast if actual is not None and forecast is not None else None
        if error is not None:
            errors.append(error)
        goal, realized = c["next_goal"], None
        if goal and arrival and nxt:
            check(nxt["version"] >= arrival, "next target preceded arrival")
            end = nxt["exploration_choice"]["end"]
            realized = dict(version=nxt["version"], end=end, same_xy=end[:2] == goal[:2],
                            same_pose=end[:3] == goal[:3],
                            separation_m=round(.04*dist(end[:2], goal[:2]), 6))
        rows.append(dict(decision_id=did, version=v, end=c["end"], ns=c["ns"], total_ns=c["total_ns"],
                         continuation=c["continuation"], next_goal=goal, realized=realized,
                         outcome=outcome, failure=failed, arrival_tick=arrival, observed_ticks=len(segment),
                         predicted_ticks=forecast, actual_ticks=actual, error_ticks=error,
                         reverse_m=round(sum(max(-q["signed_m"], 0.) for _, q in segment), 6),
                         retraced_m=round(sum(repeated[t-1] for t, _ in segment), 6)))

    predicted = [r for r in rows if r["next_goal"]]
    seen = [r["realized"] for r in predicted if r["realized"] is not None]
    matched = sum(s["same_pose"] for s in seen)
    outcomes = Counter(r["outcome"] for r in rows)
    withdrawn = [{"version": x["version"], "count": x["changes"]["withdrawn"]}
                 for x in nav if x.get("changes", {}).get("withdrawn")]
    return dict(policy=policy, whole=whole, prior_exit=_prior_exit(track),
                selection_stop=stop, entity_stop=len(track), decisions=rows,
                selected=len(rows), reached=outcomes["reached"], censored=outcomes["censored"],
                failed=outcomes["failed"], unconfirmed=outcomes["unconfirmed"],
                decision_statuses=dict(Counter(x["decision_status"] for x in fresh)),
                rejected_frames=dict(Counter(x["status"] for x in nav if not x["ok"])),
                feedback=list(feedback.values()),
                failure_cooldowns=sum(f["outcome"] != "reached" for f in feedback.values()),
                withdrawn_edges=sum(x["count"] for x in withdrawn), withdrawals=withdrawn,
                timing=dict(source="choice_ns" if policy.endswith("_ticks") else "legacy_lattice_word",
                            tick_ns=TICK, completed_checked=len(errors),
                            signed_error_ticks=errors, max_abs_error_ticks=max(map(abs, errors), default=None)),
                successors=dict(predicted=len(predicted), observable=len(seen), same_pose=matched,
                                same_xy=sum(s["same_xy"] for s in seen), not_realized=len(seen)-matched,
                                no_opportunity=len(predicted)-len(seen),
                                first_leg_unconfirmed=sum(r["arrival_tick"] is None for r in predicted),
                                no_next_selection=sum(r["arrival_tick"] is not None and r["realized"] is None
                                                      for r in predicted)))
