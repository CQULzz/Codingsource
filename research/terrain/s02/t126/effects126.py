"""Private post-delivery projection of ONE accepted T125 decision, never a vote.
Caller already holds matching authenticated book, freeze121, export and
qualification originals, decoded as T125 tuples. No access to a worker or planner.
"""


def effects126(book, freeze, export, qualification):
    bind, material, _, _, layers, _, _, _ = freeze
    rid, _, _, token, rows, risk, remaining, _ = export
    q = qualification
    if (bind[1] not in (0, 1) or len(q) != 26 or q[3:6] != (material, token, rid)
            or q[7] != bind[6][2] or q[17] != risk or q[25] != remaining
            or tuple(xy for xy, _ in rows) != book.windows):
        raise ValueError("not the same accepted decision")
    stop, _, paths, eligible, diagnostics = q[9:14]
    values, history, allowed = dict(rows), set(layers[11]), set(eligible)
    first = {cut.source_index: i for i, cut in enumerate(book.paths) if cut.count == 1}
    forced, records = {}, []
    for i, (cut, (uid, _), diag) in enumerate(zip(book.paths, paths, diagnostics, strict=True)):
        j = first[cut.source_index]
        if (diag[:5] != (uid, i, cut.whole_ns, cut.packed_ns, cut.offer_ns)
                or cut.position != i):
            raise ValueError("occurrence mismatch")
        blockers, reads, lows = [], {}, []
        if stop[0] != "supported":
            blockers.append(("root", stop[0]))
        for t in ((i,) if i == j else (i, j)):
            verdict = paths[t][1]
            if not diagnostics[t][6]:
                blockers.append((t, "deadline"))
            if verdict[1]:
                blockers.append((t, "support", verdict[1]))
            for k, tag in verdict[4]:
                if k in history:
                    blockers.append((t, "history", k))
                elif tag == "prior_direction":
                    continue
                elif tag in ("input_pass", "input_low"):
                    xy, head, gate = k[:2], k[2], k[3]
                    v = values[xy][head]
                    reads[k] = v
                    if (v < gate / 100) != (tag == "input_low"):
                        raise ValueError("channel does not explain its tag")
                    if tag == "input_low":
                        lows.append((t, k, v))
                else:
                    blockers.append((t, tag, k))
        ok = uid in allowed
        if ok != (not blockers and not lows):
            raise ValueError("mismatch with combined first-stop qualification")
        if ok:
            for k in reads:
                if k[3] > forced.get(k[:2], (0,))[0]:
                    forced[k[:2]] = (k[3], uid, k)
        records.append((uid, i, j, ok, tuple(blockers), tuple(reads.items()), tuple(lows)))

    unresolved_by_scalar, out = [], []
    for uid, i, j, ok, blockers, reads, lows in records:
        # Predictions only. Never insert a synthetic vector into a page.
        if blockers:
            classification, scalar = "other_constraint", None
        else:
            classification = ("current_low" if lows else
                              "current_pass" if reads else "without_current_reader")
            scalar = tuple(all(reduce(values[k[:2]]) >= k[3] / 100 for k, _ in reads)
                           for reduce in (min, lambda v: sum(v) / 8, max, lambda v: v[0]))
            if lows and all(forced.get(k[:2], (0,))[0] >= k[3] for k, _ in reads):
                unresolved_by_scalar.append((uid, tuple((k, forced[k[:2]]) for k, _ in reads)))
        out.append((uid, i, j, ok, classification, blockers, reads, lows, scalar))
    return dict(decision=(bind[1], material, token, rid, q[2]), words=tuple(out),
                scalar_conflicts=tuple(unresolved_by_scalar),
                removed=q[21], retained=q[22], not_requested=q[23])
