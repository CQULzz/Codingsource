"""Private attribution on already independently accepted originals, never on live pages.
No receiver, classifier, direction estimates, token restoration or selection here.
"""
from ..t125.blind125 import wire
from ..t126.effects126 import effects126


def readers127(book, freeze, export, qualification, *, commit_info, commit_value,
               qualified_ns, payment_link=None):
    """commit_info/value are decoded request info and its independently joined reply.
    payment_link, when available, is (qualification.original, next_paid.info,
    next_paid.value) from the ORIGINAL next paid call, never an inferred selection.
    qualified_ns is the retained Qualification125.qualified_ns, not ack time.
    """
    effect = effects126(book, freeze, export, qualification)
    i, material, token, rid, commit = effect["decision"]
    bind = freeze[0]
    if not (commit_info[7:10] == (material, rid, token)
            and commit_info[0] == qualification[0]
            and commit_info[3] == qualification[15]
            and type(qualified_ns) is int
            and qualification[6] <= qualified_ns < qualification[8]):
        raise ValueError("foreign decision or missing local return")
    jobs, near = {}, {}
    for pair, op in zip(commit_info[6], commit_value[3], strict=True):
        kind, pos, group, operand, timed, result = pair
        if pair[:2] + pair[3:] != op[:5]:
            raise ValueError("different execution witness")
        for row, xy in enumerate(group):
            if kind not in ("ht", "near") or xy != book.windows[pos+row]:
                raise ValueError("operation outside this order")
            dst = jobs if kind == "ht" else near
            if xy in dst:
                raise ValueError("duplicate operation")
            dst[xy] = (kind, pos, row, operand, timed, result, op[5])
    if tuple(jobs) != book.windows or not near.keys() <= jobs.keys():
        raise ValueError("incomplete paid positions")

    paid = None
    if payment_link is not None:
        ref, info, value = payment_link
        nav, parent, approved, permit, occurrence, selected_ns, preflight = value[3]
        expected = (token, commit, ref, qualified_ns, qualification[8])
        if not (approved == ref and parent == token and info[6] == expected
                and info[2] == value[0].previous_version == material
                and info[4]["i"] == info[5]["index"] == i + 1
                and info[4]["parent_sha256"] == info[5]["source_parent"] == bind[2]
                and info[4]["run_id"] == info[5]["run_id"] == bind[0][2]
                and info[5]["parent"] == nav and info[5]["permit_sha256"] == permit
                and value[0].source == info[1] and occurrence in qualification[12]
                and qualified_ns <= selected_ns <= info[5]["checked_mono_ns"]
                <= info[4]["published_ns"] <= value[0].returned_ns
                < info[5]["before_mono_ns"] <= qualification[8]):
            raise ValueError("selection not from this decision")
        paid = (occurrence, nav, permit, preflight, selected_ns,
                value[0].payment_ref, value[0].lower_ns, info[4]["published_ns"],
                value[0].returned_ns, info[5]["before_mono_ns"])

    targets = {sid: goal for (sid, goal), _, _, _ in book.services}
    uses = {q: [] for q in jobs}
    missing = []
    def note(key, who):
        xy = key[:2]
        if xy in jobs:
            uses[xy].append((key, who))
        else:
            missing.append((key, who))
    for layer, keys in enumerate(book.mandatory):
        for offset, key in enumerate(keys):
            note(key, ("mandatory", layer, offset))

    # Different cuts of a source are separate occurrences. Their common first
    # stop can have independent readers. Never charge again for references.
    rows, groups, low_only = [], {}, {}
    for uid, t, j, ok, reason, other, reads, lows, scalar in effect["words"]:
        cut = book.paths[t]
        src = book.rows[cut.source_index]
        pkt = src.packets[0]
        mode = "whole" if cut.kind == "full" else "cut"
        goals = (src.service, targets[src.service], src.goal)
        effective = wire(pkt.effective)
        group = (src.service, mode, effective)
        needed = frozenset(k[:2] for k, _ in reads)
        denied = frozenset(k[:2] for _, k, _ in lows)
        if ok:
            groups[group] = groups[group] & needed if group in groups else needed
        if reason == "current_low" and len(denied) == 1:
            low_only.setdefault(group, set()).update(denied)
        for u in ((t,) if t == j else (t, j)):
            for offset, key in enumerate(book.paths[u].readers):
                note(key, ("path" if u == t else "first", uid, u, offset))
        is_paid = paid is not None and uid == paid[0]
        if is_paid and (wire(payment_link[1][5]["parts"]) != wire(pkt.parts)
                        or wire(payment_link[1][3]["effective"]) != effective):
            raise ValueError("not the original selected packet")
        rows.append((uid, t, j, goals, mode, cut.offer_ns, cut.whole_ns, cut.packed_ns,
                     pkt.parts, pkt.effective, pkt.cut, ok, reason, other, scalar, is_paid,
                     tuple(sorted(needed)), tuple(sorted(denied))))
    # A paid window can be indispensable in one group and irrelevant in another.
    # Intersections are structural dependencies, never authorization for partial books.
    pivotal = {xy: [] for xy in jobs}
    for g, common in groups.items():
        for xy in common:
            pivotal[xy].append(("requires_result", g))
    for g, keys in low_only.items():
        if g not in groups:
            for xy in keys:
                pivotal[xy].append(("sole_low_cell_for_absent_group", g))
    windows = tuple((xy, job, near.get(xy), tuple(uses[xy]), tuple(pivotal[xy]))
                    for xy, job in jobs.items())
    return dict(decision=effect["decision"], windows=windows, unpaid=tuple(missing),
                routes=tuple(rows), services=book.services,
                zero_packets=tuple(r.index for r in book.rows if not r.packets),
                order_effect=effect, paid=paid,
                clocks=(bind[6], qualification[6], qualified_ns, qualification[8]))
