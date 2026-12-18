"""Trusted receiver-side wire extension only. No device, signer, payment or policy code.

A separately admitted handler owns the one original transaction and the durable
failure prefix. Never send the logical projection to a legacy byte-level endpoint.
"""
from hashlib import sha256
from math import isfinite
from time import monotonic_ns
from typing import NamedTuple
import json


TIMED = "BV/T127/timed/1"
BASE = "BV/T125/P106-ordered-HT8/1"
ADMIT = "65ea0baaa3cae4a822310e28de176f8a0ba21540940e5e5d397c821a0739ee73"
JOIN = "447d6b915ed00c3d9364bca16a1a1d5c7247304d73e9f77d72689376294b8e4d"


def need(ok, reason):
    if not ok:
        raise ValueError("T128 " + reason)


def pin(x):
    need(type(x) is str and len(x) == 64 and x != "0"*64
         and all(c in "0123456789abcdef" for c in x), "reference")
    return x


def clock(*times):
    need(all(type(t) is int and t > 0 for t in times)
         and all(a <= b for a, b in zip(times, times[1:])), "clock order")


def wire(x):
    return json.dumps(x, sort_keys=True, separators=(",", ":"), ensure_ascii=True,
                      allow_nan=False).encode("ascii")


def arrays(x):
    if type(x) is list:
        return tuple(map(arrays, x))
    if type(x) is dict:
        return {k: arrays(v) for k, v in x.items()}
    return x


class View128(NamedTuple):
    core: tuple           # T125 semantic view only, never a request for signature
    extra: tuple          # raw decoded timing lanes, including all address snapshots
    spans: tuple          # compact projection in carrier order
    request: str          # digest of the original ten-field bytes


def _decode(raw, blob):
    need(type(raw) is type(blob) is bytes, "raw bytes")
    msg = json.loads(raw.decode("ascii"))
    need(type(msg) is list and len(msg) == 10 and msg[:2] == [TIMED, BASE]
         and wire(msg) == raw, "protocol or noncanonical literal")
    core = arrays(msg[1:9])
    need(type(core[2]) is int and type(core[4]) is str and type(core[5]) is tuple
         and type(core[6]) is int and core[6] == len(blob)
         and core[7] == sha256(blob).hexdigest() and type(msg[9]) is list, "envelope")
    return core, arrays(msg[9])


BUFFERS = {
    "columns.begin": (), "columns.return": ("storage","xyz","origins","beam","offset_ns",
                                             "firing_ns","distance"),
    "map.begin": ("world","optics","local_target"),
    "map.return": ("map","counts","local_origins","normal"),
    "context.begin": ("ground","observed"), "dlpack.begin": ("producer",),
    "dlpack.view": ("consumer",), "dlpack.parent": ("parent",),
    "install.begin": (), "crop.begin": ("parent",), "crop.return": ("batch",),
    "logits.begin": ("operand",), "logits.return": ("logits",),
    "softmax.return": ("classes",), "select.return": ("scores",),
}


# Timings are keyed by where Tape127.take() first drains each kind. For
# instance, crop clocks arrive AFTER the operand readback. This is not a
# global chronological sort of host times or a join on outer RPC kind alone.
class _Tape:
    def __init__(self):
        self.serial = 0
        self.stream = None
        self.last_mark = 0

    def project(self, extra, expected, epoch, order, received, now):
        need(len(extra) == len(expected), "timing coverage")
        spans = []
        for item, spec in zip(extra, expected, strict=True):
            tag, key, names = spec
            need(wire(item[1:3]) == wire((epoch, order)), "foreign epoch or order")
            if names is None:
                kind, _, _, actual, batch, start, end = item
                need(kind == "host" and actual == tag and wire(batch) == wire(key), "host key")
                clock(received, start, end, now)
                spans.append((tag, key, start, end, ()))
                continue
            kind, _, _, ptr, actual, enter, returned, read, until, rows = item
            need(kind == "fence" and actual == tag and type(ptr) is int and ptr >= 0
                 and type(rows) is tuple and len(rows) == len(names), "fence or missing marks")
            if self.stream is None:
                self.stream = ptr
            need(self.stream == ptr, "changed stream")
            clock(received, enter, returned, read, until, now)
            marks = []
            for (mark, ms), name in zip(rows, names, strict=True):
                no, stage, batch, a, b, c, buffers = mark
                need(type(no) is int and no == self.serial and name == stage
                     and wire(batch) == wire(key) and type(buffers) is tuple
                     and type(ms) is float and isfinite(ms) and ms >= 0
                     and (ms >= marks[-1][-1] if marks else ms == 0.), "mark order")
                clock(max(received, self.last_mark), a, b, c, enter)
                labels = tuple(k for k, addr in buffers)
                if name == "install.return":
                    need(len(labels) == len(set(labels)) == 129, "state addresses")
                elif name == "context.return":
                    need(labels in (("support",), ("support", "tensor")), "context addresses")
                    self.has_tensor = len(labels) == 2
                else:
                    need(labels == BUFFERS[name], "buffer roles")
                for _, addr in buffers:
                    fmt, p, base, size, dtype, shape, stride = addr
                    need(fmt in ("cp", "torch") and type(dtype) is str
                         and all(type(i) is int and i > 0 for i in (p, base, size))
                         and base <= p < base + size and len(shape) == len(stride),
                         "incomplete storage description")
                self.serial += 1
                self.last_mark = c
                marks.append((no, name, a, b, c, ms))
            # enter/returned are original synchronization brackets. ms is
            # relative only to this fence's first mark, even on a common stream.
            spans.append((tag, key, enter, returned, tuple(marks)))
        return tuple(spans)


def host(tag, key=()):
    return tag, key, None


def fence(tag, names=(), key=()):
    return tag, key, names


class Receiver128:
    """Install once as owner.outside. Public method exchange matches P115 exactly.
    No failure can reopen an ordinal. T125 still validates its complete journal.
    """
    def __init__(self, scope106, grant_sha, allocation, closure_ref, *, reply_type, transact):
        need(type(allocation) is int and 0 < allocation <= 58081 and callable(transact),
             "allocation or external transaction")
        self.s, self.once, self.reply = scope106, transact, reply_type
        self.closure = pin(closure_ref)
        self.before = self.cap = allocation
        self.previous = pin(grant_sha)
        self.app = ("BV-native-world4cm-row-HT8/1", 0, scope106.run, grant_sha,
                    scope106.session, allocation, 3)
        self.used = {grant_sha, pin(scope106.session)}
        self.n = self.seq = self.confirmed_marks = 0
        self.phase, self.busy = "admission", False
        self.i = -1
        self.tape = _Tape()
        self.parent = self.prior = self.last_commit = None
        self.loaded = self.load_event = self.student = None
        self.state = scope106.pristine
        self.epoch = self.order = self.pending = None
        self.received = None
        self.index = {}
        self.carriers = []
        self.pages = []

    def exchange(self, packet, data):
        need(not self.busy and self.phase not in ("closed", "recorded"), "spent or busy")
        self.busy = True                 # permanently closed on any exceptional path
        now = monotonic_ns()
        request = sha256(packet).hexdigest()
        self.pending = (self.n, request)
        core, extra = _decode(packet, data)
        _, scope, n, prev, kind, x, _, _ = core
        need(wire(scope) == wire(self.s) and n == self.n and prev == self.previous,
             "ordinal, parent or scope")
        label = x[3] if kind == "record" else kind
        expected = self._expect(kind, x, label)
        spans = self.tape.project(extra, expected, self.epoch, self.order, self.received, now)
        if kind == "layer" and x[3] == "elevation_map":
            self.sync = spans[0][3]
            clock(self.sync, x[5], x[6], now)
        if kind in ("qualification", "final"):
            clock(x[6], spans[0][2], spans[0][3], now)
        if kind == "record" and label == "timed":
            _, start, submitted, end, _ = x[5]
            clock(spans[0][3], start, submitted, end, x[4], now)
            need(spans[1][2:4] == (submitted, end), "different original fence")
        if kind == "record" and label == "loaded":
            clock(x[5][0], x[5][1], spans[0][4][0][2], spans[0][2], x[5][2], x[4], now)
            need(spans[0][3] == x[5][2], "installation sync mismatch")
        view = View128(core, extra, spans, request)
        # ONE independently authenticated transaction. Never call exchange on
        # a stripped packet, alter a reply, invoke a grant or repeat a debit.
        reply = self.once(packet, data, view)
        end = monotonic_ns()
        need(type(reply) is self.reply and type(reply.ordinal) is int and reply.ordinal == n
             and reply.session == self.s.session and reply.previous == prev
             and reply.kind == kind and reply.request == request
             and pin(reply.original) not in self.used and type(reply.value) is tuple,
             "unbound reply")
        clock(now, reply.at_ns, end)
        loc = (n, request, reply.original)
        self._accepted(kind, label, x, reply, loc)
        if spans:
            self.carriers.append(loc)
        self.confirmed_marks = self.tape.serial
        self.used.add(reply.original)
        self.n += 1
        self.previous = reply.original
        self.pending = None
        self.busy = False
        return reply

    def _expect(self, kind, x, label):
        def at(p):
            need(self.phase == p, "expected " + p + ", got " + self.phase)
        if self.phase == "admission":
            need(kind == "admission" and self.n == 0 and wire(x[:2]) == wire((self.app, ADMIT)),
                 "missing native T125 admission inside T127")
        elif kind == "admission":
            raise ValueError("T128 repeated admission")
        elif kind == "join126":
            at("join")
            need(x[:3] == (JOIN, self.admission, self.app), "join anchor")
        elif kind == "bound":
            at("opening")
            need(x[2] == self.admission and x[7] == self.s.generation and x[9] == 0, "bound")
        elif kind == "paid":
            at("next")
            bound, src, old, _, receipt, order, prior = x
            i = self.i + 1
            need(i < 3 and x[0] == self.bound and receipt["i"] == order["index"] == i
                 and receipt["run_id"] == order["run_id"] == self.s.run
                 and receipt["parent_sha256"] == order["source_parent"] == self.stream
                 and old == self.parent and wire(prior) == wire(self.prior), "paid page parent")
            self.i = i
            self.index = {}
            self.carriers = []
            self.epoch = (self.s.generation, i, pin(src), pin(receipt["cloud_sha256"]), old)
            self.stream = pin(receipt["stream_sha256"])
            self.order = self.received = self.rid = self.debit = self.key = None
            self.warm = self.loaded is not None
            self.ops = []
            self.pos = 0
        elif kind == "intake":
            at("paid")
            b = x[2]
            need(x[0] == self.index["paid"][2] and b[:4] == (self.app, self.i, self.stream,
                 None if self.prior is None else self.prior[0])
                 and b[12] == tuple(self.s) and b[15] == self.state
                 and (b[12][8], b[1], b[13], b[7], b[14]) == self.epoch, "intake version")
            self.received = b[6][3]
            self.binding = b
        elif kind == "record":
            app, i, seq, _, _, v = x
            need(app == self.app and i == max(0, self.i) and type(seq) is int and seq == self.seq,
                 "record source")
            self.seq += 1
            if label == "timed":
                if v[0] == "fusion_context":
                    at("mapping")
                    self.phase = "fused"
                    return (fence("pre.fusion_context", ("columns.begin", "columns.return")),
                            fence("post.fusion_context", ("map.begin", "map.return",
                                                          "context.begin", "context.return")))
                at("forward")
                name, pos = self.key
                need(v[0] == name, "batch name")
                self.phase = "result"
                return (fence("pre."+name, ("crop.begin", "crop.return") if name == "ht" else (), self.key),
                        fence("post."+name, ("logits.begin", "logits.return",
                                              "softmax.return", "select.return"), self.key))
            if label == "freeze121":
                at("fused")
                need(wire(v[0]) == wire(self.binding) and v[7] == self.before, "foreign freeze")
                self.material, self.tensor = pin(v[1]), v[6]
                need((self.tensor is not None) == self.tape.has_tensor, "context parent")
                need(self.material != self.parent, "stale material")
                self.phase = "frozen"
                return () if self.tensor is None else (host("parent.readback"),)
            if label == "loaded":
                at("install")
                self.phase = "batches"
                return (fence("installed", ("install.begin", "install.return")),)
            if label == "operand":
                at("batches")
                name, pos = self.key = v[:2]
                count = v[2][0]
                need(type(pos) is int and type(count) is int and count > 0 and
                     ((name == "ht" and pos == self.pos and count == min(8, len(self.windows)-pos))
                      or (name == "near" and count == 1 and 0 <= pos < self.pos)), "foreign slice")
                self.group = self.windows[pos:pos+count]
                if name == "ht":
                    self.pos += count
                self.phase = "forward"
                return (host("operand.readback", self.key),)
            if label == "result":
                at("result")
                need(v[:2] == self.key, "foreign result")
                self.phase = "batches"
                return (host("result.readback", self.key),)
            if label == "export":
                at("batches")
                need(v[0] == self.rid and self.pos == len(self.windows) and v[6] == self.after,
                     "missing batch")
                self.token = pin(v[3])
                self.phase = "export"
                return (fence("publish"),) + (() if self.tensor is None else
                                               (host("parent.recheck_with_hash"),))
        elif kind == "layer" and x[3] == "elevation_map":
            at("frozen")
            need(x[:3] == (self.epoch[2], self.material, self.index["freeze121"][2]), "layer")
            self.phase = "layers"
            return (fence("material", () if self.tensor is None else
                          ("dlpack.begin", "dlpack.view", "dlpack.parent")),)
        elif kind == "map":
            at("layers")
            need(x[4:7] == (self.epoch[2], self.state, self.material)
                 and x[11] == self.sync and x[13] == self.tape.stream, "map fence")
        elif kind == "confirmed":
            at("observed")
            need(x[1:3] == (self.index["map"][2], self.material) and x[5:] ==
                 (self.binding[3], self.binding[14:]), "wrong confirmed parent")
        elif kind in ("request", "settle_order"):
            at("confirmed")
            terminal = self.i == 2
            need(x[1] == self.index["confirmed"][2] and x[10] is terminal
                 and (kind == "settle_order") == terminal and x[8] == self.before
                 and x[9] == self.before - len(x[7]) >= 0
                 and (not terminal or x[4:8] == ((),)*4)
                 and (not x[7] or self.tensor is not None), "order coverage")
            self.rid, self.windows, self.after = pin(x[2]), x[7], x[9]
            self.order = (self.material, self.rid)
        elif kind == "debit":
            at("charge")
            need(x == (self.payment, self.index["request"][2], self.rid,
                       self.before, self.after, self.windows), "different charge")
        elif kind == "asset" and x[0] == "student":
            at("cold")
            need(x[2] == self.debit, "load without payment")
        elif kind == "commit":
            at("export")
            need(x[1:6] == (self.index["request"][2], self.index["map"][2], self.debit,
                             self.student, self.load_event) and x[6] == tuple(self.ops)
                 and x[7:12] == (self.material, self.rid, self.token, self.index["export"][2], self.after)
                 and x[15:] == (self.tape.stream, self.warm, self.loaded, self.last_commit),
                 "foreign order, residency or prior commit")
        elif kind in ("qualification", "final"):
            at("committed")
            need((kind == "final") == (self.i == 2) and x[1:6] ==
                 (self.index["confirmed"][2], self.last_commit, self.material, self.token, self.rid)
                 and x[15] == self.debit and x[24:] == (self.cap-self.after, self.after),
                 "qualification version")
            return (host("qualification.local", (self.token, self.rid)),)
        elif kind == "projection":
            at("qualified")
            need(self.i < 2 and x[:4] == (self.evidence, self.token, self.material,
                                        self.last_commit), "projection")
        elif kind == "early_stop":
            at("projected")
            need(x[:2] == (self.evidence, self.token) and x[4] == self.i, "stop")
        return ()

    def _accepted(self, kind, label, x, r, loc):
        ref = r.original
        if kind == "admission":
            need(r.value[0] == self.s.session and r.value[2] == self.closure, "wrong cold closure")
            self.admission, self.phase = ref, "join"
        elif kind == "join126":
            self.phase = "opening"
        elif kind == "bound":
            self.bound, self.stream, self.phase = ref, x[8], "next"
        elif kind == "paid":
            p = r.value[0]
            need(p.source == self.epoch[2] and p.previous_version == self.parent, "unlinked intake")
            self.payment, self.phase = p.payment_ref, "paid"
        elif kind == "intake":
            self.phase = "mapping"
        elif kind == "map":
            self.state, self.phase = r.value[0], "observed"
        elif kind == "confirmed":
            self.phase = "confirmed"
        elif kind in ("request", "settle_order"):
            self.index["request"] = loc
            self.phase = "charge" if self.windows else "batches"
        elif kind == "debit":
            self.debit = ref
            self.phase = "batches" if self.warm else "cold"
        elif kind == "asset" and x[0] == "student":
            self.student, self.phase = ref, "install"
        elif kind == "record":
            if label == "loaded":
                self.load_event = ref
            elif label == "operand":
                self.operand = ref
            elif label == "timed" and x[5][0] != "fusion_context":
                self.timed = ref
            elif label == "result":
                self.ops.append((*self.key, self.group, self.operand, self.timed, ref))
            if label in ("freeze121", "export", "loaded"):
                self.index[label] = loc
        elif kind == "commit":
            load = r.value[2]
            if self.windows:
                need(pin(load) == (self.loaded if self.warm else load), "resident identity")
                self.loaded = load
            else:
                need(load is None and r.value[3] == () and self.debit is None, "phantom work")
            self.last_commit, self.phase = ref, "committed"
        elif kind in ("qualification", "final"):
            self.evidence, self.published, self.limit = ref, x[6], x[8]
            self.phase = "final" if kind == "final" else "qualified"
        elif kind == "projection":
            self.phase = "projected"
        elif kind == "early_stop":
            self.phase = "stopped"
        if kind in ("paid", "intake", "map", "confirmed", "book", "debit", "commit",
                    "qualification", "projection", "early_stop", "final"):
            self.index[kind] = loc

    def record128(self, record, key):
        """Inside owner.kept('record'), after its own verification of immutable bytes."""
        need(not self.busy and self.phase in ("projected", "stopped", "final"), "record order")
        self.busy = True
        mode = {"projected":"move", "stopped":"stop", "final":"settled"}[self.phase]
        need(record["answer"]["mode"] == mode and record["i"] == self.i
             and record["parent"] == (self.pages[-1][1] if self.pages else None)
             and record["stream"] == self.stream and record["source"] == self.epoch[2]
             and record["payment"] == self.payment and record["map"] == self.material
             and record["confirmed"] == self.index["confirmed"][2]
             and record["direction"] == self.token and record["commit"] == self.last_commit
             and record["evidence"] == self.evidence and record["published"] == self.published
             and record["application_tail"] == self.previous
             and tuple(record["charge"]) == (self.cap-self.before, self.cap-self.after, self.after),
             "P115 record belongs to a different transaction")
        qualified = record["qualified"]
        clock(self.published, qualified, monotonic_ns())
        need(qualified < self.limit == self.binding[6][4], "expired or changed bound")
        self.prior = (self.token, self.last_commit, self.evidence, qualified, self.limit)
        self.leaf, self.done, self.phase = pin(key), mode != "move", "recorded"
        self.busy = False
        return (self.i, self.leaf, self.epoch, self.order, self.prior)

    def retire128(self, i, record_sha, page_id, application_tail, done):
        """Inside owner.retired. Local index only; no issuing/confirming a payment."""
        need(not self.busy and self.phase == "recorded", "no P115 record")
        self.busy = True
        need(i == len(self.pages) == self.i and done is self.done and record_sha == self.leaf
             and application_tail == self.previous, "retirement link")
        row = (i, pin(page_id), record_sha, application_tail, self.epoch, self.order, self.prior,
               self.warm, len(self.windows), len(self.ops), tuple(self.index.items()),
               tuple(self.carriers))
        self.pages.append(row)
        self.parent, self.before = self.material, self.after
        self.phase = "closed" if done else "next"
        self.busy = False
        return row

    def prefix128(self):
        """Reference-only failure prefix. No flush, CUDA call or additional transaction."""
        return dict(phase=self.phase, next_ordinal=self.n, last_reply=self.previous,
                    pending=self.pending, last_confirmed_mark_count=self.confirmed_marks,
                    archived_pages=tuple(self.pages), slot=self.i, epoch=self.epoch,
                    order=self.order, received_refs=tuple(self.index.items()),
                    timed_carriers=tuple(self.carriers))


def project128(row, originals, *, next_paid=None):
    """Private, post-acceptance only. originals[loc] = (View128, blob, actual Reply122).
    Supply the next genuine payment location even if the subsequent map failed.
    Never use exchange to fill a missing location.
    """
    i, page, _, _, epoch, order, prior, warm, nwin, nops, table, carriers = row
    refs = dict(table)

    def get(loc, kind=None):
        view, blob, reply = originals[loc]
        need((view.core[2], view.request, reply.original) == loc
             and reply.request == view.request and reply.kind == view.core[4]
             and (kind is None or kind == reply.kind), "archive join")
        return view, blob, reply

    def spans():
        for loc in carriers:
            v = get(loc)[0]
            for raw, span in zip(v.extra, v.spans, strict=True):
                need(raw[1] == epoch and raw[2] in (None, order), "crossed carrier")
                yield loc, span

    kind = "final" if i == 2 else "qualification"
    q = get(refs[kind], kind)[0].core[5]
    need(prior[:3] == (q[4], q[2], refs[kind][2]) and order == (q[3], q[5]),
         "retired version")
    result = dict(slot=i, page=page, epoch=epoch, order=order, direction=q[4],
                  cold_load="loaded" in refs, resident_before=warm, windows=nwin,
                  calls=nops, timings=tuple(spans()), qualification_clock=(q[6], prior[3], q[8]),
                  removed=q[21], retained=q[22], dropped=q[23], readers=None)
    if i == 2:
        need(next_paid is None and not nwin and not nops, "work after settlement")
        return result

    from ..t125.blind125 import decode125
    from ..t127.readers127 import readers127
    book = decode125(get(refs["book"], "book")[1], inventory=True)
    freeze, export = (get(refs[k], "record")[0].core[5][5] for k in ("freeze121","export"))
    c, _, receipt = get(refs["commit"], "commit")
    link = None
    if next_paid is not None:
        v, _, r = get(next_paid, "paid")
        need("early_stop" not in refs and v.core[1] == c.core[1] and
             v.core[5][6] == prior and next_paid[0] > refs[kind][0], "foreign selection")
        link = (refs[kind][2], v.core[5], r.value)
    result["readers"] = readers127(book, freeze, export, q, commit_info=c.core[5],
                                   commit_value=receipt.value, qualified_ns=prior[3],
                                   payment_link=link)
    return result
