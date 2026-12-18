"""I148. Pure, separate numerical services and their byte-only clients.

Each service is constructed in its own independently bound interpreter. The
supervisor authenticates and bounds the channels before any decode. No pickle,
physical credentials, inter-service handles or access to the peer's state.
"""
import json
from research.terrain.s02.t125 import blind125 as D
from research.terrain.s02.t119 import contract119 as C


def need(ok, msg):
    if not ok:
        raise ValueError('I148 projection: ' + msg)


def _encoded(fields):
    run, root, end, low, *tail = fields
    layers, scores = tail[:-1], tail[-1]
    need(len(layers) == 6 and all(type(v) is frozenset for v in layers),
         'six post-score layers required')
    return D.wire((run, root, end, low, *(D.ordered(v) for v in layers),
                   tuple(scores.items())))


def _fields(data):
    need(type(data) is bytes, 'nonliteral projection')
    # JSON arrays only. An ordered array of pairs is essential for world XY keys.
    row = D._tuples(json.loads(data.decode('ascii')))
    need(type(row) is tuple and len(row) == 11, 'field count')
    layers = tuple(frozenset(v) for v in row[4:10])
    pairs = row[10]
    scores = dict(pairs)
    need(tuple(scores.items()) == pairs, 'lost/duplicate vector')
    for xy, vector in pairs:
        C.xy(xy)
        C.channel119(vector)
    fields = (*row[:4], *layers, scores)
    need(_encoded(fields) == data, 'layer order, duplicate, or noncanonical scalar')
    return fields


class _Once:
    def __init__(self):
        self.index = 0

    def _take(self):
        i, self.index = self.index, -1
        need(i in (0, 1), 'spent, terminal or reentrant')
        return i


class _Before(_Once):
    def __init__(self, worker):
        super().__init__()
        self.worker = worker

    def exchange(self, raw):
        i = self._take()
        offer = D.decode125(raw, inventory=False)
        need(offer.i == i, 'foreign blind page')
        book = self.worker.collect(offer)
        # The external custodian must independently retain the full source
        # inventory and trail at this boundary, before originals is queried.
        need(self.worker.owners[i][-1] is book, 'unretained origin')
        result = D.wire(book)
        self.index = i + 1
        return result


class _After(_Once):
    def __init__(self, worker):
        super().__init__()
        self.worker = worker

    def exchange(self, raw):
        i = self._take()
        fields = _fields(raw)
        need(fields[2] == (i+1)*D.T, 'foreign projection')
        result = self.worker.offer(*fields)
        need(type(result) is bytes, 'nonliteral proposal')
        self.index = i + 1
        return result


def _closure(S, G, R, B, I):
    need(S.DT == D.T == C.T == I.T == B.TICK and S.P.geometry is R.geometry
         is S.B.geometry and S.V.Planner is B.Planner and S.B.trace is B.trace
         and S.P.READER_REVISION == 'N100/1.world-closed'
         and callable(G.serial), 'mixed closure')
    return D, C, S, G, R, B, I


def before148(S, G, R, B, I, *, pulse):
    d, *args = _closure(S, G, R, B, I)
    return _Before(d.Enumerator125(*args, pulse=pulse))


def after148(S, G, R, B, I, *, pulse):
    from research.navigation.s02.n137.math137 import Offer137
    from research.theory.s02.a110 import compare110 as A
    return _After(Offer137(*_closure(S, G, R, B, I), A, pulse=pulse))


class BlindClient(_Once):
    def __init__(self, channel):
        super().__init__()
        self.channel = channel

    def collect(self, offer):
        i = self._take()
        need(type(offer) is D.Blind125 and offer.i == i, 'wrong blind message')
        raw = self.channel.exchange(D.wire(offer))
        book = D.decode125(raw, inventory=True)
        need(book.blind_sha == D.pin(offer), 'different blind parent')
        self.index = i + 1
        return book


class MathClient(_Once):
    def __init__(self, channel):
        super().__init__()
        self.channel = channel

    def offer(self, *fields):
        i = self._take()
        need(len(fields) == 11 and fields[2] == (i+1)*D.T, 'projection time')
        result = self.channel.exchange(_encoded(fields))
        need(type(result) is bytes and len(result) > 8, 'missing proposal')
        self.index = i + 1
        return result
