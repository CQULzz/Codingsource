"""Receiver domain ONLY. Authentication and original transactions are external."""
import json
from hashlib import sha256
from research.terrain.s02.t128.receive128 import Receiver128, need
from research.terrain.s02.t125.custody125 import Reply122


class Receiver148:
    def __init__(self, scope106, grant_sha, allocation, closure_ref, *, transact, archive):
        need(callable(archive), 'no independent index archive')
        self._store = archive
        self._receiver = Receiver128(scope106, grant_sha, allocation, closure_ref,
                                     reply_type=Reply122, transact=transact)
        self._busy = False

    def _take(self):
        need(not self._busy, 'receiver spent')
        self._busy = True

    def exchange(self, packet, data):
        self._take()
        reply = self._receiver.exchange(packet, data)
        self._busy = False
        return reply

    def record(self, i, key, raw):
        self._take()
        need(type(raw) is bytes and raw.endswith(b'\n') and
             sha256(raw).hexdigest() == key, 'wrong P115 record bytes')
        row = json.loads(raw.decode('utf-8'))
        need(type(row) is dict and type(i) is int and i == row['i'], 'archive slot')
        ref = self._receiver.record128(row, key)
        ack = self._store('record128', ref)
        need(ack is True, 'independent record index missing')
        self._busy = False
        return ack

    def retire(self, i, record_sha, page_id, application_tail, done):
        self._take()
        row = self._receiver.retire128(i, record_sha, page_id, application_tail, done)
        ack = self._store('retire128', row)
        need(ack is True, 'independent retirement index missing')
        self._busy = False
        return ack

    def prefix(self):
        # Local receiver-side failure evidence only. Not a retry mechanism.
        return self._receiver.prefix128()
