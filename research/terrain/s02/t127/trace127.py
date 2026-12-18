"""Private T127 source delta, for a separately admitted cold owner only.

No device import, data copy, launch capability, signer or output channel here.
Only explicit call sites in splice127.diff may drain, after their original fence.
"""
from time import monotonic_ns as clock


class Tape127:
    def __init__(self, torch, cp):
        self.t, self.cp = torch, cp
        self.ptr = int(torch.cuda.current_stream(0).cuda_stream)
        self.epoch = None
        self.order = None
        self.serial = 0
        self.events = []
        self.ready = []

    def begin(self, b):
        if self.events or self.ready:
            raise ValueError("T127 uncollected page")
        self.epoch = (b.generation, b.index, b.source, b.cloud_sha, b.previous_version)
        self.order = None

    def _stream(self):
        stream = self.t.cuda.current_stream(0)
        if not (self.t.cuda.current_device() == self.cp.cuda.runtime.getDevice() == 0
                and int(stream.cuda_stream) == self.ptr == int(self.cp.cuda.get_current_stream().ptr)):
            raise ValueError("T127 wrong stream or device")
        return stream

    def _address(self, a):
        if isinstance(a, self.cp.ndarray) and a.device.id == 0:
            p = a.data
            return ("cp", int(p.ptr), int(p.mem.ptr), int(p.mem.size),
                    a.dtype.str, tuple(a.shape), tuple(a.strides))
        if isinstance(a, self.t.Tensor) and a.is_cuda and a.device.index == 0:
            s = a.untyped_storage()
            return ("torch", int(a.data_ptr()), int(s.data_ptr()), int(s.nbytes()),
                    str(a.dtype), tuple(a.shape), tuple(i*a.element_size() for i in a.stride()))
        raise ValueError("T127 expected device array")

    def mark(self, tag, *buffers, key=()):
        # Leave only integers, names, shapes and the event. No borrowed tensor survives.
        start = clock()
        stream = self._stream()
        stamps = tuple((name, self._address(a)) for name, a in buffers)
        event = self.t.cuda.Event(enable_timing=True)
        before = clock()
        event.record(stream)
        recorded = clock()
        self.events.append((event, (self.serial, tag, key, start, before, recorded, stamps)))
        self.serial += 1

    def host(self, tag, start, end, key=()):
        self.ready.append(("host", self.epoch, self.order, tag, key, start, end))

    def after_sync(self, label, entered, returned):
        # No query/synchronize/wait/copy here. All pending records precede the
        # original device-wide sync that has just returned. No cross-fence subtraction.
        begin = clock()
        self._stream()
        rows = ()
        if self.events:
            first = self.events[0][0]
            rows = tuple((info, 0.0 if e is first else float(first.elapsed_time(e)))
                         for e, info in self.events)
            self.events.clear()
            del first
        self.ready.append(("fence", self.epoch, self.order, self.ptr, label,
                           entered, returned, begin, clock(), rows))

    def take(self):
        # Called once BEFORE serializing an already required exchange. No extra RPC.
        batch = tuple(self.ready)
        self.ready.clear()
        return batch
