"""Join three original views without renewing a sensor's source or status.

The roof front and rear ROIs come from one HDL64 cloud and must have exactly
the same physical epoch. Main retains the certified 20 ms pairing tolerance.
"""


class SourceTriples:
    def __init__(self, tolerance_ns=20_000_000):
        self.tolerance_ns = tolerance_ns
        self.pending = {kind: {} for kind in ('main', 'roof', 'rear')}
        self.last = None

    def add(self, kind, envelope):
        source = envelope['status']['source_stamp_ns']
        if kind not in self.pending or type(source) is not int or source <= 0:
            raise ValueError('D original three-view source invalid')
        self.pending[kind][source] = envelope
        self.pending[kind] = dict(sorted(self.pending[kind].items())[-8:])

    def take(self):
        shared = self.pending['roof'].keys() & self.pending['rear'].keys()
        for source, main in sorted(self.pending['main'].items(), reverse=True):
            if self.last is not None and source <= self.last:
                continue
            near = min(shared, key=lambda stamp: (abs(stamp-source), -stamp), default=None)
            if near is None or abs(near-source) > self.tolerance_ns:
                continue
            roof, rear = self.pending['roof'][near], self.pending['rear'][near]
            self.last = source
            self.pending['main'] = {s: v for s, v in self.pending['main'].items() if s > source}
            for kind in ('roof', 'rear'):
                self.pending[kind] = {s: v for s, v in self.pending[kind].items() if s > near}
            return dict(main, d_roof_source_frame=roof, d_rear_source_frame=rear)
        return None
