"""Pair fresh original rear evidence to traffic time without renewing it.

Only one actual frame per physical sensor is selected. Repeated heartbeat
delivery cannot extend a frame's life, and tracker resets discard history.
Within the unchanged 200 ms traffic-correlation window, prefer a frame which
retains the caller's active-source reserve, then minimize its distance from
the tracking epoch.  The older tracking clock remains independently gated.
"""
import threading

class RearHistory:
    def __init__(self):
        self.frames={}
        self.session=None
        self.lock=threading.RLock()

    def update(self,rows,now_ns,session):
        with self.lock:return self._update(rows,now_ns,session)

    def _update(self,rows,now_ns,session):
        if session != self.session:
            self.frames.clear()
            self.session=session
        for row in rows:
            source=row['ray'].source_ns
            if -.05<=(now_ns-source)/1e9<=.6:
                self.frames[(row['name'],source)]=row
        self.frames={key:row for key,row in self.frames.items()
            if -.05<=(now_ns-key[1])/1e9<=.6}

    def select(self,source_ns,now_ns,session,*,minimum_remaining_s=0.,
            maximum_age_s=.6):
        with self.lock:return self._select(source_ns,now_ns,session,
            minimum_remaining_s,maximum_age_s)

    def _select(self,source_ns,now_ns,session,minimum_remaining_s,
            maximum_age_s):
        if session != self.session or type(source_ns) is not int:
            return []
        selected={}
        for (name,stamp),row in self.frames.items():
            if not -.05<=(now_ns-stamp)/1e9<=.6 or abs(stamp-source_ns)>200_000_000:
                continue
            # Every candidate already passed the unchanged symmetric 200 ms
            # correlation and 0.6 s freshness gates above.  First prefer a
            # real epoch which retains the existing active-source reserve;
            # among equally live epochs choose the closest physical time to
            # the tracking observation.  This avoids both an old commit epoch
            # and a spatially displaced merely-newest epoch.  It changes no
            # clock and admits no frame outside either original bound.
            remaining=maximum_age_s-max(0.,(now_ns-stamp)/1e9)
            active=remaining>=minimum_remaining_s
            priority=(not active,abs(stamp-source_ns),-stamp)
            if name not in selected or priority<selected[name][0]:
                selected[name]=(priority,row)
        return [selected[name][1] for name in sorted(selected)]
