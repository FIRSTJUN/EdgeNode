"""Pair original rear evidence to traffic time without renewing any source.

Only one actual frame per physical sensor is selected. Repeated heartbeat
delivery cannot extend a frame's life, and tracker resets discard history.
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

    def select(self,source_ns,now_ns,session):
        with self.lock:return self._select(source_ns,now_ns,session)

    def _select(self,source_ns,now_ns,session):
        if session != self.session or type(source_ns) is not int:
            return []
        selected={}
        for (name,stamp),row in self.frames.items():
            if not -.05<=(now_ns-stamp)/1e9<=.6 or abs(stamp-source_ns)>200_000_000:
                continue
            priority=(abs(stamp-source_ns),-stamp)
            if name not in selected or priority<selected[name][0]:
                selected[name]=(priority,row)
        return [selected[name][1] for name in sorted(selected)]
