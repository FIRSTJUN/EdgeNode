"""새 원본 도착 뒤 다음 직렬 검증을 깨운다. 검증·허가는 기존 plan 소유다."""


class SourceReadyWakeup:
    def __init__(self,node,run,waiting):
        self.run=run;self.waiting=waiting;self.last_source=None
        self.last_sources={}
        self.requests=0;self.executions=0
        self.admission=None
        self.guard=node.create_guard_condition(self.execute)

    def bind_admission(self,admission):
        if self.admission is not None:
            raise RuntimeError('Source-ready admission is already bound')
        group=self.guard.callback_group
        if (getattr(group,'admission',None) is not admission or
                getattr(group,'rpc',True)):
            raise RuntimeError(
                'Source-ready guard must use ordinary serialized admission')
        admission.register_source_ready(self.guard)
        self.admission=admission

    def notify(self,source_ns,channel='original'):
        if (not self.waiting() or type(source_ns)is not int or source_ns<=0
                or not isinstance(channel,str) or not channel
                or source_ns<=self.last_sources.get(channel,0)):
            return False
        self.last_sources[channel]=source_ns
        if channel=='original':self.last_source=source_ns
        self.requests+=1
        if self.admission is not None:
            self.admission.reserve_source_ready(self.guard)
        self.guard.trigger()
        return True

    def execute(self):
        # 도착 callback에서 plan을 재귀 호출하지 않는다. 같은 직렬 그룹에서
        # 최신 원본 drain·기존 source 예산·전체 안전 검사를 다시 실행한다.
        if self.waiting():
            self.executions+=1
            return self.run()

    def snapshot(self):
        value=dict(requests=self.requests,executions=self.executions,
                    last_original_source_ns=self.last_source,
                    source_or_safety_deadlines_changed=False)
        other={key:source for key,source in self.last_sources.items()
               if key!='original'}
        if other:value['last_validation_sources_ns']=other
        return value
