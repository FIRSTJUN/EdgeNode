"""명시적 D 시각 진단. 원본 메시지·판정·시각·발행자를 변경하지 않는다."""
import json
from copy import deepcopy
from dataclasses import asdict
import queue
import re
import threading
import time
from pathlib import Path

_SOURCE=re.compile(r'"source_stamp_ns"\s*:\s*(\d+)')


class PublisherTrace:
    def __init__(self,publisher,trace,label):self.publisher=publisher;self.trace=trace;self.label=label
    def __getattr__(self,name):return getattr(self.publisher,name)
    def publish(self,message):
        value=getattr(message,'data',None)
        details=dict(value=value)if isinstance(value,(float,int,bool))else dict(payload_characters=len(value))if isinstance(value,str)else dict(points=len(message.poses))if hasattr(message,'poses')else{}
        if (isinstance(value,(float,int))and value<=0.)or(hasattr(message,'poses')and not message.poses):
            # 정지 명령은 진단용 시각·메타데이터 조회보다 먼저 전달한다.
            began=time.monotonic_ns()
            result=self.publisher.publish(message)
            self.trace.mark(self.label+'_immediate_end',publish_began_monotonic_ns=began,**details)
            return result
        self.trace.mark(self.label+'_begin',**details)
        try:return self.publisher.publish(message)
        finally:self.trace.mark(self.label+'_end')


class TimingTrace:
    def __init__(self,node,filename):
        path=Path(filename)
        if not path.is_absolute():raise ValueError('D_TIMING_TRACE_ABSOLUTE_PATH_REQUIRED')
        self.node=node;self.path=str(path);self.stream=path.open('x');self.queue=queue.SimpleQueue()
        self.error=None;self.closed=False;self.local=threading.local();self.thread=threading.Thread(target=self._write,daemon=True)
        self.thread.start();self.mark('trace_open')
    def mark(self,event,**details):
        if self.closed:return
        node=self.node;guard=getattr(node,'sensor_guard',None);matched=getattr(guard,'matched',None)
        traffic=getattr(node,'traffic',{});planner=getattr(node,'avoidance_planner',None)
        self.queue.put(dict(event=event,monotonic_ns=time.monotonic_ns(),wall_ns=time.time_ns(),
            ros_ns=node.get_clock().now().nanoseconds,thread_id=threading.get_ident(),
            call_stack=list(getattr(self.local,'stack',())),
            matched_source_ns=matched[0].get('source_stamp_ns')if matched else None,
            traffic_source_ns=traffic.get('source_stamp_ns'),pose_source_ns=getattr(node,'latest_pose_stamp_ns',None),
            stage=getattr(planner,'state',None),dynamic_active=getattr(planner,'dynamic',None)is not None,**details))
    def _write(self):
        try:
            while True:
                row=self.queue.get()
                if row is None:break
                self.stream.write(json.dumps(row,separators=(',',':'))+'\n')
                if self.queue.empty():self.stream.flush()
        except Exception as error:self.error=repr(error)
        finally:self.stream.close()
    def close(self):
        if self.closed:return
        self.mark('trace_close');self.closed=True;self.queue.put(None);self.thread.join(timeout=5.)
        if self.thread.is_alive():raise RuntimeError('D_TIMING_TRACE_CLOSE_INCOMPLETE')
    def wrap(self,label,method):
        def call(*args,**kwargs):
            stack=getattr(self.local,'stack',None)
            if stack is None:stack=[];self.local.stack=stack
            stack.append(label)
            self.mark(label+'_begin')
            try:return method(*args,**kwargs)
            finally:
                self.mark(label+'_end');stack.pop()
        return call
    def frame_callback(self,method):
        def receive(message):
            payload=message.data
            if '"wire_encoding"' in payload:
                from .snapshot_wire import decode_snapshot
                try:payload=decode_snapshot(payload)
                except (ValueError,TypeError,KeyError,UnicodeError):payload=''
            found=_SOURCE.search(payload);source=int(found[1])if found else None
            self.mark('frame_callback_begin',message_source_ns=source,payload_characters=len(message.data))
            try:return method(message)
            finally:self.mark('frame_callback_end',message_source_ns=source)
        return receive
    def reason(self,method):
        def check(now_ns):
            result=method(now_ns)
            if result:self.mark('sensor_reason',reason=result,checked_ros_ns=now_ns)
            return result
        return check
    def admission_prediction(self,points,pose,speed,tracks,body,options,result):
        # 실패한 제안은 발행 경로에서 제거되므로 정확한 입력을 별도로 보존한다.
        # 원본 source·공분산·경로를 복사하며 재판정/허가에는 사용하지 않는다.
        self.mark('admission_prediction_snapshot',prediction=deepcopy(dict(
            points=points,pose=pose,speed_kmh=speed,tracks=tracks,
            body=asdict(body),options=options,result=result)))
    def install_publishers(self):
        for name in ('local_path_pub','target_speed_pub','avoidance_debug_pub','diagnostics_pub','fsm_state_pub','drive_status_pub'):
            publisher=getattr(self.node,name,None)
            if publisher is not None:setattr(self.node,name,PublisherTrace(publisher,self,'publish_'+name))
    def install_methods(self):
        node=self.node
        node.avoidance_planner.admission_prediction_observer=self.admission_prediction
        node.avoidance_planner.live_prediction_failure_observer=self.live_prediction_failure
        node.sensor_frame_callback=self.frame_callback(node.sensor_frame_callback)
        node.sensor_reason=self.reason(node.sensor_reason)
        node.plan_with_deadline=self.wrap('planning_callback',node.plan_with_deadline)
        for owner,name,label in [(node.avoidance_planner,'plan','avoidance'),
            (node.avoidance_planner.normal_guard,'plan','retained_normal'),
            (node.speed_planner,'plan','speed'),(node,'stop_for_sensor','sensor_stop')]:
            setattr(owner,name,self.wrap(label,getattr(owner,name)))

    def live_prediction_failure(self,points,pose,speed,tracks,body,options,result):
        # Only a failed active prediction is copied; no per-frame full-state
        # capture. Preserve the exact now/speed/source used by the decision.
        self.mark('live_prediction_failure_snapshot',prediction=deepcopy(dict(
            points=points,pose=pose,speed_kmh=speed,tracks=tracks,
            body=asdict(body),options=options,result=result)))
