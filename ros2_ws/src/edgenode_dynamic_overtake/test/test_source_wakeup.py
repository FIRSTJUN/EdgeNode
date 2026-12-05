import threading
import time
from types import SimpleNamespace
from edgenode_dynamic_overtake.source_wakeup import SourceReadyWakeup


def test_only_new_original_while_waiting_posts_a_callback_without_running_plan():
    events=[];waiting=[False];callbacks=[]
    def create(callback):
        callbacks.append(callback)
        return SimpleNamespace(trigger=lambda:events.append('posted'))
    wakeup=SourceReadyWakeup(SimpleNamespace(create_guard_condition=create),
                             lambda:events.append('validated'),lambda:waiting[0])
    assert not wakeup.notify(100) and events==[]
    waiting[0]=True
    for bad in (None,True,0,-1):assert not wakeup.notify(bad)
    assert wakeup.notify(100) and events==['posted']
    assert not wakeup.notify(100) and not wakeup.notify(99)
    callbacks[0]();assert events==['posted','validated']
    assert wakeup.notify(101)
    waiting[0]=False;callbacks[0]()
    assert events==['posted','validated','posted']
    assert wakeup.snapshot()==dict(requests=2,executions=1,last_original_source_ns=101,
                                  source_or_safety_deadlines_changed=False)


def test_rear_epoch_wakeup_has_an_independent_monotonic_watermark():
    events=[];callbacks=[]
    def create(callback):
        callbacks.append(callback)
        return SimpleNamespace(trigger=lambda:events.append('posted'))
    wakeup=SourceReadyWakeup(SimpleNamespace(create_guard_condition=create),
        lambda:events.append('validated'),lambda:True)
    assert wakeup.notify(100,channel='original')
    assert wakeup.notify(40,channel='rear')
    assert not wakeup.notify(39,channel='rear')
    assert wakeup.notify(101,channel='original')
    assert wakeup.snapshot()==dict(requests=3,executions=0,
        last_original_source_ns=101,source_or_safety_deadlines_changed=False,
        last_validation_sources_ns={'rear':40})


def test_recorded_fresh_frame_has_budget_before_periodic_retry_misses_it():
    from edgenode_dynamic_overtake.deadline import active_source_budget
    source=1795372974161000000
    drive=1795372955442389460
    callback_end=drive+round(18.916297036*1e9)
    periodic_begin=drive+round(18.92122572*1e9)
    budget=active_source_budget('active',.22,.4)
    assert budget==.4
    assert .6-(callback_end-source)/1e9>=budget
    assert .6-(periodic_begin-source)/1e9<budget


def test_real_guard_callback_uses_same_serialized_group_after_input_returns():
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from std_msgs.msg import String
    from edgenode_dynamic_overtake.serialized_rpc import install
    context=Context();context.init(domain_id=119)
    node=Node('d100_original_source_wakeup_test',context=context)
    events=[];waiting=[True];finished=threading.Event();errors=[]
    def run():
        assert events[-1]=='input_exit'
        events.append('full_validation');waiting[0]=False;finished.set()
    wakeup=SourceReadyWakeup(node,run,lambda:waiting[0])
    def receive(message):
        events.append('input_enter')
        wakeup.notify(int(message.data))
        assert events[-1]=='input_enter' # trigger는 재귀 실행이 아니다.
        time.sleep(.01)
        events.append('input_exit')
    sub=node.create_subscription(String,'/d100_wakeup_original',receive,1)
    pub=node.create_publisher(String,'/d100_wakeup_original',1)
    admission=install(node)
    wakeup.bind_admission(admission)
    assert wakeup.guard.callback_group is sub.callback_group
    assert wakeup.guard.callback_group.admission is admission
    executor=MultiThreadedExecutor(num_threads=2,context=context);executor.add_node(node)
    def spin():
        try:executor.spin()
        except BaseException as error:errors.append(error)
    worker=threading.Thread(target=spin);worker.start()
    try:
        end=time.monotonic()+3.
        while not pub.get_subscription_count() and time.monotonic()<end:time.sleep(.01)
        assert pub.get_subscription_count()==1
        pub.publish(String(data='123456789'))
        assert finished.wait(2.) and not errors
        assert events==['input_enter','input_exit','full_validation']
        assert wakeup.executions==1
    finally:
        executor.shutdown(timeout_sec=3.);worker.join(3.)
        node.destroy_node();context.shutdown()
