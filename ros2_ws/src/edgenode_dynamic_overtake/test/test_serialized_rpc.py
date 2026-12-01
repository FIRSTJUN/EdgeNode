import threading
import time

from edgenode_dynamic_overtake.serialized_rpc import (
    SerializedAdmission, SerializedGroup, install)


class Entity:
    pass


def test_rpc_reservation_waits_for_current_callback_and_blocks_new_state_work():
    admission=SerializedAdmission();ordinary=SerializedGroup(admission)
    rpc=SerializedGroup(admission,rpc=True);a=Entity();b=Entity();request=Entity()
    ordinary.add_entity(a);ordinary.add_entity(b);rpc.add_entity(request)
    assert ordinary.beginning_execution(a)
    entered=threading.Event();release=threading.Event()
    def serve():
        assert rpc.beginning_execution(request);entered.set()
        assert release.wait(2.);rpc.ending_execution(request)
    worker=threading.Thread(target=serve);worker.start()
    try:
        end=time.monotonic()+2.
        while not admission.snapshot()['rpc_waiting'] and time.monotonic()<end:
            time.sleep(.001)
        assert admission.snapshot()['rpc_waiting']==1
        assert not entered.is_set() and not ordinary.can_execute(b)
        ordinary.ending_execution(a);assert entered.wait(2.)
        assert not ordinary.beginning_execution(b)
        release.set();worker.join(2.);assert not worker.is_alive()
        assert ordinary.beginning_execution(b);ordinary.ending_execution(b)
        assert admission.snapshot()['rpc_callbacks']==1
    finally:
        release.set();worker.join(2.)


def test_source_ready_reservation_rejects_prequeued_timer_until_guard_begins():
    admission=SerializedAdmission();ordinary=SerializedGroup(admission)
    timer=Entity();guard=Entity()
    ordinary.add_entity(timer);ordinary.add_entity(guard)
    admission.register_source_ready(guard)
    assert ordinary.can_execute(timer)
    admission.reserve_source_ready(guard)
    admission.reserve_source_ready(guard)
    # The executor may have selected the timer before the source notification.
    # Recheck at the actual start boundary so that stale periodic work yields.
    assert not ordinary.beginning_execution(timer)
    assert ordinary.can_execute(guard)
    assert ordinary.beginning_execution(guard)
    snapshot=admission.snapshot()
    assert not snapshot['source_ready_pending']
    assert snapshot['source_ready_reservations']==1
    assert snapshot['source_ready_callbacks']==1
    ordinary.ending_execution(guard)
    assert ordinary.beginning_execution(timer)
    ordinary.ending_execution(timer)


def test_rpc_reservation_precedes_source_ready_then_timer():
    admission=SerializedAdmission();ordinary=SerializedGroup(admission)
    rpc=SerializedGroup(admission,rpc=True)
    current=Entity();timer=Entity();guard=Entity();request=Entity()
    for entity in (current,timer,guard):ordinary.add_entity(entity)
    rpc.add_entity(request);admission.register_source_ready(guard)
    assert ordinary.beginning_execution(current)
    admission.reserve_source_ready(guard)
    rpc_entered=threading.Event();rpc_release=threading.Event()
    def serve():
        assert rpc.beginning_execution(request);rpc_entered.set()
        assert rpc_release.wait(2.);rpc.ending_execution(request)
    worker=threading.Thread(target=serve);worker.start()
    try:
        end=time.monotonic()+2.
        while not admission.snapshot()['rpc_waiting'] and time.monotonic()<end:
            time.sleep(.001)
        assert admission.snapshot()['rpc_waiting']==1
        ordinary.ending_execution(current);assert rpc_entered.wait(2.)
        assert not ordinary.beginning_execution(guard)
        assert not ordinary.beginning_execution(timer)
        rpc_release.set();worker.join(2.);assert not worker.is_alive()
        assert ordinary.beginning_execution(guard)
        ordinary.ending_execution(guard)
        assert ordinary.beginning_execution(timer)
        ordinary.ending_execution(timer)
    finally:
        rpc_release.set();worker.join(2.)


def test_live_two_worker_executor_services_rpc_without_overlapping_state():
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
    from std_srvs.srv import Trigger
    context=Context();context.init(domain_id=112)
    server=Node('d84_serialized_rpc_test',context=context)
    client=Node('d84_serialized_rpc_test_client',context=context)
    active=0;maximum=0;ticks=0;responses=0;lock=threading.Lock()
    def enter():
        nonlocal active,maximum
        with lock:active+=1;maximum=max(maximum,active)
    def leave():
        nonlocal active
        with lock:active-=1
    def tick():
        nonlocal ticks
        enter()
        try:time.sleep(.005);ticks+=1
        finally:leave()
    def serve(request,response):
        nonlocal responses
        enter()
        try:responses+=1;response.success=True;return response
        finally:leave()
    timer=server.create_timer(.001,tick)
    watchdog=server.create_timer(.02,tick)
    server.sensor_watchdog_timer=watchdog
    service=server.create_service(Trigger,'/d84_serialized_rpc_test',serve)
    admission=install(server)
    assert timer.callback_group.admission is admission
    assert not timer.callback_group.rpc
    assert watchdog.callback_group.rpc and service.callback_group.rpc
    assert all(s.callback_group.rpc for s in server.services)
    executor=MultiThreadedExecutor(num_threads=2,context=context)
    client_executor=SingleThreadedExecutor(context=context)
    executor.add_node(server);worker=threading.Thread(target=executor.spin)
    cli=client.create_client(Trigger,'/d84_serialized_rpc_test');worker.start()
    try:
        assert cli.wait_for_service(timeout_sec=3.)
        for _ in range(8):
            future=cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(client,future,executor=client_executor,
                                           timeout_sec=2.)
            assert future.done() and future.result().success
        assert ticks>0 and responses==8 and maximum==1 and active<=1
        assert admission.snapshot()['rpc_callbacks']>=8
    finally:
        executor.shutdown(timeout_sec=3.);worker.join(3.)
        client_executor.shutdown(timeout_sec=3.)
        client.destroy_node();server.destroy_node();context.shutdown()
