"""실제 D timer 등록으로 리셋 중간 메모리를 진단이 읽지 않는지 검사한다."""
import threading
import time
from types import SimpleNamespace


def test_runtime_timer_never_reads_normal_guard_halfway_through_reset(monkeypatch):
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
    from std_msgs.msg import String,Float32
    from nav_msgs.msg import Path
    from std_srvs.srv import Trigger
    from edgenode_normal_experiment.observation_memory import NormalObservationMemory
    from edgenode_dynamic_overtake.scene_memory import SceneMemory
    import edgenode_dynamic_overtake.node as module

    context=Context();context.init(domain_id=117)
    entered=threading.Event();release=threading.Event()
    reads=[];overlaps=[];errors=[]
    provider=lambda:{}

    def base_init(node):
        # 지도·검색 프로세스 없이 실제 D 생성자의 timer/group 등록을 사용한다.
        Node.__init__(node,'d100_runtime_reset_server',context=context,
            parameter_overrides=[Parameter('d_planning_callback_scheduling',
                                           value='serialized_priority_rpc')])
        node.avoidance_planner=SimpleNamespace(close=lambda:None,network=None,
                config=SimpleNamespace(avoid_speed_kmh=20.,observation_padding_m=.1),
                weights=None,body=None)
        node._route_result=None
        node.local_path_pub=node.create_publisher(Path,'/d100_reset_path',1)
        node.target_speed_pub=node.create_publisher(Float32,'/d100_reset_target',1)
        node.sensor_status_sub=node.create_subscription(String,'/d100_reset_input',lambda msg:None,1)
        def reset(request,response):
            # 보존된 A reset과 D reset의 실제 중간 메모리 형식을 재현한다.
            node.avoidance_planner.normal_guard.occupancy=NormalObservationMemory()
            entered.set()
            try:
                assert release.wait(3.)
            finally:
                node.avoidance_planner.normal_guard.occupancy=SceneMemory(provider)
            response.success=True
            return response
        node.create_service(Trigger,'/d100_runtime_reset',reset)

    def planner(*args,**kwargs):
        return SimpleNamespace(normal_guard=SimpleNamespace(occupancy=SceneMemory(provider)))

    def runtime(node):
        if entered.is_set() and not release.is_set():overlaps.append(True)
        # 실주행 준비 중 종료를 일으킨 실제 runtime 접근과 동일한 필드다.
        reads.append(type(node.avoidance_planner.normal_guard.occupancy.static).__name__)

    monkeypatch.setattr(module.Static20PlanningNode,'__init__',base_init)
    monkeypatch.setattr(module,'DynamicPlanner',planner)
    monkeypatch.setattr(module.DynamicPlanningNode,'runtime',runtime)
    node=module.DynamicPlanningNode()
    timer=next(t for t in node.timers if t.callback.__name__=='runtime')
    timer.timer_period_ns=1_000_000
    timer.reset()
    client=Node('d100_runtime_reset_client',context=context)
    cli=client.create_client(Trigger,'/d100_runtime_reset')
    executor=MultiThreadedExecutor(num_threads=2,context=context)
    client_executor=SingleThreadedExecutor(context=context)
    executor.add_node(node)
    def spin():
        try:executor.spin()
        except BaseException as error:errors.append(error)
    worker=threading.Thread(target=spin);worker.start()
    try:
        assert cli.wait_for_service(timeout_sec=3.)
        future=cli.call_async(Trigger.Request())
        assert entered.wait(2.)
        timer.reset()
        time.sleep(.05)
        assert not overlaps and not errors, (overlaps,errors)
        release.set()
        rclpy.spin_until_future_complete(client,future,executor=client_executor,timeout_sec=2.)
        assert future.done() and future.result().success
        end=time.monotonic()+1.
        while not reads and time.monotonic()<end:time.sleep(.01)
        assert reads and set(reads)=={'DStaticObservationMemory'} and not errors
    finally:
        release.set();executor.shutdown(timeout_sec=3.);worker.join(3.)
        client_executor.shutdown(timeout_sec=3.)
        client.destroy_node();Node.destroy_node(node);context.shutdown()
