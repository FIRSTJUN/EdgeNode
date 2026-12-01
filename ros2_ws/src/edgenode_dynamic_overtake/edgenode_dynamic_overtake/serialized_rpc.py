"""Priority admission without overlapping the serialized planning state.

An executor worker may reserve an RPC or the sensor watchdog while a plan
callback is busy. After that callback finishes, new ordinary callbacks yield
to the reservation. Priority work never runs concurrently with planner state.
Two executor workers are required: one finishes the ordinary callback while
the other waits for it. No callback is interrupted and no sensor deadline is
changed.
"""
import threading
import time

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup


class SerializedAdmission:
    def __init__(self):
        self.condition = threading.Condition()
        self.busy = False
        self.rpc_waiting = 0
        self.rpc_callbacks = 0
        self.maximum_rpc_state_wait_s = 0.
        self.source_ready_guard = None
        self.source_ready_pending = False
        self.source_ready_reservations = 0
        self.source_ready_callbacks = 0

    def register_source_ready(self, entity):
        with self.condition:
            if self.source_ready_guard not in (None, entity):
                raise RuntimeError('Only one source-ready guard is supported')
            self.source_ready_guard = entity

    def reserve_source_ready(self, entity):
        with self.condition:
            if entity is not self.source_ready_guard:
                raise RuntimeError('Unregistered source-ready guard')
            if not self.source_ready_pending:
                self.source_ready_reservations += 1
            self.source_ready_pending = True

    def snapshot(self):
        with self.condition:
            return dict(rpc_callbacks=self.rpc_callbacks,
                        rpc_waiting=self.rpc_waiting,
                        maximum_rpc_state_wait_s=self.maximum_rpc_state_wait_s,
                        source_ready_pending=self.source_ready_pending,
                        source_ready_reservations=self.source_ready_reservations,
                        source_ready_callbacks=self.source_ready_callbacks,
                        state_callbacks_never_overlap=True)


class SerializedGroup(MutuallyExclusiveCallbackGroup):
    def __init__(self, admission, *, rpc=False):
        super().__init__()
        self.admission = admission
        self.rpc = rpc

    def can_execute(self, entity):
        if not super().can_execute(entity):
            return False
        if self.rpc:
            return True  # A second worker can reserve the next serialized turn.
        with self.admission.condition:
            return (not self.admission.busy and
                    not self.admission.rpc_waiting and
                    (not self.admission.source_ready_pending or
                     entity is self.admission.source_ready_guard))

    def beginning_execution(self, entity):
        if not super().beginning_execution(entity):
            return False
        state = self.admission
        with state.condition:
            if self.rpc:
                began = time.monotonic()
                state.rpc_waiting += 1
                try:
                    state.condition.wait_for(lambda: not state.busy)
                finally:
                    state.rpc_waiting -= 1
                state.maximum_rpc_state_wait_s = max(
                    state.maximum_rpc_state_wait_s, time.monotonic()-began)
                state.rpc_callbacks += 1
            elif (state.busy or state.rpc_waiting or
                    (state.source_ready_pending and
                     entity is not state.source_ready_guard)):
                super().ending_execution(entity)
                return False
            if (state.source_ready_pending and
                    entity is state.source_ready_guard):
                state.source_ready_pending = False
                state.source_ready_callbacks += 1
            state.busy = True
        return True

    def ending_execution(self, entity):
        super().ending_execution(entity)
        with self.admission.condition:
            self.admission.busy = False
            self.admission.condition.notify_all()


def install(node):
    """Move the existing default-group entities before executor admission."""
    assert node.executor is None, 'Install callback scheduling before spinning'
    original = node.default_callback_group
    admission = SerializedAdmission()
    ordinary = SerializedGroup(admission)
    rpc = SerializedGroup(admission, rpc=True)
    priority = set(node.services)
    watchdog = getattr(node, 'sensor_watchdog_timer', None)
    if watchdog is not None:
        # The 20 Hz plan timer is usually ready again before a 70--300 ms
        # NORMAL transaction finishes. Without a reservation, Humble may keep
        # selecting it and starve the 50 ms freshness watchdog indefinitely.
        # Use the same serialized next-turn gate as RPC: no concurrent state
        # mutation, but one watchdog turn is guaranteed between long plans.
        priority.add(watchdog)
    for category in ('subscriptions', 'timers', 'clients', 'services',
                     'guards', 'waitables'):
        for entity in getattr(node, category):
            if entity.callback_group is not original:
                continue
            group = rpc if entity in priority else ordinary
            group.add_entity(entity)
            entity.callback_group = group
    # Future default-group entities join the same serialized state admission.
    node._default_callback_group = ordinary
    return admission
