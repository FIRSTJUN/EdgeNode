"""D-only RPC admission without overlapping the serialized planning state.

An executor worker may reserve an RPC while a sensor/plan callback is busy.
After that callback finishes, new ordinary callbacks yield to the reservation.
The RPC never runs concurrently with those callbacks. Two executor workers are
required: one finishes the ordinary callback while the other waits for it.
No callback is interrupted and no input/source/watchdog timestamp is changed.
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

    def snapshot(self):
        with self.condition:
            return dict(rpc_callbacks=self.rpc_callbacks,
                        rpc_waiting=self.rpc_waiting,
                        maximum_rpc_state_wait_s=self.maximum_rpc_state_wait_s,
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
            return not self.admission.busy and not self.admission.rpc_waiting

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
            elif state.busy or state.rpc_waiting:
                super().ending_execution(entity)
                return False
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
    services = set(node.services)
    for category in ('subscriptions', 'timers', 'clients', 'services',
                     'guards', 'waitables'):
        for entity in getattr(node, category):
            if entity.callback_group is not original:
                continue
            group = rpc if entity in services else ordinary
            group.add_entity(entity)
            entity.callback_group = group
    # Future default-group entities join the same serialized state admission.
    node._default_callback_group = ordinary
    return admission
