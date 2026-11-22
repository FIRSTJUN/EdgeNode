"""Retired dedicated controller; signal helper retained for legacy diagnostic tools."""
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions


def initialize(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(signum,frame):
        signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT,interrupt);signal.signal(signal.SIGTERM,interrupt)


def controller_main(args=None):
    raise RuntimeError('Dedicated APF Control retired: use existing control_node with apf_planning_integration.launch.py')
