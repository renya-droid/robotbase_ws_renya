"""Defer context shutdown until the read-only observer stops spinning."""
import signal
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def run_observer(factory, args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopped=False
    def stop(_signum, _frame):
        nonlocal stopped
        stopped=True
    previous={s:signal.signal(s,stop) for s in (signal.SIGINT,signal.SIGTERM)}
    node=executor=None
    try:
        node=factory();executor=SingleThreadedExecutor();executor.add_node(node)
        while rclpy.ok() and not stopped:executor.spin_once(timeout_sec=.1)
    finally:
        if executor is not None:executor.shutdown()
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        for s,handler in previous.items():signal.signal(s,handler)
