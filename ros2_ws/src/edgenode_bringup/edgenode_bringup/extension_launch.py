"""Shared launch helpers; no running process is ever stopped or replaced."""
import fcntl
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

_locks = []


def config(package, filename):
    return os.path.join(get_package_share_directory(package), 'config', filename)


def guard(group, names, topics=()):
    def check(context):
        import rclpy
        from rclpy.context import Context
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        handle = open(f'/tmp/edgenode-{domain}-{group}.lock', 'a')
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            handle.close()
            raise RuntimeError(f'{group} launch already running; no duplicate nodes started')
        ctx = Context()
        probe = None
        try:
            rclpy.init(args=[], context=ctx)
            probe = rclpy.create_node('edgenode_launch_probe', context=ctx)
            deadline = time.monotonic()+1.5
            while time.monotonic() < deadline:
                time.sleep(.05)
            existing = {name for name, ns in probe.get_node_names_and_namespaces() if ns == '/'}
            conflicts = sorted(existing.intersection(names))
            conflicts += [t for t in topics if probe.count_publishers(t)]
            if conflicts:
                raise RuntimeError('Existing nodes/publishers: '+', '.join(conflicts))
        except Exception:
            handle.close()
            raise
        finally:
            if probe is not None:
                probe.destroy_node()
            ctx.try_shutdown()
        _locks.append(handle)
        return []
    return OpaqueFunction(function=check)


def extension_node(package, executable, parameters=None, **kwargs):
    return Node(package=package, executable=executable, name=executable,
                output='screen', parameters=parameters or [], **kwargs)
