"""Retired dedicated-controller architecture. No nodes are created."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction


def retired(context):
    raise RuntimeError('Dedicated APF Control retired. Use apf_planning_integration.launch.py; existing control_node remains the sole command publisher.')


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=retired)])
