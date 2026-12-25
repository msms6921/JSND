"""Validate the simulator gate synchronously, before any driver can be visited."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def _validate(context):
    if not IfCondition(LaunchConfiguration('sim')).evaluate(context):
        raise RuntimeError('controller:=mpc requires sim:=true. Hardware operation is disabled.')


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_validate)])
