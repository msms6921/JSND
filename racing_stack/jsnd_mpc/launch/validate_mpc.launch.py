"""Reject incompatible MPCC inputs before launching any drivers."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def _validate(context):
    if IfCondition(LaunchConfiguration('sim')).evaluate(context):
        return
    if (LaunchConfiguration('vehicle_profile').perform(context) != 'jsnd_car'
            or LaunchConfiguration('localization').perform(context) != 'pf'
            or IfCondition(LaunchConfiguration('virtual')).evaluate(context)):
        raise RuntimeError('Hardware MPCC needs vehicle_profile:=jsnd_car localization:=pf virtual:=false')


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_validate)])
