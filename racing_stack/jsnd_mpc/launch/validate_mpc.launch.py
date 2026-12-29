"""Reject incompatible MPCC inputs before launching any drivers."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def _validate(context):
    if IfCondition(LaunchConfiguration('sim')).evaluate(context):
        if LaunchConfiguration('mpc_backend', default='native').perform(context) == 'paper':
            raise RuntimeError('Paper backend requires the CAR stack')
        return
    if (LaunchConfiguration('mpc_backend', default='native').perform(context) == 'paper'
            and context.environment.get('JSND_PAPER_MODE') != 'active'):
        raise RuntimeError('For paper CAR use ./lsh paper-car with an explicit map')
    if (LaunchConfiguration('vehicle_profile').perform(context) != 'jsnd_car'
            or LaunchConfiguration('localization').perform(context) != 'pf'
            or IfCondition(LaunchConfiguration('virtual')).evaluate(context)):
        raise RuntimeError('Hardware MPCC needs vehicle_profile:=jsnd_car localization:=pf virtual:=false')


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_validate)])
