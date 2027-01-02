"""Reject incompatible MPCC inputs before launching any drivers."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def _validate(context):
    sim = IfCondition(LaunchConfiguration('sim')).evaluate(context)
    if sim and IfCondition(LaunchConfiguration('car_speed_response', default='false')).evaluate(context):
        raise RuntimeError('car_speed_response requires real-car MPC')
    if not sim and (LaunchConfiguration('vehicle_profile').perform(context) != 'jsnd_car'
                    or LaunchConfiguration('localization').perform(context) != 'pf'
                    or IfCondition(LaunchConfiguration('virtual')).evaluate(context)):
        raise RuntimeError('Hardware MPCC needs vehicle_profile:=jsnd_car localization:=pf virtual:=false')

    mode = LaunchConfiguration('gpr', default='auto').perform(context)
    specified = LaunchConfiguration('gpr_model', default='').perform(context)
    model = '' if mode == 'off' else specified
    if mode == 'on' and not model:
        from jsnd_mpc.gpr import default_model_path

        model = str(default_model_path('sim' if sim else 'car'))
    if model:
        path = Path(model).expanduser().resolve()
        if not path.is_file():
            raise RuntimeError(f'MPCC GPR model not found: {path}. Train with jsnd_mpc.train_gpr '
                               'or set gpr_model:=/path/to/model.json')
        model = str(path)
    return [SetLaunchConfiguration('resolved_gpr_model', model)]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_validate)])
