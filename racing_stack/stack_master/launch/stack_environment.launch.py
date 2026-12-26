"""Configure the launch process and its children before starting any nodes."""
import os
from pathlib import Path
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def _configure(context):
    sim = IfCondition(LaunchConfiguration('sim')).evaluate(context)
    env = context.environment
    share = Path(get_package_share_directory('stack_master'))
    profile = share / 'config' / ('SIM' if sim else 'CAR') / 'cyclonedds.xml'
    if not profile.is_file():
        raise RuntimeError(f'Missing {profile}. Rebuild stack_master before launching.')

    for key in ('ROS_LOCALHOST_ONLY', 'ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                'FASTDDS_DEFAULT_PROFILES_FILE'):
        env.pop(key, None)
    env.update(
        RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
        ROS_DOMAIN_ID='173',
        CYCLONEDDS_URI=profile.as_uri(),
        # The SIM profile handles discovery on loopback, including multicast.
        ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT' if sim else 'SUBNET',
    )
    if not sim:
        return

    env.pop('ROS_STATIC_PEERS', None)
    env.update(OPENBLAS_NUM_THREADS='1', PYGLET_SHADOW_WINDOW='false')
    # Some workstations installed Gym and xacro outside the ROS prefix.
    deps = Path.home() / '.local/share/jsnd-cuda/python'
    if deps.is_dir():
        paths = env.get('PYTHONPATH', '').split(os.pathsep)
        if str(deps) not in paths:
            env['PYTHONPATH'] = os.pathsep.join([str(deps), *filter(None, paths)])
        if not shutil.which('xacro') and (deps / 'bin/xacro').is_file():
            env['PATH'] = str(deps / 'bin') + os.pathsep + env['PATH']


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_configure)])
