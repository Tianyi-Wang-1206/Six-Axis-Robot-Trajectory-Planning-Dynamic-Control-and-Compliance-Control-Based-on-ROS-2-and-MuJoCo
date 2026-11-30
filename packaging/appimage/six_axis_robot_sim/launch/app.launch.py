"""AppImage wrapper launch file: start one simulator stack; stop it when its HMI window closes.

The stock bringup files are included unchanged. This wrapper only adds the rule that the whole
stack shuts down when the Studio IDE or the Debugging HMI exits, so closing the window leaves no
backend running and the launcher can start the other version.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# viewer_fps is deliberately not forwarded: the viewer runs at the bringup default (60 FPS).
VIEWER_ARGUMENTS = ('viewer', 'viewer_shadows', 'viewer_shadow')
# stack -> (bringup file, HMI executable, forwarded launch arguments)
STACKS = {
    'studio': ('studio_bringup.launch.py', 'studio_gui', VIEWER_ARGUMENTS + ('gui',)),
    'debug': ('system_bringup.launch.py', 'gui_main', VIEWER_ARGUMENTS),
}


def _include_stack(context):
    stack = LaunchConfiguration('stack').perform(context)
    if stack not in STACKS:
        raise RuntimeError(f"stack must be one of {sorted(STACKS)}, got '{stack}'")
    launch_file, hmi_executable, forwarded = STACKS[stack]
    bringup = os.path.join(get_package_share_directory('lite6_bringup'), 'launch', launch_file)

    def is_hmi(action):
        return isinstance(action, Node) and action.node_executable == hmi_executable

    return [
        RegisterEventHandler(OnProcessExit(target_action=is_hmi, on_exit=[
            LogInfo(msg=f'{hmi_executable} exited; shutting down the simulation'),
            EmitEvent(event=Shutdown(reason='HMI window closed')),
        ])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments=[(name, LaunchConfiguration(name)) for name in forwarded],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stack', description='Simulator version: studio or debug'),
        DeclareLaunchArgument('viewer', default_value='true'),
        DeclareLaunchArgument('viewer_shadows', default_value='false'),
        DeclareLaunchArgument('viewer_shadow', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=_include_stack),
    ])
