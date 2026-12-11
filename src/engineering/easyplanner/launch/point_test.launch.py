"""Planner + subscribing RViz only; closing this preview ends its planner too."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('ego_planner'))
    planner = Node(package='ego_planner', executable='planner_node', name='easyplanner',
                   output='screen', parameters=[str(share / 'config/planner.yaml'),
                                               str(share / 'config/scene.yaml'),
                                               {'input_mode': LaunchConfiguration('input_mode')}])
    rviz = Node(package='ego_planner', executable='planner_rviz', name='ego_point_rviz',
                arguments=['-d', str((share / 'config/visualization.rviz').resolve())], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('input_mode', default_value='localization_px4'),
        DeclareLaunchArgument('camera', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(__file__).resolve().parents[3] / 'platform/camera/launch/camera.launch.py')),
            condition=IfCondition(LaunchConfiguration('camera'))),
        planner,
        rviz,
        RegisterEventHandler(OnProcessExit(target_action=rviz,
            on_exit=[EmitEvent(event=Shutdown(reason='Planning preview window closed'))])),
    ])
