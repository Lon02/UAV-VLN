"""Planner + sampler; execution stays disabled until Offboard supplies a seed."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('ego_planner'))
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(__file__).resolve().parents[3] / 'platform/camera/launch/camera.launch.py')),
            condition=IfCondition(LaunchConfiguration('camera'))),
        Node(package='ego_planner', executable='planner_node', name='easyplanner',
             output='screen', parameters=[str(share / 'config/planner.yaml'),
                 str(share / 'config/scene.yaml'), {'execution_mode': True}]),
        Node(package='ego_planner', executable='trajectory_sampler',
             output='screen', parameters=[str(share / 'config/planner.yaml'), {'publish_hz': 50.0}]),
    ])
