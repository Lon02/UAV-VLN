"""Local point-cloud map + EGO. Default: ground preview, no sampler/flight writer."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('ego_planner'))
    return LaunchDescription([
        DeclareLaunchArgument('execution', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('input_mode', default_value='localization_px4'),
        DeclareLaunchArgument('goal_topic', default_value='/move_base_simple/goal'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # Normal planning starts the shared camera; isolated algorithm tests
        # can explicitly opt out without depending on camera hardware.
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=str((share / 'config/visualization.rviz').resolve())),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(__file__).resolve().parents[3] / 'platform/camera/launch/camera.launch.py')),
            condition=IfCondition(LaunchConfiguration('camera'))),
        Node(package='ego_planner', executable='planner_node', name='easyplanner',
             output='screen', parameters=[str(share / 'config/planner.yaml'),
                 str(share / 'config/scene.yaml'), str(share / 'config/obstacles.yaml'),
                 {'execution_mode': ParameterValue(LaunchConfiguration('execution'), value_type=bool),
                  'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                  'input_mode': LaunchConfiguration('input_mode'),
                  'goal_topic': LaunchConfiguration('goal_topic')}]),
        Node(package='ego_planner', executable='trajectory_sampler', output='screen',
             condition=IfCondition(LaunchConfiguration('execution')),
             parameters=[str(share / 'config/planner.yaml'), {'publish_hz': 50.0}]),
        Node(package='ego_planner', executable='planner_rviz', name='ego_obstacles_rviz',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
             output='screen'),
    ])
