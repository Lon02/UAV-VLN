"""C++ acquisition and body mounting TF; RGB-only unless an override is supplied."""
import math
from pathlib import Path

import yaml

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description(overrides=None):
    root = Path(__file__).resolve().parents[1]
    mount = yaml.safe_load((root / 'config' / 'mount.yaml').read_text())
    x, y, z = mount['translation_m']
    roll, pitch, yaw = map(math.radians, mount['rotation_rpy_deg'])
    mounting_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='d435_mount_tf', output='screen',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw),
                   '--frame-id', mount['parent_frame'],
                   '--child-frame-id', mount['child_frame']],
    )
    camera = ComposableNodeContainer(
        package='rclcpp_components', executable='component_container_mt',
        namespace='', name='uav_camera_container', output='screen',
        composable_node_descriptions=[ComposableNode(
            package='realsense2_camera', plugin='realsense2_camera::RealSenseNodeFactory',
            namespace='camera', name='camera',
            parameters=[str(root / 'config' / 'camera.yaml')]
                       + ([str(overrides)] if overrides is not None else []),
            # Current consumers are separate processes. IPC would suppress
            # standard JPEG image_transport without helping those consumers.
            extra_arguments=[{'use_intra_process_comms': False}],
        )],
    )
    return LaunchDescription([mounting_tf, camera])
