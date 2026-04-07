from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    params_file = PathJoinSubstitution([
        FindPackageShare('pointcloud_republisher'),
        'config',
        'pointcloud_republisher.yaml',
    ])

    return LaunchDescription([
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_livox_frame_static_tf',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'livox_frame'],
            output='screen',
        ),
        Node(
            package='pointcloud_republisher',
            executable='pointcloud_republisher_node',
            name='pointcloud_republisher',
            output='screen',
            parameters=[params_file],
        ),
    ])