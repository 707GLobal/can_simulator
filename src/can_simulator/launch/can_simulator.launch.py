from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('can_simulator'),
                'config',
                'can_simulator.yaml',
            ]),
            description='CAN simulator parameter YAML.',
        ),
        Node(
            package='can_simulator',
            executable='can_simulator',
            name='can_simulator',
            output='screen',
            parameters=[LaunchConfiguration('config_file')],
        ),
    ])
