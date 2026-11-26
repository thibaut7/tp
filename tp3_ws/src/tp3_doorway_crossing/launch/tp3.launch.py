"""Launch the three practical nodes (robot bringup runs separately)."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='tp3_mini_move_base', executable='mini_move_base', output='screen'),
        Node(package='tp3_doorway_localizer', executable='doorway_localizer', output='screen'),
        Node(package='tp3_doorway_crossing', executable='doorway_crossing', output='screen'),
    ])
