"""Start the three TP5 nodes on the TurtleBot3 (after robot bringup)."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='tp5_navigation', executable='local_mapper', output='screen'),
        Node(package='tp5_navigation', executable='planner', output='screen'),
        Node(package='tp5_mini_move_base', executable='mini_move_base', output='screen'),
    ])
