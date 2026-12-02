from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Horizontal drawing area in the Gazebo world. Positive Z lifts the tool.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '-0.15', '--y', '0.25', '--z', '0.0',
                '--frame-id', 'world', '--child-frame-id', 'drawing_plane',
            ],
        ),
        Node(
            package='ur_moveit_py',
            executable='drawing_subscriber',
            parameters=[{
                'use_sim_time': True,
                'drawing_z': 0.005,
                'add_gazebo_floor': True,
            }],
            output='screen',
        ),
    ])
