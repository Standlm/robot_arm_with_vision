from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # board_calibration.json in base_link. Local X points right, Y up,
        # and Z away from the board toward the robot.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '-0.15', '--y', '0.45', '--z', '0.15',
                '--roll', '1.5707963267948966',
                '--frame-id', 'base_link', '--child-frame-id', 'drawing_plane',
            ],
        ),
        Node(
            package='ur_moveit_py',
            executable='drawing_subscriber',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
