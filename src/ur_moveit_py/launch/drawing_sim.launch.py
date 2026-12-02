from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drawing_z', default_value='0.0',
                              description='Paper surface Z in the drawing frame, in metres'),
        DeclareLaunchArgument('tip_offset_m', default_value='0.15',
                              description='Tip offset of the preinstalled marker along tool +Z, in metres'),
        DeclareLaunchArgument('lift_m', default_value='0.02',
                              description='Marker tip clearance above the paper, in metres'),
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
                'drawing_z': ParameterValue(LaunchConfiguration('drawing_z'), value_type=float),
                'tip_offset_m': ParameterValue(LaunchConfiguration('tip_offset_m'), value_type=float),
                'lift_m': ParameterValue(LaunchConfiguration('lift_m'), value_type=float),
                'add_gazebo_floor': True,
            }],
            output='screen',
        ),
    ])
