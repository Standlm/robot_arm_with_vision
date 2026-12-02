from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('paper_x', default_value='-0.15',
                              description='World X of the bottom-left paper corner in metres'),
        DeclareLaunchArgument('paper_y', default_value='0.25',
                              description='World Y of the bottom-left paper corner in metres'),
        DeclareLaunchArgument('paper_z', default_value='0.0',
                              description='World Z of the paper surface in metres'),
        DeclareLaunchArgument('paper_yaw', default_value='0.0',
                              description='Paper rotation about world +Z in radians'),
        DeclareLaunchArgument('drawing_z', default_value='0.0',
                              description='Paper surface Z in the drawing frame, in metres'),
        DeclareLaunchArgument('tip_offset_m', default_value='0.15',
                              description='Tip offset of the preinstalled marker along tool +Z, in metres'),
        DeclareLaunchArgument('lift_m', default_value='0.02',
                              description='Marker tip clearance above the paper, in metres'),
        DeclareLaunchArgument('trajectory_controller',
                              default_value='scaled_joint_trajectory_controller',
                              description='Joint trajectory controller that must be active'),
        # Horizontal drawing area in the Gazebo world. Positive Z lifts the tool.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', LaunchConfiguration('paper_x'),
                '--y', LaunchConfiguration('paper_y'),
                '--z', LaunchConfiguration('paper_z'),
                '--yaw', LaunchConfiguration('paper_yaw'),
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
                'trajectory_controller': ParameterValue(
                    LaunchConfiguration('trajectory_controller'), value_type=str,
                ),
                'add_gazebo_floor': True,
            }],
            output='screen',
        ),
    ])
