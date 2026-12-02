from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Read the simulated URDF from robot_state_publisher. The Gazebo control
    # launch sets its robot name to "ur" for every arm variant.
    config = (
        MoveItConfigsBuilder('ur', package_name='ur_moveit_config')
        .robot_description_semantic(Path('srdf') / 'ur.srdf.xacro', {'name': 'ur'})
        .to_moveit_configs()
    )
    parameters = config.to_dict()
    parameters.pop('robot_description', None)
    use_sim_time = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool,
    )}
    warehouse = {
        'warehouse_plugin': 'warehouse_ros_sqlite::DatabaseConnection',
        'warehouse_host': str(Path.home() / '.ros' / 'warehouse_ros.sqlite'),
    }
    wait_for_description = Node(
        package='ur_robot_driver', executable='wait_for_robot_description', output='screen',
    )
    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='screen',
        parameters=[parameters, warehouse, use_sim_time, {
            'publish_robot_description_semantic': True,
            # This simulation has a static planning scene and no depth sensor.
            'octomap_resolution': 0.1,
            'sensors': ['disabled'],
            'disabled.sensor_plugin': '~',
        }],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2_moveit',
        condition=IfCondition(LaunchConfiguration('launch_rviz')),
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('ur_moveit_config'), 'config', 'moveit.rviz',
        ])],
        parameters=[
            config.robot_description_semantic, config.robot_description_kinematics,
            config.planning_pipelines, config.joint_limits, warehouse, use_sim_time,
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        RegisterEventHandler(OnProcessExit(
            target_action=wait_for_description, on_exit=[move_group, rviz],
        )),
        wait_for_description,
    ])
