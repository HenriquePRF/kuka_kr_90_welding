import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('kr90_welding')
    xacro_file = os.path.join(pkg_share, 'urdf', 'workcell.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'workcell.rviz')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='b'),
        DeclareLaunchArgument('K', default_value='80.0'),
        DeclareLaunchArgument('start_delay', default_value='15.0'),
        DeclareLaunchArgument('dt', default_value='0.01'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='kr90_welding',
            executable='kinematic_sim',
            output='screen',
            parameters=[{
                'controller': LaunchConfiguration('controller'),
                'K': ParameterValue(LaunchConfiguration('K'), value_type=float),
                'start_delay': ParameterValue(LaunchConfiguration('start_delay'), value_type=float),
                'dt': ParameterValue(LaunchConfiguration('dt'), value_type=float),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])
