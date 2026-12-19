import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('kr90_welding')
    xacro_file = os.path.join(pkg_share, 'urdf', 'workcell.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'workcell.rviz')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        # Start in KUKA datasheet pose: A2 = -90 deg, A3 = +90 deg
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen',
            parameters=[{
                'zeros': {
                    'joint_1': 0.0,
                    'joint_2': -1.5707963,
                    'joint_3': 1.5707963,
                    'joint_4': 0.0,
                    'joint_5': 0.0,
                    'joint_6': 0.0,
                    'table_joint_1': 0.0,
                    'table_joint_2': 0.0,
                }
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
