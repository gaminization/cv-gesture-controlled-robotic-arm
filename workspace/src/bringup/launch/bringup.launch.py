import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    simulation_path = os.path.join(
        get_package_share_directory('simulation'))
    moveit_path = os.path.join(
        get_package_share_directory('robot_arm_moveit_config'))

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            simulation_path, 'launch', 'gazebo.launch.py')]),
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            moveit_path, 'launch', 'move_group.launch.py')]),
    )

    control_manager_node = Node(
        package='control_manager',
        executable='control_manager_node',
        output='screen'
    )

    gesture_control_node = Node(
        package='gesture_control',
        executable='gesture_control_node',
        output='screen'
    )

    gui_control_node = Node(
        package='gui_control',
        executable='gui_node',
        output='screen'
    )

    return LaunchDescription([
        gazebo_launch,
        moveit_launch,
        control_manager_node,
        gesture_control_node,
        gui_control_node,
    ])
