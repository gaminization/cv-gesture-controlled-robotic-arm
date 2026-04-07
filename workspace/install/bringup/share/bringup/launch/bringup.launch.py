import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    simulation_path = os.path.join(
        get_package_share_directory('simulation'))

    use_gui_arg = DeclareLaunchArgument(
        'use_gui',
        default_value='false',
        description='Launch manual GUI instead of automated gesture control'
    )
    use_gui = LaunchConfiguration('use_gui')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            simulation_path, 'launch', 'gazebo.launch.py')]),
    )

    robot_control_node = Node(
        package='robot_control',
        executable='robot_control_node',
        output='screen'
    )

    gesture_control_node = Node(
        package='gesture_control',
        executable='gesture_control_node',
        output='screen',
        condition=UnlessCondition(use_gui)
    )

    manual_control_gui = Node(
        package='gesture_control',
        executable='manual_control_gui',
        output='screen',
        condition=IfCondition(use_gui)
    )

    return LaunchDescription([
        use_gui_arg,
        gazebo_launch,
        robot_control_node,
        gesture_control_node,
        manual_control_gui,
    ])
