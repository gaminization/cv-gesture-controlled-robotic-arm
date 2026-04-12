import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import yaml
from launch.substitutions import Command

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except Exception:
        return None

def generate_launch_description():
    robot_description_config = Command(['xacro ', os.path.join(
        get_package_share_directory('robot_description'), 'urdf', 'robot_arm.xacro')])
    robot_description = {'robot_description': robot_description_config}

    robot_description_semantic_config = open(os.path.join(
        get_package_share_directory('robot_arm_moveit_config'), 'config', 'robot_arm.srdf')).read()
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_config}

    kinematics_yaml = load_yaml('robot_arm_moveit_config', 'config/kinematics.yaml')
    joint_limits_yaml = load_yaml('robot_arm_moveit_config', 'config/joint_limits.yaml')
    moveit_controllers_yaml = load_yaml('robot_arm_moveit_config', 'config/moveit_controllers.yaml')

    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_controllers_yaml,
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager'
    }
    
    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01
    }

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            {'robot_description_kinematics': kinematics_yaml},
            {'robot_description_planning': joint_limits_yaml},
            {'publish_robot_description_semantic': True},
            {'use_sim_time': True},
            moveit_controllers,
            trajectory_execution
        ],
    )

    rviz_config_file = os.path.join(get_package_share_directory('robot_arm_moveit_config'), 'config', 'robot.rviz')
    
    RViz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            {'use_sim_time': True}
        ]
    )

    return LaunchDescription([move_group_node, RViz2_node])
