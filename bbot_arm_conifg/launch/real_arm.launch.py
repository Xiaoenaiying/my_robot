import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration

from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

from launch_ros.parameter_descriptions import ParameterValue

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    #导入moveit 规划组launch文件
    move_group_file=os.path.join(get_package_share_directory('bbot_arm_conifg'),'launch','move_group.launch.py')

    #导入URDF
    urdf_file=os.path.join(get_package_share_directory('bbot_arm_conifg'),'config','bbot_real.xacro')

    #导入控制器yaml
    controller_yaml=os.path.join(get_package_share_directory('bbot_arm_conifg'),'config','ros2_controllers.yaml')

    #展开URDF文件内容
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(move_group_file),
        launch_arguments={"model": urdf_file, "sim_gripper": "false"}.items(),
    )
        

    robot_state_publisher=Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"robot_description":robot_description}],
    )

    joint_state_publisher=Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        parameters=[{
            "source_list": ["/joint_state_broadcaster/joint_states"],
            "rate": 100
        }]
    )

    controller_config_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"robot_description": robot_description},controller_yaml],
        output="screen",
    )   

    joint_state_node=Node(package='controller_manager', 
                            executable='spawner',
                            arguments=['joint_state_broadcaster'])
        
    arm_controller_node=Node(package='controller_manager', 
                            executable='spawner',
                            arguments=['arm_controller'])
        
    griep_controller_node=Node(package='controller_manager', 
                            executable='spawner',
                            arguments=['griep_controller'])

    return LaunchDescription([
        move_group,
        robot_state_publisher,
        joint_state_publisher,
        controller_config_node,
        joint_state_node,
        arm_controller_node,
        griep_controller_node
    ])