from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command,LaunchConfiguration
from launch.actions import DeclareLaunchArgument

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParameter

def generate_launch_description():

    urdf_dir = get_package_share_directory("bbot_arm_conifg")
    default_model_path = os.path.join(urdf_dir,"config","bbot_gazebo.xacro")
    model = DeclareLaunchArgument(name="model", default_value=default_model_path)

    # 加载机器人模型
    # 1.启动 robot_state_publisher 节点并以参数方式加载 urdf 文件
    robot_description = ParameterValue(Command(["xacro ",LaunchConfiguration("model")]))
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )
    # 2.启动 joint_state_publisher 节点发布非固定关节状态
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        parameters=[{
            'use_sim_time': True,
            'source_list': ['/joint_state_broadcaster/joint_states'],
        }],
    )

        #导入moveit 规划组launch文件
    move_group_file=os.path.join(get_package_share_directory('bbot_arm_conifg'),'launch','move_group.launch.py')

    #导入URDF
    urdf_file=os.path.join(get_package_share_directory('bbot_robot_arm'),'description','robot.urdf.xacro')

    #导入控制器yaml
    controller_yaml=os.path.join(get_package_share_directory('bbot_arm_conifg'),'config','ros2_controllers.yaml')

    #展开URDF文件内容
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(move_group_file),
        launch_arguments={"model": LaunchConfiguration("model"), "sim_gripper": "true"}.items(),
    )
        
    #controller_manager管理拉起（Gazebo内置了controller_manager,真实硬件再启用）
    controller_config_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"robot_description": urdf_file},controller_yaml],
        output="screen",
    )   

    #关节状态拉起
    joint_state_node=Node(package='controller_manager', 
                            executable='spawner',
                            arguments=['joint_state_broadcaster'])

    #机械臂控制器拉起    
    arm_controller_node=Node(package='controller_manager', 
                            executable='spawner',
                            arguments=['arm_controller'])

    #末端执行器控制器拉起
    griep_controller_node=Node(package='controller_manager', 
                            executable='spawner',
                            arguments=['griep_controller'])
    # rviz2 节点
    rviz2 = Node(
        package="rviz2",
        executable="rviz2"
    )

    #gazebo拉起
    gazebo=IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'    
                    )])
            )

    #gazebo世界创建
    empty_world=Node(
        package='gazebo_ros',executable='spawn_entity.py',
        arguments=['-topic','robot_description',
                    '-entity','bbot',
                    '-z','0.0'],
        output='screen',
    )

    return LaunchDescription([
        SetParameter(name='use_sim_time',value=True),
        model,
        robot_state_publisher,
        joint_state_publisher,
        move_group,
        joint_state_node,
        arm_controller_node,
        griep_controller_node,
        rviz2,
        gazebo,
        empty_world
    ])