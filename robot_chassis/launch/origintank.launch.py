import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "description_package",
            default_value="robot_chassis",
            description="Description package with robot URDF/xacro files. Usually the argument \
        is not set, it enables use of a custom description.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file",
            default_value="base.xacro",
            description="URDF/XACRO description file with the robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Start Rviz2 and Joint State Publisher gui automatically \
        with this launch file.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="仿真时间",
        )
    )

    """
    该参数用于控制是否使用仿真时间，如果使用仿真时间，则需要在Gazebo中启动仿真环境，并且在Gazebo中启动ROS2节点时，需要将use_sim_time参数设置为true。
    如果不使用仿真时间，则需要在真实机器人上运行ROS2节点，并且在真实机器人上运行ROS2节点时，需要将use_sim_time参数设置为false。
    """
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim",
            default_value="true",
            description="系统时间",
        )
    )

    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")
    gui = LaunchConfiguration("gui")
    use_sim_time=LaunchConfiguration("use_sim_time")
    use_sim=LaunchConfiguration("use_sim")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare(description_package), "description", description_file]
            ),
            " use_sim:=",use_sim
        ]
    )

    robot_description = {"robot_description": robot_description_content}
    robot_controllers = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", "base.yaml"]
    )
    joint_state_publisher_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        condition=IfCondition(gui),
        parameters=[{"use_sim_time":use_sim_time}],
    )
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description,{"use_sim_time":use_sim_time}],
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        condition=IfCondition(gui),
        parameters=[{"use_sim_time":use_sim_time}],
    )

    #通过robot_description的参数启动ros2_control_node节点
    control_node=Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers,{"use_sim_time":use_sim_time}],
        output="both",
    )

    spawn_joint_state_broadcaster =Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
                    output="both",
                )

    spawn_mecanum_drive_controller = Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["mecanum_drive_controller", "--controller-manager", "/controller_manager"],
                    output="both",
                )

    spawn_imu_sensor_broadcaster = Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["imu_sensor_broadcaster", "--controller-manager", "/controller_manager"],
                    output="both",
                )

    spawn_ultrasonic_sensor_broadcaster = Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["range_sensor_broadcaster", "--controller-manager", "/controller_manager"],
                    output="both",
                )

    pkg_dir = get_package_share_directory('robot_chassis')

    """
    如果不用融合节点可以注释掉下面的代码
    """
    robot_localization_node = Node(
                    package='robot_localization',
                    executable='ekf_node',
                    name='ekf_filter_node',
                    output='screen',
                    parameters=[os.path.join(pkg_dir, 'config/ekf.yaml'), {'use_sim_time': False}],
                    remappings=[('/odometry/filtered','odom')]
                )

    delayed_spawn_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_joint_state_broadcaster,
            on_exit=[spawn_mecanum_drive_controller],
        )
    )

    nodes = [
        #joint_state_publisher_node,
        robot_state_publisher_node,
        rviz_node,
        control_node,
        spawn_joint_state_broadcaster,
        delayed_spawn_joint_state_broadcaster,
        spawn_imu_sensor_broadcaster,
        spawn_ultrasonic_sensor_broadcaster,
        robot_localization_node
    ]

    # Launch!
    return LaunchDescription(declared_arguments + nodes)
