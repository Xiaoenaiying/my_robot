"""
RTAB启动文件，通过launch参数mode来控制是建图还是定位模式
mode为True时为定位模式，False为建图模式
"""
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction

def launch_setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    '''
        路径需要为绝对路径
    '''
    db_path = LaunchConfiguration('path').perform(context)
    map_config=get_package_share_directory('robot_chassis')
    maps_config=os.path.join(map_config,'config','nav2_params.yaml')

    if mode == 'navigation':
        incremental_memory='false' # 导航
        init_memory='true'
        map_topic='/rtab_map'
    else:
        init_memory='false'
        incremental_memory='true' # 清图,重建导航db文件
        map_topic='/map'
  
    rtab = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'database_path': db_path,
            'visual_odometry': False,   # OV坐标系关闭
            'rgbd_sync': True,  # RGBD同步
            'subscribe_rgbd': True,
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'approx_sync': True,
            'Mem/IncrementalMemory':  incremental_memory,#与建图导航相关
            'Mem/InitWMWithAllNodes': init_memory,
            'rviz': False
        }],
        remappings=[('rgbd_image', '/rgbd_image'),('/map',map_topic)],
    )

    #时间配对,然后将RGB图像和深度图像同步发布到rtabmap节点
    rgbd_sync = Node(
        package='rtabmap_sync',
        executable='rgbd_sync',
        parameters=[{'approx_sync': True}],#时间不严格同步
        remappings=[('/rgb/image', '/camera/color/image_raw'),
                    ('/depth/image', '/camera/depth/image_raw'),
                    ('/rgb/camera_info', '/camera/color/camera_info'),
                    ('rgbd_image', '/rgbd_image')],#话题重映射
        output='screen',
    )

    origintank_ekf_share = get_package_share_directory('robot_chassis')
    robot_chassis_file_path = os.path.join(origintank_ekf_share, 'launch', 'origintank.launch.py')

    config_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(robot_chassis_file_path),
        launch_arguments={'use_sim_time': 'false', 'use_sim': 'false', 'gui': 'false'}.items()
    )

    #地图发布节点
    pub_map=Node(
        package='nav2_map_server',
        executable='map_server',
        parameters=[maps_config],
    )

    #生命周期节点
    map_manager=Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        parameters=[{
            'autostart': True,#自动配置，无需手动配置生命周期节点
            'node_names': ['map_server'],
        }]
    )
    
    #nav2启动文件拉起
    nav2_launch_file_path = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch_file_path),
        launch_arguments={'use_sim_time': 'false',
                            'use_composition': 'False',
                            'params_file': os.path.join(get_package_share_directory('robot_chassis'), 'config', 'nav2_params.yaml'),
                            'autostart': 'true'}.items()
    )

    #Nav2速度桥接节点
    cmd_relay=Node(
        package='topic_tools',
        executable='relay',
        parameters=[{'input_topic': '/cmd_vel',
                     'output_topic': '/mecanum_drive_controller/reference_unstamped'}],
    )

    if mode=='navigation':
        return [config_launch,rgbd_sync,rtab,pub_map,map_manager,nav2_launch,cmd_relay]
    else:
        return [config_launch,rgbd_sync,rtab,nav2_launch,cmd_relay]

def generate_launch_description():
    # 返回让ROS2根据launch描述执行节点
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='navigation',
            description='Set to navigation for localization mode, map for mapping mode'
        ),
        DeclareLaunchArgument(
            'path',
            default_value='robot_chassis/maps/rtabmap.db',
            description='需要为绝对路径'
        ),
        OpaqueFunction(function=launch_setup)
    ])