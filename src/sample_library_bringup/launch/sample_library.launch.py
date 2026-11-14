import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    description_dir = Path(
        get_package_share_directory('sample_library_description')
    )
    world = description_dir / 'worlds' / 'sample_library.sdf'
    models = description_dir / 'models'

    resource_path = str(models)
    existing_path = os.environ.get('IGN_GAZEBO_RESOURCE_PATH')
    if existing_path:
        resource_path += os.pathsep + existing_path

    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', str(world)],
        additional_env={'IGN_GAZEBO_RESOURCE_PATH': resource_path},
        output='screen',
    )

    bridge = Node(
        package=LaunchConfiguration('bridge_package'),
        executable='parameter_bridge',
        name='library_mobile_bridge',
        arguments=[
            '/model/library_mobile/cmd_vel'
            '@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/model/library_mobile/odometry'
            '@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/model/library_mobile/scan'
            '@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/model/library_mobile/tf'
            '@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/model/library_mobile/dock_camera/image'
            '@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/model/library_mobile/dock_camera/camera_info'
            '@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
        ],
        
        remappings=[
            ('/model/library_mobile/tf', '/tf'),
            ('/model/library_mobile/cmd_vel', '/cmd_vel'),
            ('/model/library_mobile/dock_camera/image', '/dock_camera/image_raw'),
            ('/model/library_mobile/dock_camera/camera_info', '/dock_camera/camera_info'),
        ],
        output='screen',
    )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='library_mobile_lidar_tf',
        arguments=[
            '--x', '0.15',
            '--y', '0.0',
            '--z', '0.10',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'library_mobile/base_link',
            '--child-frame-id', 'library_mobile/base_link/lidar',
        ],
        output='screen',
    )

    bringup_dir = Path(
        get_package_share_directory('sample_library_bringup')
    )
    map_file = bringup_dir / 'maps' / 'sample_library.yaml'

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': str(map_file),
        }],
        output='screen',
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        parameters=[{
            'use_sim_time': True,
            'global_frame_id': 'map',
            'odom_frame_id': 'library_mobile/odom',
            'base_frame_id': 'library_mobile/base_link',
            'scan_topic': '/model/library_mobile/scan',
            'set_initial_pose': True,
            'initial_pose.x': -2.0,
            'initial_pose.y': 0.0,
            'initial_pose.yaw': 0.0,
        }],
        output='screen',
    )

    localization_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
        output='screen',
    )

    nav2_share = Path(get_package_share_directory('nav2_bringup'))
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav2_share / 'launch' / 'navigation_launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('navigation')),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'params_file': str(bringup_dir / 'config' / 'nav2_params.yaml'),
        }.items(),
    )

    dock_vision = Node(
        package='sample_library_bringup',
        executable='dock_marker_pose.py',
        condition=IfCondition(LaunchConfiguration('dock_vision')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'bridge_package',
            default_value='ros_gz_bridge',
            description='Package ROS 2 che fornisce parameter_bridge',
        ),
        DeclareLaunchArgument(
            'navigation',
            default_value='false',
            description='Avvia la navigazione autonoma con Nav2',
        ),
        DeclareLaunchArgument(
            'dock_vision',
            default_value='false',
            description='Avvia il rilevamento ArUco per il docking',
        ),
        gazebo,
        bridge,
        lidar_tf,
        map_server,
        amcl,
        localization_manager,
        navigation_launch,
        dock_vision,
    ])