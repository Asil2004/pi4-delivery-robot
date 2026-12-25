from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('ld19_slam_bringup')
    default_slam_params = PathJoinSubstitution([pkg_share, 'config', 'slam_toolbox_params.yaml'])

    port_name = LaunchConfiguration('port_name')
    enable_foxglove = LaunchConfiguration('enable_foxglove')
    foxglove_port = LaunchConfiguration('foxglove_port')
    slam_params_file = LaunchConfiguration('slam_params_file')

    ld19_driver_node = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='ldlidar_publisher_ld19',
        output='screen',
        parameters=[
            {
                'product_name': 'LDLiDAR_LD19',
                'topic_name': 'scan_raw',
                'frame_id': 'base_laser',
                'port_name': port_name,
                'port_baudrate': 230400,
                'laser_scan_dir': True,
                'enable_angle_crop_func': False,
                'angle_crop_min': 135.0,
                'angle_crop_max': 225.0,
            }
        ],
    )

    scan_normalizer_node = Node(
        package='ld19_slam_bringup',
        executable='scan_normalizer',
        name='scan_normalizer',
        output='screen',
    )

    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_base_laser',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.05',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'base_laser',
        ],
    )

    icp_odom_node = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        parameters=[
            {
                'frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'publish_tf': True,
                'wait_for_transform': 0.05,
                'publish_null_when_lost': False,
                'qos': 2,
                'qos_scan': 2,
                'scan_range_min': 0.15,
                'scan_range_max': 10.0,
                'Reg/Force3DoF': 'true',
                'Odom/Strategy': '0',
                'Odom/ResetCountdown': '3',
                'OdomF2M/ScanMaxSize': '2000',
                'OdomF2M/ScanSubtractRadius': '0.05',
                'Icp/PointToPlane': 'false',
                'Icp/MaxCorrespondenceDistance': '0.5',
                'Icp/CorrespondenceRatio': '0.05',
                'Icp/MaxTranslation': '0.5',
                'Icp/MaxRotation': '0.78',
                'Icp/VoxelSize': '0.05',
                'Icp/Iterations': '30',
            }
        ],
        remappings=[
            ('scan', '/scan'),
            ('odom', '/odom'),
        ],
    )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': 'false',
        }.items(),
    )

    foxglove_bridge_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(enable_foxglove),
        parameters=[
            {
                'port': ParameterValue(foxglove_port, value_type=int),
                'address': '0.0.0.0',
                'send_buffer_limit': 10000000,
                'use_sim_time': False,
            }
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'port_name',
            default_value='/dev/ttyUSB0',
            description='Serial port for LDRobot LD19 LiDAR (e.g., /dev/ttyUSB0 or /dev/ldlidar)',
        ),
        DeclareLaunchArgument(
            'enable_foxglove',
            default_value='true',
            description='Start foxglove_bridge WebSocket server on port 8765',
        ),
        DeclareLaunchArgument(
            'foxglove_port',
            default_value='8765',
            description='WebSocket port for foxglove_bridge',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
            description='Full path to the slam_toolbox parameters YAML file',
        ),
        ld19_driver_node,
        scan_normalizer_node,
        static_tf_node,
        icp_odom_node,
        slam_toolbox_launch,
        foxglove_bridge_node,
    ])
