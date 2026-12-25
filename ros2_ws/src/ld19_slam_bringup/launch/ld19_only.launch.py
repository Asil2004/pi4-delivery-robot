from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port_name = LaunchConfiguration('port_name')
    frame_id = LaunchConfiguration('frame_id')
    topic_name = LaunchConfiguration('topic_name')

    return LaunchDescription([
        DeclareLaunchArgument(
            'port_name',
            default_value='/dev/ttyUSB0',
            description='Serial port for LDRobot LD19 LiDAR (e.g., /dev/ttyUSB0 or /dev/ldlidar)',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='base_laser',
            description='TF frame ID published in LaserScan messages',
        ),
        DeclareLaunchArgument(
            'topic_name',
            default_value='scan',
            description='LaserScan topic name',
        ),
        Node(
            package='ldlidar_stl_ros2',
            executable='ldlidar_stl_ros2_node',
            name='ldlidar_publisher_ld19',
            output='screen',
            parameters=[
                {
                    'product_name': 'LDLiDAR_LD19',
                    'topic_name': topic_name,
                    'frame_id': frame_id,
                    'port_name': port_name,
                    'port_baudrate': 230400,
                    'laser_scan_dir': True,
                    'enable_angle_crop_func': False,
                    'angle_crop_min': 135.0,
                    'angle_crop_max': 225.0,
                }
            ],
        ),
        Node(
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
                '--child-frame-id', frame_id,
            ],
        ),
    ])
