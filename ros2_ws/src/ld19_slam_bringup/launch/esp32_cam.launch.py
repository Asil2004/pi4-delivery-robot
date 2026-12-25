from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    source_mode = LaunchConfiguration('source_mode')
    usb_port = LaunchConfiguration('usb_port')
    usb_baud = LaunchConfiguration('usb_baud')
    wifi_url = LaunchConfiguration('wifi_url')
    framesize = LaunchConfiguration('framesize')
    quality = LaunchConfiguration('quality')
    enable_apriltag = LaunchConfiguration('enable_apriltag')
    enable_follow_cmd_vel = LaunchConfiguration('enable_follow_cmd_vel')

    static_tf_cam = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_esp32_cam',
        output='screen',
        arguments=[
            '--x', '0.10',
            '--y', '0.0',
            '--z', '0.12',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'esp32_cam_link',
        ],
    )

    static_tf_optical = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='esp32_cam_to_optical',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '-1.5707963',
            '--pitch', '0.0',
            '--yaw', '-1.5707963',
            '--frame-id', 'esp32_cam_link',
            '--child-frame-id', 'esp32_cam_optical_frame',
        ],
    )

    cam_node = Node(
        package='ld19_slam_bringup',
        executable='esp32_cam_node',
        name='esp32_cam_node',
        output='screen',
        parameters=[
            {
                'source_mode': source_mode,
                'usb_port': usb_port,
                'usb_baud': ParameterValue(usb_baud, value_type=int),
                'wifi_url': wifi_url,
                'framesize': ParameterValue(framesize, value_type=int),
                'quality': ParameterValue(quality, value_type=int),
                'frame_id': 'esp32_cam_optical_frame',
                'enable_apriltag': ParameterValue(enable_apriltag, value_type=bool),
                'enable_follow_cmd_vel': ParameterValue(enable_follow_cmd_vel, value_type=bool),
            }
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'source_mode',
            default_value='auto',
            description="Camera transport: 'auto' (USB first, Wi-Fi fallback), 'usb', or 'wifi'",
        ),
        DeclareLaunchArgument(
            'usb_port',
            default_value='/dev/ttyUSB1',
            description='Serial device for ESP32-S3 camera USB stream (e.g. /dev/ttyUSB1 or /dev/ttyACM1)',
        ),
        DeclareLaunchArgument(
            'usb_baud',
            default_value='2000000',
            description='Baud rate for ESP32-S3 UART0 USB binary stream',
        ),
        DeclareLaunchArgument(
            'wifi_url',
            default_value='http://192.168.61.140:81/stream',
            description='MJPEG stream URL for ESP32-S3 Wi-Fi fallback',
        ),
        DeclareLaunchArgument(
            'framesize',
            default_value='10',
            description='OV3660 framesize enum (10=VGA 640x480, 11=SVGA 800x600, 13=HD 1280x720)',
        ),
        DeclareLaunchArgument(
            'quality',
            default_value='14',
            description='OV3660 JPEG quality (lower = sharper, higher = faster)',
        ),
        DeclareLaunchArgument(
            'enable_apriltag',
            default_value='true',
            description='Enable AprilTag 36h11 detection and /esp32_cam/apriltag_pose publishing',
        ),
        DeclareLaunchArgument(
            'enable_follow_cmd_vel',
            default_value='false',
            description='Enable proportional /cmd_vel docking toward detected AprilTag',
        ),
        static_tf_cam,
        static_tf_optical,
        cam_node,
    ])
