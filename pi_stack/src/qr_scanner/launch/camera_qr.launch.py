"""Bring up the Camera Module 3 and the QR scanner in one shot.

Usage:
    ros2 launch qr_scanner camera_qr.launch.py
    ros2 launch qr_scanner camera_qr.launch.py width:=800 height:=600
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    width = LaunchConfiguration('width')
    height = LaunchConfiguration('height')
    decode_rate = LaunchConfiguration('decode_rate')
    qr_side = LaunchConfiguration('qr_side')
    pitch_up = LaunchConfiguration('pitch_up')
    fast_rate = LaunchConfiguration('fast_rate')
    max_width = LaunchConfiguration('max_width')

    return LaunchDescription([
        # 640x480 at 15 fps is plenty to read a QR code 0.35 m away and
        # leaves CPU for Nav2.  On the Pi 5 the camera at 720p/30 fps used
        # ~40% of a core on its own; 640x480/15 fps is roughly a quarter of
        # that.  FrameDurationLimits is [min_us, max_us] in microseconds.
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('decode_rate', default_value='2.0',
                              description='QR decode attempts per second'),
        DeclareLaunchArgument('fast_rate', default_value='3.0',
                              description='decode rate while docking'),
        # cv2.QRCodeDetector cost scales with pixels: 640 px costs ~4x 320 px
        # and 50 mm plates are still ~50 px wide at 0.5 m on the Pi camera.
        DeclareLaunchArgument('max_width', default_value='640',
                              description='downscale width before decoding'),
        # MEASURE the printed code (black/white part only) with a ruler.
        DeclareLaunchArgument('qr_side', default_value='0.0386',
                              description='side of the printed QR code [m]'),
        DeclareLaunchArgument('pitch_up', default_value='0.0',
                              description='camera tilt up [rad]'),

        # camera_ros names the node "camera" so the raw topic ends up as
        # /camera/image_raw, which qr_node subscribes to by default.
        Node(
            package='camera_ros',
            executable='camera_node',
            name='camera',
            parameters=[{
                'width': ParameterValue(width, value_type=int),
                'height': ParameterValue(height, value_type=int),
                'format': 'XRGB8888',
                'FrameDurationLimits': [66666, 66666],
            }],
            output='screen',
        ),
        Node(
            package='qr_scanner',
            executable='qr_node',
            name='qr_scanner',
            arguments=['--rate', decode_rate, '--fast-rate', fast_rate,
                       '--qr-side', qr_side, '--pitch-up', pitch_up,
                       '--max-width', max_width],
            output='screen',
        ),
    ])
