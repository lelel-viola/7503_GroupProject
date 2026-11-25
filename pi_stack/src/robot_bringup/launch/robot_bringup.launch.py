"""Start every sensor node on the Raspberry Pi with one command.

    ros2 launch robot_bringup robot_bringup.launch.py

Brings up:
  * Camera Module 3 through camera_ros        -> /camera/image_raw
  * QR scanner                                -> /qr_detected, /qr_detection
  * MS200 lidar through oradar_lidar          -> /scan
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (AndSubstitution, LaunchConfiguration,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    camera_qr_launch = os.path.join(
        get_package_share_directory('qr_scanner'), 'launch',
        'camera_qr.launch.py')
    lidar_launch = os.path.join(
        get_package_share_directory('oradar_lidar'), 'launch',
        'ms200_scan.launch.py')

    width = LaunchConfiguration('width')
    height = LaunchConfiguration('height')
    # The qr_* defaults below are the ones the mission actually uses: this file
    # forwards them to camera_qr.launch.py, so editing that file's defaults alone
    # does nothing.  max_width 640 keeps the plate at native pixels -- a 38.6 mm
    # code is only 85 px at the 0.45 m approach pose, and half of that will not
    # decode.
    decode_rate = LaunchConfiguration('decode_rate')
    camera_x = LaunchConfiguration('camera_x')
    camera_y = LaunchConfiguration('camera_y')
    camera_z = LaunchConfiguration('camera_z')
    camera_yaw = LaunchConfiguration('camera_yaw')
    camera_pitch = LaunchConfiguration('camera_pitch')
    publish_odom_tf = LaunchConfiguration('publish_odom_tf')

    return LaunchDescription([
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('decode_rate', default_value='3.0'),
        DeclareLaunchArgument('max_width', default_value='640',
                              description='decode on a downscaled copy this wide'),

        # Camera mounting on base_link: metres and radians.
        # The QR plate on each rack sits 232.5 mm above the field floor and the
        # robot may be at most 180 mm tall, so the camera mounts around
        # 170 mm and tilts up a few degrees.  Update to the real mount.
        DeclareLaunchArgument('camera_x', default_value='0.1086'),
        DeclareLaunchArgument('camera_y', default_value='0.0'),
        DeclareLaunchArgument('camera_z', default_value='0.1317'),
        DeclareLaunchArgument('camera_yaw', default_value='0.0'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0'),

        # The reference chassis firmware publishes nav_msgs/Odometry on /odom_raw
        # (frames odom_frame -> base_footprint, unsynced stamps) and no TF.
        # With publish_odom_tf:=true robot_bringup runs
        #   * odom_to_tf : /odom_raw -> corrected /odom + TF odom -> base_link
        #   * lift_bridge: /lift_cmd ("up"/"down") -> servo_s1 angle
        # Enable it on the real robot; keep it off when fake_base is running,
        # because both nodes would broadcast odom -> base_link.
        DeclareLaunchArgument('publish_odom_tf', default_value='false'),
        DeclareLaunchArgument(
            'start_lift', default_value='true',
            description='run the /lift_cmd -> servo_s1 bridge (独立于 odom TF)'),
        DeclareLaunchArgument('odom_raw_topic', default_value='/odom_raw'),
        # Set serial_port:=/dev/esp32 when the board runs serial_firmware: one
        # node then owns /cmd_vel, /odom_raw and the lift servo, and lift_bridge
        # must stay out of the way (it would publish servo_s1 to nobody).
        DeclareLaunchArgument(
            'serial_publish_odom', default_value='true',
            description='serial_base publishes /odom_raw from the encoders '
                        '(false when fake_base provides the odometry)'),
        DeclareLaunchArgument(
            'serial_port', default_value='',
            description='chassis on serial_firmware (e.g. /dev/esp32); '
                        'empty = micro-ROS board'),
        DeclareLaunchArgument('qr_side', default_value='0.0386',
                              description='printed QR code side [m] - MEASURE'),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_camera',
            arguments=[camera_x, camera_y, camera_z,
                       camera_yaw, camera_pitch, '0.0',
                       'base_link', 'camera_link'],
        ),

        Node(
            package='robot_bringup',
            executable='odom_to_tf.py',
            name='odom_to_tf',
            output='screen',
            parameters=[{
                'odom_topic': LaunchConfiguration('odom_raw_topic'),
                'output_topic': '/odom',
                'odom_frame': 'odom',
                'base_frame': 'base_link',
            }],
            condition=IfCondition(publish_odom_tf),
        ),

        # The lift bridge used to be gated on publish_odom_tf, which is a
        # decision about /odom + TF and has nothing to do with the servo. On the
        # field that meant "no --odom-tf" silently disabled the lift: every dock
        # ended in "lift not acknowledged" and no rack was ever delivered.
        Node(
            package='robot_bringup',
            executable='lift_bridge.py',
            name='lift_bridge',
            output='screen',
            condition=IfCondition(AndSubstitution(
                LaunchConfiguration('start_lift'),
                PythonExpression(["'", LaunchConfiguration('serial_port'),
                                  "' == ''"]))),
        ),

        # serial_firmware driver: /cmd_vel -> "V ...", "O ..." -> /odom_raw,
        # /lift_cmd -> "S ..." + /lift_state.  odom_to_tf above still turns
        # /odom_raw into /odom + TF, so Nav2 sees the same topics either way.
        Node(
            package='robot_bringup',
            executable='serial_base.py',
            name='serial_base',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('serial_port'),
                'odom_topic': LaunchConfiguration('odom_raw_topic'),
                # bench runs let fake_base own /odom; the encoders stay quiet
                'publish_odom': ParameterValue(
                    LaunchConfiguration('serial_publish_odom'),
                    value_type=bool),
            }],
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('serial_port'), "' != ''"])),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_qr_launch),
            launch_arguments={
                'width': width,
                'height': height,
                'decode_rate': decode_rate,
                'qr_side': LaunchConfiguration('qr_side'),
                'max_width': LaunchConfiguration('max_width'),
                # camera_pitch is negative for "tilted up"; the QR node wants +up
                'pitch_up': PythonExpression(['-1.0 * ', camera_pitch]),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(lidar_launch),
        ),

        # The vendor driver never sends SET_RUN_MODE when it starts without
        # data, so an MS200 that powered up stopped stays silent forever.
        # The watchdog re-sends the run command whenever /scan dries up.
        Node(
            package='robot_bringup',
            executable='lidar_watchdog.py',
            name='lidar_watchdog',
            output='screen',
        ),
    ])
