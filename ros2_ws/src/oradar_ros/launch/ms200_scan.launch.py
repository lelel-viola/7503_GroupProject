#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node

'''
parameters=[
        {'device_model': 'MS200'},
        {'frame_id': 'laser_frame'},
        {'scan_topic': 'MS200/scan'},
        {'port_name': '/dev/oradar'},
        {'baudrate': 230400},
        {'angle_min': 0.0},
        {'angle_max': 360.0},
        {'range_min': 0.05},
        {'range_max': 20.0},
        {'clockwise': False},
        {'motor_speed': 10}
      ]
'''

def generate_launch_description():
  # LiDAR publisher node
  ordlidar_node = Node(
      package='oradar_lidar',
      # ROS 2 changed these keywords in Galactic: node_executable/node_name
      # are gone in Jazzy and raise
      # "Node.__init__() missing 1 required keyword-only argument: 'executable'".
      executable='oradar_scan',
      name='MS200',
      output='screen',
      parameters=[
        {'device_model': 'MS200'},
        {'frame_id': 'lidar'},
        {'scan_topic': '/scan'},
        {'port_name': '/dev/oradar'},
        {'baudrate': 230400},
        {'angle_min': 0.0},
        {'angle_max': 360.0},
        {'range_min': 0.05},
        {'range_max': 20.0},
        {'clockwise': False},
        {'motor_speed': 10}
      ]
  )

  # base_link -> lidar.  From the 2026-11-18 CAR CAD (model-URDF/URDF/7503car):
  # lidar_link sits 0.038 m above base_link and laser_frame another 0.0268 m up,
  # i.e. 0.0648 m above base_link.  The scan plane is 0.117 m above the floor
  # because base_link is 0.0522 m up (wheel radius 0.0324 + axle offset 0.0198).
  # The vendor default (0.18 m) is for a taller TurtleBot stack; the old 0.093 m
  # was the height above the FLOOR, not above base_link.
  base_link_to_laser_tf_node = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='base_link_to_base_laser',
    arguments=['0','0','0.0648','0','0','0','base_link','lidar']
  )


  # Define LaunchDescription variable
  ord = LaunchDescription()

  ord.add_action(ordlidar_node)
  ord.add_action(base_link_to_laser_tf_node)

  return ord
