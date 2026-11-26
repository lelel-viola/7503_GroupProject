#!/bin/bash
# stop every sensor process; the robot must be left with nothing running
for pat in 'ros2 launch robot_bringup' 'robot_bringup/lib' 'camera_ros/lib' \
           'oradar_lidar/lib' 'odom_to_tf' 'serial_base' 'lidar_watchdog' \
           'tools/lidar_pose.py' 'tools/real_feed.py' 'static_transform_publisher'; do
    pkill -9 -f "$pat" 2>/dev/null
done
sleep 3
left=$(ps -eo args | grep -E 'robot_bringup|camera_ros|oradar|serial_base|lidar_watchdog|odom_to_tf|lidar_pose|real_feed|static_transform' | grep -v grep | wc -l)
echo "processes left: $left"
ps -eo args | grep -E 'robot_bringup|camera_ros|oradar|serial_base|lidar_watchdog|odom_to_tf|lidar_pose|real_feed|static_transform' | grep -v grep | cut -c1-100
