"""Start the game state machine.

Usage:
    ros2 launch game_manager game_manager.launch.py
    ros2 launch game_manager game_manager.launch.py use_nav2:=false
    ros2 launch game_manager game_manager.launch.py use_docking:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_nav2 = LaunchConfiguration('use_nav2')
    use_docking = LaunchConfiguration('use_docking')
    mission_timeout = LaunchConfiguration('mission_timeout')
    params_file = PathJoinSubstitution([
        FindPackageShare('game_manager'), 'config', 'game_params.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('use_nav2', default_value='true'),
        # false = old behaviour: lift at the approach pose, no docking motion
        DeclareLaunchArgument('use_docking', default_value='true'),
        # The field run is scored over 180 s; a bench rehearsal drives real
        # wheels on a 4-core Pi, which is ~3x slower, so raise it there.
        DeclareLaunchArgument('mission_timeout', default_value='180.0'),
        Node(
            package='game_manager',
            executable='game_manager',
            name='game_manager',
            output='screen',
            parameters=[params_file, {
                'use_nav2': use_nav2,
                'use_docking': ParameterValue(use_docking, value_type=bool),
                'mission_timeout': ParameterValue(mission_timeout,
                                                  value_type=float),
            }],
        ),
    ])
