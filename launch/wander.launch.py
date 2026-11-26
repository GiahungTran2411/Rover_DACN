import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
PC = os.path.join(ROOT, 'pc')
LAUNCH = os.path.join(ROOT, 'launch')


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('linear_scale', default_value='1.0'),
        DeclareLaunchArgument('angular_scale', default_value='1.0'),
        DeclareLaunchArgument('use_imu', default_value='true'),
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.10'),
        DeclareLaunchArgument('forward_speed', default_value='0.22'),
        DeclareLaunchArgument('turn_speed', default_value='1.3'),
        DeclareLaunchArgument('stop_dist', default_value='0.40', description='m: gần vật cản trước mặt hơn mức này thì quay'),
        DeclareLaunchArgument('random_turn_period', default_value='12.0', description='s, 0 = tắt rẽ ngẫu nhiên'),

        # ESP32 bridge + odom + SLAM + RViz (mapping)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(LAUNCH, 'mapping.launch.py')),
            launch_arguments={'slam': 'true', 'rviz': 'true',
                              'linear_scale': lc('linear_scale'), 'angular_scale': lc('angular_scale'),
                              'use_imu': lc('use_imu'), 'laser_x': lc('laser_x'), 'laser_z': lc('laser_z')}.items()),

        # đợi bridge + SLAM lên rồi mới cho xe chạy
        TimerAction(period=6.0, actions=[
            ExecuteProcess(cmd=['python3', os.path.join(PC, 'wander.py'), '--ros-args',
                                '-p', ['forward_speed:=', lc('forward_speed')],
                                '-p', ['turn_speed:=', lc('turn_speed')],
                                '-p', ['stop_dist:=', lc('stop_dist')],
                                '-p', ['random_turn_period:=', lc('random_turn_period')]],
                           output='screen'),
        ]),
    ])
