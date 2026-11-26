import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
PC = os.path.join(ROOT, 'pc')
CFG = os.path.join(ROOT, 'config')


def generate_launch_description():
    lc = LaunchConfiguration
    slam_launch = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('linear_scale', default_value='1.0', description='tốc độ thực / tốc độ lệnh'),
        DeclareLaunchArgument('angular_scale', default_value='1.0', description='chỉ dùng khi KHÔNG có IMU'),
        DeclareLaunchArgument('use_imu', default_value='true', description='lấy góc quay từ IMU'),
        DeclareLaunchArgument('laser_x', default_value='0.0', description='LiDAR cách tâm xe về phía trước (m)'),
        DeclareLaunchArgument('laser_z', default_value='0.10', description='độ cao LiDAR (m)'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),

        ExecuteProcess(cmd=['python3', os.path.join(PC, 'rover_bridge.py')], output='screen'),
        ExecuteProcess(cmd=['python3', os.path.join(PC, 'open_loop_odom.py'), '--ros-args',
                            '-p', ['linear_scale:=', lc('linear_scale')],
                            '-p', ['angular_scale:=', lc('angular_scale')],
                            '-p', ['use_imu:=', lc('use_imu')]], output='screen'),

        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_laser',
             arguments=['--x', lc('laser_x'), '--y', '0', '--z', lc('laser_z'),
                        '--yaw', '0', '--pitch', '0', '--roll', '0',
                        '--frame-id', 'base_link', '--child-frame-id', 'laser_link']),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={'slam_params_file': os.path.join(CFG, 'slam_toolbox.yaml'),
                              'use_sim_time': 'false'}.items(),
            condition=IfCondition(lc('slam'))),

        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(CFG, 'mapping.rviz')], condition=IfCondition(lc('rviz'))),
    ])
