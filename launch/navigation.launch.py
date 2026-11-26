import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
PC = os.path.join(ROOT, 'pc')
CFG = os.path.join(ROOT, 'config')
LAUNCH = os.path.join(ROOT, 'launch')


def generate_launch_description():
    lc = LaunchConfiguration
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('linear_scale', default_value='1.0'),
        DeclareLaunchArgument('angular_scale', default_value='1.0'),
        DeclareLaunchArgument('use_imu', default_value='true'),
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.10'),
        DeclareLaunchArgument('explore', default_value='true', description='tự khám phá bản đồ'),
        DeclareLaunchArgument('roam', default_value='false', description='tự đi khắp bản đồ, không cần điểm đến (dùng với explore:=false)'),
        DeclareLaunchArgument('save_map_path', default_value="''", description='lưu bản đồ khi khám phá xong'),
        DeclareLaunchArgument('show_rviz', default_value='true', description='mở RViz'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(CFG, 'view.rviz'),
                              description='view.rviz: bản đồ gọn | nav2.rviz: có costmap'),

        # ESP32 bridge + odom + TF laser + slam_toolbox (không mở RViz của bước mapping)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(LAUNCH, 'mapping.launch.py')),
            launch_arguments={'slam': 'true', 'rviz': 'false',
                              'linear_scale': lc('linear_scale'), 'angular_scale': lc('angular_scale'),
                              'use_imu': lc('use_imu'), 'laser_x': lc('laser_x'), 'laser_z': lc('laser_z')}.items()),

        # Nav2: planner + controller + costmap + behavior (+ velocity_smoother -> /cmd_vel)
        TimerAction(period=3.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={'params_file': os.path.join(CFG, 'nav2_params.yaml'),
                                  'use_sim_time': 'false', 'autostart': 'true'}.items()),
        ]),

        # Tự khám phá (đợi Nav2 sẵn sàng nên bật sau)
        TimerAction(period=8.0, actions=[
            ExecuteProcess(cmd=['python3', os.path.join(PC, 'frontier_explorer.py'), '--ros-args',
                                '-p', ['save_map_path:=', lc('save_map_path')]],
                           output='screen', condition=IfCondition(lc('explore'))),
        ]),

        TimerAction(period=8.0, actions=[
            ExecuteProcess(cmd=['python3', os.path.join(PC, 'roam.py')],
                           output='screen', condition=IfCondition(lc('roam'))),
        ]),

        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', lc('rviz_config')], condition=IfCondition(lc('show_rviz'))),
    ])
