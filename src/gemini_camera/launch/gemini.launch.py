"""Start the original Gemini (USB 2bc5:0614) and its RViz view."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('gemini_camera'), 'rviz', 'gemini.rviz'])
    # Only customize the camera writer. Keep any existing middleware profile.
    env = {}
    if not os.getenv('FASTRTPS_DEFAULT_PROFILES_FILE'):
        profile = 'fastdds_local.xml' if os.getenv('ROS_LOCALHOST_ONLY') == '1' else 'fastdds.xml'
        env['FASTRTPS_DEFAULT_PROFILES_FILE'] = PathJoinSubstitution(
            [FindPackageShare('gemini_camera'), 'config', profile])
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='启动 RViz2，关闭窗口一起停机'),
        DeclareLaunchArgument('enable_color', default_value='true', description='开启彩色流'),
        DeclareLaunchArgument('enable_point_cloud', default_value='true', description='按需发布 XYZ 点云'),
        DeclareLaunchArgument('fps', default_value='30', choices=['5', '10', '15', '30', '60']),
        Node(
            package='gemini_camera', executable='gemini_node', namespace='camera', additional_env=env,
            output='screen', on_exit=Shutdown(reason='Gemini driver exited'),
            parameters=[{
                'enable_color': ParameterValue(LaunchConfiguration('enable_color'), value_type=bool),
                'enable_point_cloud': ParameterValue(
                    LaunchConfiguration('enable_point_cloud'), value_type=bool),
                'fps': ParameterValue(LaunchConfiguration('fps'), value_type=int),
            }],
        ),
        Node(
            package='rviz2', executable='rviz2', arguments=['-d', config],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen', on_exit=Shutdown(reason='RViz closed'),
        ),
    ])
