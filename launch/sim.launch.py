import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = share('linebot_sim')
    world = os.path.join(pkg, 'worlds', 'track.sdf')
    urdf = os.path.join(pkg, 'urdf', 'linebot.urdf')

    def num(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    args = [
        DeclareLaunchArgument('spawn_x', default_value='-0.05'),
        DeclareLaunchArgument('spawn_y', default_value='-0.45'),
        DeclareLaunchArgument('kp', default_value='1.2'),
        DeclareLaunchArgument('kd', default_value='2.2'),
        DeclareLaunchArgument('base_pwm', default_value='170.0'),
        DeclareLaunchArgument('tune', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='true = drive by keyboard instead'),
        DeclareLaunchArgument('bump', default_value='true'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-file', urdf, '-name', 'linebot',
                            '-x', LaunchConfiguration('spawn_x'),
                            '-y', LaunchConfiguration('spawn_y'),
                            '-z', '0.03'])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                             '/line_camera@sensor_msgs/msg/Image[gz.msgs.Image'])

    follower = Node(package='linebot_sim', executable='line_follower',
                    output='screen',
                    parameters=[{'kp': num('kp'), 'kd': num('kd'),
                                 'base_pwm': num('base_pwm')}],
                    condition=UnlessCondition(LaunchConfiguration('teleop')))

    bump = Node(package='linebot_sim', executable='bump.py',
                condition=IfCondition(LaunchConfiguration('bump')))

    tune = Node(package='linebot_sim', executable='tune.py',
                condition=IfCondition(LaunchConfiguration('tune')))

    # teleop needs the keyboard, so it gets its own terminal window
    teleop = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'ros2', 'run', 'teleop_twist_keyboard',
             'teleop_twist_keyboard'],
        condition=IfCondition(LaunchConfiguration('teleop')))

    # give Gazebo a few seconds to open and spawn the bot before the rest
    late = TimerAction(period=5.0, actions=[follower, bump, teleop])
    late = TimerAction(period=5.0, actions=[follower, bump, tune, teleop])

    return LaunchDescription(args + [sim, spawn, bridge, late])