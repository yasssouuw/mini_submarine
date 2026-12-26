import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('mini_submarine')
    world = os.path.join(share, 'worlds', 'pipe.sdf')
    sim_time = {'use_sim_time': True}
    description = ParameterValue(
        Command(['xacro ', os.path.join(share, 'urdf', 'mini_submarine.urdf.xacro')]), value_type=str)
    headless = LaunchConfiguration('headless')
    gz_flags = PythonExpression(
        ["'-r -s --headless-rendering ' if '", headless, "' == 'true' else '-r '"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [gz_flags, world], 'on_exit_shutdown': 'true'}.items())

    def node(executable, **params):
        return Node(package='mini_submarine', executable=executable, output='screen',
                    parameters=[{**sim_time, **params}])

    # Suivi automatique du robot dans Gazebo, des que l'interface est prete
    track = ('track_mode: FOLLOW, follow_target: {name: "mini_submarine"}, '
             'follow_offset: {x: -0.25, y: -0.45, z: 0.3}, follow_pgain: 1.0, '
             'track_target: {name: "mini_submarine"}, track_pgain: 1.0')
    script = ('for i in $(seq 60); do gz service -l 2>/dev/null | grep -qx /gui/follow && break; '
              'sleep 1; done; sleep 5; for i in 1 2 3; do '
              f"gz topic -t /gui/track -m gz.msgs.CameraTrack -p '{track}'; sleep 3; done")
    follow = TimerAction(period=5.0, condition=UnlessCondition(headless), actions=[
        ExecuteProcess(cmd=['bash', '-c', script], output='log')])

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='auto', description='auto ou manual'),
        DeclareLaunchArgument('speed', default_value='0.2', description='m/s (0.083 a 0.25)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        gazebo,
        follow,
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description, **sim_time}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'pipe_world', '-topic', 'robot_description',
                        '-name', 'mini_submarine', '-z', '0.3']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'), **sim_time}]),
        node('motor_driver.py', mode=LaunchConfiguration('mode'),
             speed=ParameterValue(LaunchConfiguration('speed'), value_type=float)),
        node('localization.py'), node('hydrophone_node.py'), node('lms_filter.py'),
        node('leak_classifier.py'), node('camera_node.py'), node('event_logger.py'),
        node('map_export.py'), node('scene_markers.py'),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'simulation.rviz')],
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
