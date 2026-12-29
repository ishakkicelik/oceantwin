"""Run a scenario in Gazebo Harmonic with the vehicles, sensors and sea of OceanTwin.

    ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=harbor_passage
    ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=fleet gui:=false     # only the camera topics
"""
import re
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    from oceantwin_core.gazebo import write_world

    def value(name):
        return LaunchConfiguration(name).perform(context)
    scenario, seed = value('scenario'), int(value('seed'))
    folder = value('folder') or tempfile.mkdtemp(prefix='oceantwin_gazebo_')
    world = write_world(scenario, folder, None if seed < 0 else seed)
    server = [] if value('gui').lower() in ('true', '1') else ['-s', '--headless-rendering']
    # The cameras of the vehicles have topics such as rov/camera_down
    cameras = ['/' + t for t in re.findall(r'type="camera"><topic>([^/<][^<]*)</topic>', world.read_text(encoding='utf-8'))]
    return [
        ExecuteProcess(cmd=['gz', 'sim', *server, str(world)], output='screen', on_exit=Shutdown()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gazebo_bridge', output='log',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/oceantwin/poses@tf2_msgs/msg/TFMessage]gz.msgs.Pose_V',
                        '/oceantwin/wakes@ros_gz_interfaces/msg/Float32Array]gz.msgs.Float_V',
                        *(f'{c}@sensor_msgs/msg/Image[gz.msgs.Image' for c in [*cameras, '/chase']),
                        *(f'{c}_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' for c in cameras)],
             remappings=[('/oceantwin/poses', '/oceantwin/true_poses')]),
        Node(package='oceantwin_ros', executable='simulator', name='oceantwin', output='screen', emulate_tty=True,
             parameters=[{'scenario': scenario, 'seed': seed, 'use_sim_time': True}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='harbor_passage', description='name of a built-in scenario or a YAML file'),
        DeclareLaunchArgument('seed', default_value='-1', description='-1 takes the seed of the scenario'),
        DeclareLaunchArgument('gui', default_value='true', description='false draws only the pictures of the cameras'),
        DeclareLaunchArgument('folder', default_value='', description='where the world is written, a temporary folder if empty'),
        OpaqueFunction(function=nodes)])
