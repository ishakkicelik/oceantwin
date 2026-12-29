"""Run a scenario with RViz.

    ros2 launch oceantwin_ros sim.launch.py scenario:=harbor_passage
    ros2 launch oceantwin_ros sim.launch.py scenario:=/path/to/my.yaml rviz:=false real_time_factor:=0.0
"""
import tempfile
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    scenario = value('scenario')
    out = [Node(package='oceantwin_ros', executable='simulator', name='oceantwin', output='screen', emulate_tty=True,
                parameters=[{'scenario': scenario, 'real_time_factor': float(value('real_time_factor')),
                             'seed': int(value('seed'))}])]
    if value('rviz').lower() in ('true', '1'):
        from oceantwin_ros.rviz import write
        path = Path(tempfile.mkdtemp(prefix='oceantwin_')) / 'oceantwin.rviz'
        write(scenario, path)
        out.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(path)],
                        parameters=[{'use_sim_time': True}], output='log'))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='rov_inspection', description='name of a built-in scenario or a YAML file'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0', description='0.0 runs as fast as possible'),
        DeclareLaunchArgument('seed', default_value='-1', description='-1 takes the seed of the scenario'),
        OpaqueFunction(function=nodes)])
