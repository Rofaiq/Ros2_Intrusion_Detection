"""Run the full detection experiment and write a results table.

  ros2 launch robot_ids experiment.launch.py
  ros2 launch robot_ids experiment.launch.py graph_checks:=false trials:=5 baseline_s:=120

Record training data for the learned detectors (no alarms, labelled
feature windows in features.csv), then test the trained models:
  ros2 launch robot_ids experiment.launch.py detectors:=none record:=true baseline_s:=600
  ros2 launch robot_ids experiment.launch.py detectors:=learned graph_checks:=false

With Nav2 patrolling waypoints instead of the scripted wanderer, plus
navigation damage per attack (monitor on, then off):
  ros2 launch robot_ids experiment.launch.py nav:=true graph_checks:=false
  ros2 launch robot_ids experiment.launch.py nav:=true detectors:=none

Starts the simulation, monitor and gate, a scripted driver, and the
experiment runner; everything shuts down when the runner is finished.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def default_map():
    """The turtlebot3_world map, as nav.launch.py picks it."""
    for package, path in (('nav2_bringup', ('maps', 'turtlebot3_world.yaml')),
                          ('turtlebot3_navigation2', ('map', 'map.yaml'))):
        try:
            candidate = os.path.join(get_package_share_directory(package), *path)
        except PackageNotFoundError:
            continue
        if os.path.exists(candidate):
            return candidate
    return ''


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('robot_ids'), 'launch')
    sim_launch = os.path.join(launch_dir, 'sim.launch.py')
    nav_launch = os.path.join(launch_dir, 'nav.launch.py')
    nav = LaunchConfiguration('nav')
    ids_args = {
        'graph_checks': LaunchConfiguration('graph_checks'),
        'detectors': LaunchConfiguration('detectors'),
        'model': LaunchConfiguration('model'),
    }
    runner = Node(
        package='robot_ids',
        executable='experiment',
        name='ids_experiment',
        # Launch arguments are strings; '60' would become an int parameter
        # and crash a node that declared baseline_s as a float.
        parameters=[{
            'use_sim_time': True,
            'trials': ParameterValue(LaunchConfiguration('trials'), value_type=int),
            'baseline_s': ParameterValue(LaunchConfiguration('baseline_s'), value_type=float),
            'record_features': ParameterValue(LaunchConfiguration('record'), value_type=bool),
            'nav_metrics': ParameterValue(nav, value_type=bool),
            'map_yaml': LaunchConfiguration('map'),
        }],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('graph_checks', default_value='true'),
        DeclareLaunchArgument('trials', default_value='10'),
        DeclareLaunchArgument('baseline_s', default_value='300.0'),
        DeclareLaunchArgument('detectors', default_value='rules',
                              description='rules, learned, all or none'),
        DeclareLaunchArgument('model', default_value='~/ids_models/model.json'),
        DeclareLaunchArgument('record', default_value='false',
                              description='true: save labelled feature windows'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='true: Nav2 patrols waypoints instead of the wanderer'),
        DeclareLaunchArgument('map', default_value=default_map()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_launch),
                                 launch_arguments=ids_args.items(),
                                 condition=UnlessCondition(nav)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav_launch),
                                 launch_arguments={**ids_args,
                                                   'map': LaunchConfiguration('map')}.items(),
                                 condition=IfCondition(nav)),
        Node(
            package='robot_ids',
            executable='driver',
            name='driver',
            parameters=[{'use_sim_time': True}],
            output='screen',
            condition=UnlessCondition(nav),
        ),
        Node(
            package='robot_ids',
            executable='patrol',
            name='patrol',
            parameters=[{'use_sim_time': True}],
            output='screen',
            condition=IfCondition(nav),
        ),
        runner,
        RegisterEventHandler(OnProcessExit(
            target_action=runner,
            on_exit=[EmitEvent(event=Shutdown(reason='experiment finished'))])),
    ])
