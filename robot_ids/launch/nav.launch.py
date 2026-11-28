"""TurtleBot3 world with Nav2 navigating through the safety gate.

  ros2 launch robot_ids nav.launch.py            # add rviz:=true to watch it
  ros2 run robot_ids patrol                      # drive a waypoint loop

Starts the simulation, the monitor and the safety gate (sim.launch.py), then
the Nav2 localisation (map_server, AMCL) and navigation servers. The nodes
are the same as in nav2_bringup, with one change: Nav2's final velocity
command goes to ``cmd_vel_in``, so the safety gate sits between Nav2 and the
robot exactly as it does for teleop.

Needs Nav2 (``sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup``).
Tested on Humble with Gazebo Classic.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Where the TurtleBot3 spawns in turtlebot3_world (turtlebot3_gazebo defaults).
SPAWN_X, SPAWN_Y = -2.0, -0.5


def share(package, *path):
    try:
        return os.path.join(get_package_share_directory(package), *path)
    except PackageNotFoundError:
        return ''


def default_map():
    for candidate in (share('nav2_bringup', 'maps', 'turtlebot3_world.yaml'),
                      share('turtlebot3_navigation2', 'map', 'map.yaml')):
        if candidate and os.path.exists(candidate):
            return candidate
    return ''


def generate_launch_description():
    sim_launch = share('robot_ids', 'launch', 'sim.launch.py')
    params = LaunchConfiguration('params_file')
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    common = [params, {'use_sim_time': True}]

    def nav_node(package, executable, remappings=(), extra=None):
        return Node(package=package, executable=executable, name=executable,
                    output='screen', parameters=common + ([extra] if extra else []),
                    remappings=tf + list(remappings))

    navigation = ['controller_server', 'smoother_server', 'planner_server',
                  'behavior_server', 'bt_navigator', 'waypoint_follower',
                  'velocity_smoother']

    return LaunchDescription([
        DeclareLaunchArgument('graph_checks', default_value='true'),
        DeclareLaunchArgument('detectors', default_value='rules',
                              description='rules, learned, all or none'),
        DeclareLaunchArgument('model', default_value='~/ids_models/model.json'),
        DeclareLaunchArgument('map', default_value=default_map(),
                              description='map of turtlebot3_world'),
        DeclareLaunchArgument('params_file',
                              default_value=share('nav2_bringup', 'params', 'nav2_params.yaml'),
                              description='Nav2 parameters'),
        DeclareLaunchArgument('rviz', default_value='false'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_launch),
                                 launch_arguments={
                                     'graph_checks': LaunchConfiguration('graph_checks'),
                                     'detectors': LaunchConfiguration('detectors'),
                                     'model': LaunchConfiguration('model'),
                                 }.items()),

        # Localisation: the map, and AMCL started at the spawn pose so no
        # one has to click "2D Pose Estimate" in RViz.
        nav_node('nav2_map_server', 'map_server',
                 extra={'yaml_filename': LaunchConfiguration('map')}),
        nav_node('nav2_amcl', 'amcl',
                 extra={'set_initial_pose': True,
                        'initial_pose.x': SPAWN_X, 'initial_pose.y': SPAWN_Y,
                        'initial_pose.z': 0.0, 'initial_pose.yaw': 0.0}),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'amcl']}]),

        # Navigation. Controller and behaviours feed the velocity smoother,
        # whose output goes through the safety gate instead of straight to
        # the robot.
        nav_node('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav_node('nav2_smoother', 'smoother_server'),
        nav_node('nav2_planner', 'planner_server'),
        nav_node('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav_node('nav2_bt_navigator', 'bt_navigator'),
        nav_node('nav2_waypoint_follower', 'waypoint_follower'),
        nav_node('nav2_velocity_smoother', 'velocity_smoother',
                 [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_in')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': navigation}]),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', share('nav2_bringup', 'rviz', 'nav2_default_view.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])
