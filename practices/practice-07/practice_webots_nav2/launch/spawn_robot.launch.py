import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


LEFTOVERS = [
    'webots_ros2_driver/driver',
    'webots_tcp_client.py',
    'robot_state_publisher/robot_state_publisher',
    'tf2_ros/static_transform_publisher',
    'controller_manager/spawner',
    'nav2_map_server/map_server',
    'nav2_amcl/amcl',
    'nav2_lifecycle_manager/lifecycle_manager',
    'nav2_controller/controller_server',
    'nav2_planner/planner_server',
    'nav2_behaviors/behavior_server',
    'nav2_bt_navigator/bt_navigator',
    'rviz2/rviz2',
]


def kill_leftovers(*_args, **_kwargs):
    for pattern in LEFTOVERS:
        subprocess.run(['pkill', '-f', pattern], check=False)
    time.sleep(1.0)
    for pattern in LEFTOVERS:
        subprocess.run(['pkill', '-9', '-f', pattern], check=False)


def generate_launch_description():
    kill_leftovers()
    package_dir = get_package_share_directory('practice_webots_nav2')
    turtlebot_dir = get_package_share_directory('webots_ros2_turtlebot')
    bringup_dir = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)
    params = os.path.join(package_dir, 'config', 'nav2_params.yaml')
    world = os.path.join(package_dir, 'worlds', 'my_world_0.wbt')
    webots = WebotsLauncher(world=world, mode=LaunchConfiguration('mode'), ros2_supervisor=False)

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[{
            'robot_description': '<robot name=""><link name="base_link"/></robot>',
            'use_sim_time': use_sim_time,
        }],
    )
    footprint = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
    )
    supervisor = WebotsController(
        robot_name='ground_truth_supervisor', respawn=True,
        parameters=[{
            'robot_description': os.path.join(package_dir, 'urdf', 'ground_truth_supervisor.urdf'),
            'use_sim_time': use_sim_time,
        }],
    )
    robot = WebotsController(
        robot_name='TurtleBot3Burger', respawn=True,
        parameters=[{
            'robot_description': os.path.join(turtlebot_dir, 'resource', 'turtlebot_webots.urdf'),
            'use_sim_time': use_sim_time, 'set_robot_state_publisher': True,
        }, os.path.join(turtlebot_dir, 'resource', 'ros2control.yml')],
        remappings=[('/diffdrive_controller/cmd_vel', '/cmd_vel'),
                    ('/diffdrive_controller/odom', '/odom')],
    )
    timeout = ['--controller-manager-timeout', '50']
    controllers = [
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['diffdrive_controller',
                        '--controller-ros-args=-p diffdrive_controller:wheel_separation_multiplier:=1.1'] + timeout),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster'] + timeout),
    ]
    waiting = WaitForControllerConnection(target_driver=robot, nodes_to_start=controllers)

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': os.path.join(package_dir, 'maps', 'my_world.yaml'),
            'params_file': params, 'use_sim_time': use_sim_time,
            'autostart': 'true', 'use_composition': 'False',
        }.items(),
    )
    nav_nodes = [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time,
                                  'FollowPath.batch_size': LaunchConfiguration('batch_size')}],
             remappings=[('cmd_vel', '/cmd_vel')]),
        Node(package='nav2_planner', executable='planner_server', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}]),
        Node(package='nav2_behaviors', executable='behavior_server', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}],
             remappings=[('cmd_vel', '/cmd_vel')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', output='screen',
             parameters=[params, {
                 'use_sim_time': use_sim_time,
                 'default_nav_to_pose_bt_xml': os.path.join(
                     package_dir, 'behavior_trees', 'navigate_to_pose_w_replanning_and_recovery.xml'),
                 'default_nav_through_poses_bt_xml': os.path.join(
                     package_dir, 'behavior_trees', 'navigate_through_poses_w_replanning_and_recovery.xml'),
             }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                          'node_names': ['controller_server', 'planner_server',
                                         'behavior_server', 'bt_navigator']}]),
    ]
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(package_dir, 'rviz', 'config.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='realtime'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('batch_size', default_value='1000'),
        webots, state_publisher, footprint, supervisor, robot, waiting,
        RegisterEventHandler(OnProcessExit(
            target_action=controllers[0], on_exit=[localization, *nav_nodes])),
        rviz,
        RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=kill_leftovers)])),
    ])
