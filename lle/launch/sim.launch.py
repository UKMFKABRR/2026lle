"""Gazebo Fortress (ROS 2 Humble) simulation of the LLE with ros2_control, gait generator and GUI.

    ros2 launch lle sim.launch.py                 # Gazebo GUI + Tkinter GUI
    ros2 launch lle sim.launch.py headless:=true  # no Gazebo window (server only)
    ros2 launch lle sim.launch.py lle_gui:=false rviz:=true

Replaces ROS 1 lle_gazebo/launch/lle_gazebo.launch + lle_control/launch/lle_control.launch.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('lle')
    use_sim_time = {'use_sim_time': True}

    args = [
        DeclareLaunchArgument('headless', default_value='false', description='Run gz server only'),
        DeclareLaunchArgument('lle_gui', default_value='true', description='Start the Tkinter GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz 2'),
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'lle_rig.sdf')),
        DeclareLaunchArgument('spawn_z', default_value='1.0', description='Height of the rig frame (m)'),
        DeclareLaunchArgument('gait_params', default_value=os.path.join(pkg, 'config', 'gait_params.yaml')),
        DeclareLaunchArgument('controllers', default_value=os.path.join(pkg, 'config', 'controllers.yaml')),
        DeclareLaunchArgument('auto_start', default_value='false', description='Start walking immediately'),
        DeclareLaunchArgument('out_dir', default_value='~/lle_data', description='GUI recording folder'),
    ]

    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', os.path.join(pkg, 'urdf', 'lle.urdf.xacro'),
        ' controllers_file:=', LaunchConfiguration('controllers')]), value_type=str)

    gz_args = PythonExpression([
        "'-r -v 2 ' + ('-s ' if '", LaunchConfiguration('headless'), "' == 'true' else '') + '",
        LaunchConfiguration('world'), "'"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'gz_version': '6'}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description}, use_sim_time])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'lle',
                            '-z', LaunchConfiguration('spawn_z')])

    clock_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                          '--controller-manager-timeout', '60'])
    gait_ctrl = Node(package='controller_manager', executable='spawner', output='screen',
                     arguments=['gait_controller', '--controller-manager', '/controller_manager',
                                '--controller-manager-timeout', '60'])

    gait_gen = Node(package='lle', executable='gait_generator', name='gait_generator', output='screen',
                    parameters=[LaunchConfiguration('gait_params'), use_sim_time,
                                {'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool)}])

    gui = Node(package='lle', executable='lle_gui', output='screen',
               arguments=['--out-dir', LaunchConfiguration('out_dir')],
               parameters=[use_sim_time], condition=IfCondition(LaunchConfiguration('lle_gui')))

    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(pkg, 'rviz', 'lle.rviz')],
                parameters=[use_sim_time], condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(args + [
        # Fortress reads IGN_GAZEBO_RESOURCE_PATH; GZ_SIM_RESOURCE_PATH is its newer name
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.path.dirname(pkg)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg)),
        gazebo, clock_bridge, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[gait_ctrl])),
        RegisterEventHandler(OnProcessExit(target_action=gait_ctrl, on_exit=[gait_gen, gui])),
        rviz,
    ])
