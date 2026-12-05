"""LLE worn by a patient in Gazebo Fortress, with the gait GUI and a trajectory window.

    ros2 launch lle_patient patient_sim.launch.py
    ros2 launch lle_patient patient_sim.launch.py patient_mass:=80 patient_height:=1.75
    ros2 launch lle_patient patient_sim.launch.py headless:=true lle_gui:=false plotter:=true

Windows: Gazebo (unless headless), the LLE gait GUI from the 'lle' package, and a
separate 'desired vs actual' joint trajectory window from this package.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    lle = get_package_share_directory('lle')
    pkg = get_package_share_directory('lle_patient')
    sim_time = {'use_sim_time': True}

    args = [
        DeclareLaunchArgument('headless', default_value='false', description='Run gz server only'),
        DeclareLaunchArgument('lle_gui', default_value='true', description='Gait command GUI (lle)'),
        DeclareLaunchArgument('plotter', default_value='true', description='Desired vs actual window'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('world', default_value=os.path.join(lle, 'worlds', 'lle_rig.sdf')),
        DeclareLaunchArgument('spawn_z', default_value='0.15',
                              description='Rig height (m); 0.15 keeps the feet just above the floor'),
        DeclareLaunchArgument('patient_mass', default_value='70.0', description='kg'),
        DeclareLaunchArgument('patient_height', default_value='1.67', description='m'),
        DeclareLaunchArgument('hip_knee_effort', default_value='150.0', description='N m limit'),
        DeclareLaunchArgument('ankle_effort', default_value='60.0', description='N m limit'),
        DeclareLaunchArgument('gait_params', default_value=os.path.join(lle, 'config', 'gait_params.yaml')),
        DeclareLaunchArgument('controllers',
                              default_value=os.path.join(pkg, 'config', 'controllers_patient.yaml')),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('out_dir', default_value='~/lle_data'),
    ]

    description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', os.path.join(pkg, 'urdf', 'lle_patient.urdf.xacro'),
        ' controllers_file:=', LaunchConfiguration('controllers'),
        ' patient_mass:=', LaunchConfiguration('patient_mass'),
        ' patient_height:=', LaunchConfiguration('patient_height'),
        ' hip_knee_effort:=', LaunchConfiguration('hip_knee_effort'),
        ' ankle_effort:=', LaunchConfiguration('ankle_effort')]), value_type=str)

    gz_args = PythonExpression([
        "'-r -v 2 ' + ('-s ' if '", LaunchConfiguration('headless'), "' == 'true' else '') + '",
        LaunchConfiguration('world'), "'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'gz_version': '6'}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': description}, sim_time])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'lle_patient',
                            '-z', LaunchConfiguration('spawn_z')])
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '60'])
    jsb, ctrl = spawner('joint_state_broadcaster'), spawner('gait_controller')

    gait = Node(package='lle', executable='gait_generator', name='gait_generator', output='screen',
                parameters=[LaunchConfiguration('gait_params'), sim_time,
                            {'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool)}])
    gui = Node(package='lle', executable='lle_gui', output='screen',
               arguments=['--out-dir', LaunchConfiguration('out_dir')], parameters=[sim_time],
               condition=IfCondition(LaunchConfiguration('lle_gui')))
    plotter = Node(package='lle_patient', executable='trajectory_plotter', output='screen',
                   parameters=[sim_time], condition=IfCondition(LaunchConfiguration('plotter')))
    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(lle, 'rviz', 'lle.rviz')], parameters=[sim_time],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(args + [
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.path.dirname(lle)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(lle)),
        gazebo, clock, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ctrl])),
        RegisterEventHandler(OnProcessExit(target_action=ctrl, on_exit=[gait, gui, plotter])),
        rviz,
    ])
