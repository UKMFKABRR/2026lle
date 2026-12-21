"""LLE in Gazebo Fortress under dual fuzzy sliding-mode (DFSM) control at 1 kHz.

    ros2 launch lle_dfsm dfsm_sim.launch.py                        # Gazebo window, real time
    ros2 launch lle_dfsm dfsm_sim.launch.py headless:=true fast:=true   # for the Bayesian search
    ros2 launch lle_dfsm dfsm_sim.launch.py ranges:=<file.yaml>      # ranges from bo_range_search

Uses the robot model of the `lle` package unchanged (xacro arguments only). The trials of the
Bayesian search are driven by `ros2 run lle_dfsm bo_range_search --backend gazebo`.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def controllers_file(context):
    """Merge an optional ranges YAML into the controller YAML that the gz plugin reads."""
    import tempfile
    import yaml
    base = LaunchConfiguration('controllers').perform(context)
    ranges = LaunchConfiguration('ranges').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    with open(base) as f:
        cfg = yaml.safe_load(f)
    params = cfg['dfsm_controller']['ros__parameters']
    if ranges:
        with open(ranges) as f:
            extra = yaml.safe_load(f)
        params.update(extra.get('dfsm_controller', {}).get('ros__parameters', extra))
    if mode:
        params['mode'] = mode
    out = tempfile.NamedTemporaryFile('w', prefix='lle_dfsm_', suffix='.yaml', delete=False)
    yaml.safe_dump(cfg, out)
    out.close()
    return out.name


def launch_setup(context):
    lle = get_package_share_directory('lle')
    use_sim_time = {'use_sim_time': True}
    cfg = controllers_file(context)
    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', os.path.join(lle, 'urdf', 'lle.urdf.xacro'),
        ' controllers_file:=', cfg]), value_type=str)

    headless = LaunchConfiguration('headless').perform(context) == 'true'
    world = LaunchConfiguration('world').perform(context)
    if not world:
        share = get_package_share_directory('lle_dfsm')
        fast = LaunchConfiguration('fast').perform(context) == 'true'
        world = (os.path.join(share, 'worlds', 'lle_dfsm_rig.sdf') if fast
                 else os.path.join(lle, 'worlds', 'lle_rig.sdf'))
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f"-r -v 2 {'-s ' if headless else ''}{world}",
                          'gz_version': '6'}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description}, use_sim_time])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'lle',
                            '-z', LaunchConfiguration('spawn_z')])
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    timeout = ['--controller-manager', '/controller_manager', '--controller-manager-timeout', '60']
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster'] + timeout)
    dfsm = Node(package='controller_manager', executable='spawner', output='screen',
                arguments=['dfsm_controller'] + timeout)
    return [
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.path.dirname(lle)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(lle)),
        gazebo, clock, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[dfsm])),
    ]


def generate_launch_description():
    share = get_package_share_directory('lle_dfsm')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Run gz server only'),
        DeclareLaunchArgument('fast', default_value='false',
                              description='Unthrottled physics (real_time_factor 0)'),
        DeclareLaunchArgument('world', default_value='', description='Override the world file'),
        DeclareLaunchArgument('spawn_z', default_value='1.0', description='Rig height (m)'),
        DeclareLaunchArgument('controllers',
                              default_value=os.path.join(share, 'config', 'dfsm_controllers.yaml')),
        DeclareLaunchArgument('ranges', default_value='',
                              description='YAML with ranges_hip / ranges_knee from the search'),
        DeclareLaunchArgument('mode', default_value='',
                              description='dual | gain | layer | fixed (overrides the YAML)'),
        OpaqueFunction(function=launch_setup),
    ])
