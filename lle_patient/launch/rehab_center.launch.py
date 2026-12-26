"""Gait-training rehabilitation centre: the patient in the LLE on a treadmill under a
body-weight-support gantry, with animated Gazebo actors (therapists, other patients, a visitor).

    ros2 launch lle_patient rehab_center.launch.py
    ros2 launch lle_patient rehab_center.launch.py auto_start:=true plotter:=false
    ros2 launch lle_patient rehab_center.launch.py actor_media:=/path/to/folder/with/dae

Same nodes and arguments as patient_sim.launch.py (which is unchanged); only the world differs.

Actor animations: walk.dae, stand.dae, talk_b.dae and sitting.dae. They are taken from
'actor_media' (default: the Gazebo Classic media folder /usr/share/gazebo-11/media/models, present
when gazebo11 is installed). If that folder is missing, every actor falls back to the Fuel walking
actor (downloaded once, needs internet), so the standing/talking/sitting actors will walk in place.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CLASSIC_MEDIA = '/usr/share/gazebo-11/media/models'
FUEL_WALK = 'https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae'
ANIMATIONS = ('walk.dae', 'stand.dae', 'talk_b.dae', 'sitting.dae')


def _gazebo(context):
    """Fill the actor media folder into the world template and start Gazebo with it."""
    template = LaunchConfiguration('world').perform(context)
    media = os.path.expanduser(LaunchConfiguration('actor_media').perform(context)).rstrip('/')
    headless = LaunchConfiguration('headless').perform(context) == 'true'

    with open(template) as f:
        world = f.read()
    missing = [a for a in ANIMATIONS if not os.path.isfile(os.path.join(media, a))]
    if missing:
        msg = (f'Actor animations {missing} not found in {media}; using the Fuel walking actor '
               'for every actor (install gazebo11 media or set actor_media:=<folder>).')
        for a in ANIMATIONS:
            world = world.replace(f'@ACTOR_MEDIA@/{a}', FUEL_WALK)
    else:
        msg = f'Actor animations from {media}'
    world = world.replace('@ACTOR_MEDIA@', media)

    out = tempfile.NamedTemporaryFile('w', prefix='rehab_center_', suffix='.sdf', delete=False)
    out.write(world)
    out.close()

    gz_args = f"-r -v 2 {'-s ' if headless else ''}{out.name}"
    return [
        LogInfo(msg=msg),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'gz_version': '6'}.items()),
    ]


def generate_launch_description():
    lle = get_package_share_directory('lle')
    pkg = get_package_share_directory('lle_patient')
    sim_time = {'use_sim_time': True}

    args = [
        DeclareLaunchArgument('headless', default_value='false', description='Run gz server only'),
        DeclareLaunchArgument('lle_gui', default_value='true', description='Gait command GUI (lle)'),
        DeclareLaunchArgument('plotter', default_value='true', description='Desired vs actual window'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'rehab_center.sdf'),
                              description='World template (@ACTOR_MEDIA@ is filled in)'),
        DeclareLaunchArgument('actor_media', default_value=CLASSIC_MEDIA,
                              description='Folder holding walk/stand/talk_b/sitting.dae'),
        DeclareLaunchArgument('spawn_z', default_value='0.25',
                              description='Rig height (m); 0.25 keeps the feet just above the '
                                          'treadmill belt (belt top at 0.10 m)'),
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
        OpaqueFunction(function=_gazebo), clock, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ctrl])),
        RegisterEventHandler(OnProcessExit(target_action=ctrl, on_exit=[gait, gui, plotter])),
        rviz,
    ])
