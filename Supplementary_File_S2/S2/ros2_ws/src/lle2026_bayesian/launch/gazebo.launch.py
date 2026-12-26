"""Launch the UKM 2026lle suspended rig in Fortress with one trajectory source.

Gazebo tracks angular trajectories using the upstream effort PID. The paper's
voltage command stays inside the independent, degree-based DFSM simulation.
"""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent, ExecuteProcess,
    OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _after_success(process, name, next_action):
    """A failed spawn must never start the next controller or gait publisher."""
    def advance(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError(f'{name} exited with status {event.returncode}')
        return [next_action]

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=advance))


def _start(context):
    import xacro

    def value(name):
        return LaunchConfiguration(name).perform(context)

    def enabled(name):
        return value(name) == 'true'

    patient = enabled('patient')
    model = 'lle_patient' if patient else 'lle'
    lle = Path(get_package_share_directory('lle'))
    model_dir = Path(get_package_share_directory(model))
    config = 'controllers_patient.yaml' if patient else 'controllers.yaml'
    mappings = {'controllers_file': str(model_dir / 'config' / config)}
    if patient:
        # Same limits and default 70 kg mannequin as upstream patient_sim.launch.py.
        mappings.update(hip_knee_effort='150.0', ankle_effort='60.0')
    urdf = model_dir / 'urdf' / (model + '.urdf.xacro')
    xml = xacro.process_file(str(urdf), mappings=mappings).toxml()
    plugins = ET.fromstring(xml).findall('./ros2_control/hardware/plugin')
    if len(plugins) != 1 or plugins[0].text.strip() != 'gz_ros2_control/GazeboSimSystem':
        raise RuntimeError('This launch requires the 2026lle GazeboSimSystem model.')

    ranges = Path(value('ranges')).expanduser().resolve()
    if not ranges.is_file():
        raise FileNotFoundError(f'No Bayesian ranges file at {ranges}')
    world = lle / 'worlds' / 'lle_rig.sdf'
    # Use an argv vector, preserving literal paths. Fortress is Gazebo Sim 6.
    args = ['ign', 'gazebo', '--force-version', '6', '-r', '-v', '2']
    if enabled('headless'):
        args.append('-s')
    gazebo = ExecuteProcess(cmd=args + [str(world)], output='screen')
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'use_sim_time': True, 'robot_description': ParameterValue(xml, value_type=str)}])
    clock = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'])
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'lle_rig', '-topic', '/robot_description', '-name', model,
                   '-z', '0.15' if patient else '1.0'])

    def spawner(name):
        return Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=[name, '-c', '/controller_manager', '--controller-manager-timeout', '60'])

    state = spawner('joint_state_broadcaster')
    control = spawner('gait_controller')
    gait = Node(
        package='lle2026_bayesian', executable='bayesian_gait', output='screen',
        parameters=[{
            'use_sim_time': True,
            'ranges_file': ParameterValue(str(ranges), value_type=str),
            'mode': value('mode'), 'seed': int(value('seed')),
            'autostart': enabled('autostart'), 'repeat': enabled('repeat'),
            'exit_on_finish': enabled('exit_on_finish'), 'patient': patient,
            'out_dir': ParameterValue(os.path.expanduser(value('out_dir')), value_type=str),
        }])

    def finished(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError(f'bayesian_gait exited with status {event.returncode}')
        return [TimerAction(period=0.5, actions=[
            EmitEvent(event=Shutdown(reason='Bayesian simulation complete'))])]

    partition = 'lle2026_bayesian_' + str(os.getpid())
    plugin_dir = str(Path(get_package_prefix('gz_ros2_control')) / 'lib')
    return [
        AppendEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', plugin_dir),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugin_dir),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('IGN_PARTITION', partition),
        SetEnvironmentVariable('GZ_PARTITION', partition),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(lle.parent)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(lle.parent)),
        # Register handlers first so an immediate process failure cannot be missed.
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo closed'))])),
        _after_success(spawn, 'Gazebo model creation', state),
        _after_success(state, 'joint_state_broadcaster', control),
        _after_success(control, 'gait_controller', gait),
        RegisterEventHandler(OnProcessExit(target_action=gait, on_exit=finished)),
        gazebo, clock, rsp, spawn,
    ]


def generate_launch_description():
    package = Path(get_package_share_directory('lle2026_bayesian'))

    def flag(name, default, description):
        return DeclareLaunchArgument(name, choices=['true', 'false'],
                                     default_value=default, description=description)

    return LaunchDescription([
        flag('headless', 'false', 'Run the physics server without the Gazebo window.'),
        flag('patient', 'false', 'Use the upstream lle_patient 70 kg simulation model.'),
        flag('autostart', 'true', 'Start the gait when both controllers are active.'),
        flag('repeat', 'false', 'Repeat the trajectory until stopped.'),
        flag('exit_on_finish', 'true', 'Close Gazebo when a single trial completes.'),
        DeclareLaunchArgument('ranges', default_value=str(package / 'config' / 'ranges.json')),
        DeclareLaunchArgument('mode', default_value='dual',
                              choices=['dual', 'fixed', 'gain', 'layer']),
        DeclareLaunchArgument('seed', default_value='7'),
        DeclareLaunchArgument('out_dir', default_value='~/lle2026_results'),
        OpaqueFunction(function=_start),
    ])
