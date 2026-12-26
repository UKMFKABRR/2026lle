"""Direct, simulation-only Bayesian DFSM. No trajectory controller is loaded."""
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent,
                            ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def share(name):
    return Path(get_package_share_directory(name))


def camera(world, loaded):
    # Native Fortress RGB sensor in the same physics world, with a fixed viewpoint.
    distance, height = (3.15, 1.16) if loaded else (1.96, .84)
    yaw, pitch = -2.56, .095
    x, y = -distance*math.cos(yaw), .08-distance*math.sin(yaw)
    z = height + distance*math.tan(pitch)
    for elem in ET.fromstring(f"""<items>
        <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
          <render_engine>ogre2</render_engine>
        </plugin>
        <model name="study_camera"><static>true</static>
          <pose>{x} {y} {z} 0 {pitch} {yaw}</pose><link name="sensor">
          <sensor name="rgb" type="camera">
            <topic>/dfsm/frame</topic><update_rate>4</update_rate><always_on>true</always_on>
            <camera><horizontal_fov>0.67</horizontal_fov>
            <image><width>960</width><height>1080</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>20</far></clip></camera>
          </sensor></link>
        </model></items>"""):
        world.append(elem)


def start(context):
    def val(k): return LaunchConfiguration(k).perform(context)
    loaded = val("patient")=="true"
    capture = val("camera")=="true"
    model = "lle_patient" if loaded else "lle"
    profile = "mannequin" if loaded else "rig"
    mode = val("mode")
    out=Path(val("out_dir")).expanduser().resolve()
    out.mkdir(parents=True,exist_ok=True)
    if (out/"controllers.yaml").exists() or (out/"samples.csv").exists():
        raise RuntimeError("Choose a fresh output directory")
    src=share("lle2026_dfsm")
    limits=json.loads(Path(val("ranges")).expanduser().read_text())
    drv=yaml.safe_load(Path(val("actuator")).expanduser().read_text())
    if val("lag_ms")!="config":
        drv["lag_s"]=float(val("lag_ms"))/1000.
    box={j:list(map(float,limits[j])) for j in ("hip","knee")}
    max_tau=150. if loaded else 30.
    drive=[float(drv[k]) for k in ("motor_Nm_per_A","ratio","efficiency","lag_s",
                                  "current_cap_A","voltage_cap_V")]
    drive.extend([float(drv[profile][j+"_A_per_V"]) for j in ("hip","knee")])
    drive.append(max_tau)
    if not all(math.isfinite(x) and x>0 for x in drive):
        raise ValueError("Invalid drive")
    cfg={"controller_manager":{"ros__parameters":{
        "update_rate":1000,
        "joint_state_broadcaster":{"type":"joint_state_broadcaster/JointStateBroadcaster"},
        "bayesian_dfsm":{"type":"lle2026_dfsm/Direct"}}},
        "bayesian_dfsm":{"ros__parameters":{
            "use_sim_time":True,"folder":str(out),"mode":mode,"drive":drive,**box}}}
    config=out/"controllers.yaml"
    config.write_text(yaml.safe_dump(cfg))
    # Keep the UKM meshes, inertial data and all hip/knee kinematics. Fuse ankles at zero.
    desc=xacro.process_file(str(share(model)/"urdf"/(model+".urdf.xacro")),
          mappings={"controllers_file":str(config),"hip_knee_effort":str(max_tau)}).toxml()
    root=ET.fromstring(desc)
    plugin=root.findall("./ros2_control/hardware/plugin")
    if len(plugin)!=1 or plugin[0].text.strip()!="gz_ros2_control/GazeboSimSystem":
        raise RuntimeError("Only the upstream Gazebo simulation is supported")
    for name in ("j_foot_r","j_foot_l"):
        joint=root.find(f"./joint[@name='{name}']")
        joint.set("type","fixed")
        for tag in ("axis","limit","dynamics"):
            joint.remove(joint.find(tag))
        ros=root.find("ros2_control")
        ros.remove(ros.find(f"joint[@name='{name}']"))
    xml=ET.tostring(root,encoding="unicode")
    (out/"model.urdf").write_text(xml)
    world=ET.parse(share("lle")/"worlds"/"lle_rig.sdf")
    if capture: camera(world.getroot().find("world"),loaded)
    world.write(out/"world.sdf",encoding="utf-8",xml_declaration=True)
    (out/"protocol.json").write_text(json.dumps(dict(profile=profile,mode=mode,
        camera=capture,ranges=box,actuator=drv,effort_limit_Nm=max_tau,
        model=model,HZ=1000,ramp_s=2.5,scored_s=20,ankles="fixed at zero",
        feedback="Gazebo position and velocity, backward velocity difference",
        upstream="5c06bcadbe0b953e49e5a38ac0891307d6c12eb0"),indent=2))
    part=f"dfsm_{os.getpid()}"
    lib=str(Path(get_package_prefix("gz_ros2_control"))/"lib")
    actions=[SetEnvironmentVariable("ROS_LOCALHOST_ONLY","1"),
             SetEnvironmentVariable("IGN_PARTITION",part),SetEnvironmentVariable("GZ_PARTITION",part),
             AppendEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH",lib),
             AppendEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",lib),
             AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH",str(share("lle").parent))]
    gz=ExecuteProcess(cmd=["ign","gazebo","--force-version","6","-r","-v","2","-s",str(out/"world.sdf")],
        additional_env={"LLE_DFSM_GAZEBO":str(out)},output="screen")
    rsp=Node(package="robot_state_publisher",executable="robot_state_publisher",
             parameters=[{"use_sim_time":True,"robot_description":ParameterValue(xml,value_type=str)}])
    bridge=Node(package="ros_gz_bridge",executable="parameter_bridge",arguments=[
        "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"]+
        (["/dfsm/frame@sensor_msgs/msg/Image[ignition.msgs.Image"] if capture else []))
    spawn=Node(package="ros_gz_sim",executable="create",
               arguments=["-world","lle_rig","-topic","/robot_description","-name",model,"-z","0.30"])
    def loader(name):
        return Node(package="controller_manager",executable="spawner",
                    arguments=[name,"--controller-manager-timeout","50"],output="screen")
    states=loader("joint_state_broadcaster")
    ctrl=loader("bayesian_dfsm")
    watcher=ExecuteProcess(cmd=[sys.executable,str(src/"scripts"/"watch.py"),str(out)],output="screen")
    def after(p,action):
        def done(event,ctx):
            if ctx.is_shutdown: return []
            if event.returncode:
                raise RuntimeError(f"{event.process_name} failed ({event.returncode})")
            return [action]
        return RegisterEventHandler(OnProcessExit(target_action=p,on_exit=done))
    actions += [after(spawn,states),after(states,ctrl),
                after(watcher,EmitEvent(event=Shutdown(reason="Direct simulation finished"))),
                RegisterEventHandler(OnProcessExit(target_action=gz,
                    on_exit=[EmitEvent(event=Shutdown(reason="Gazebo closed"))])),
                gz,rsp,bridge,watcher,spawn]
    # A separate client can close without terminating the server or losing the record.
    if val("headless")=="false":
        actions.append(ExecuteProcess(cmd=["ign","gazebo","--force-version","6","-g","-v","2"],
                                      output="screen"))
    return actions


def generate_launch_description():
    def flag(k,default="false"):
        return DeclareLaunchArgument(k,choices=["false","true"],default_value=default)
    return LaunchDescription([flag("headless","true"),flag("patient"),flag("camera"),
        DeclareLaunchArgument("mode",choices=["dual","fixed"],default_value="dual"),
        DeclareLaunchArgument("lag_ms",choices=["config","15","25"],default_value="config"),
        DeclareLaunchArgument("out_dir",description="An unused directory for a single trial"),
        DeclareLaunchArgument("ranges",default_value=str(share("lle2026_bayesian")/"config"/"ranges.json")),
        DeclareLaunchArgument("actuator",default_value=str(share("lle2026_dfsm")/"config"/"actuator.yaml")),
        OpaqueFunction(function=start)])
