"""Audit live interface ownership and optionally save an unmodified Gazebo RGB frame."""
import csv
import json
from pathlib import Path
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import Image
from PIL import Image as PILImage

out=Path(sys.argv[1])
protocol=json.loads((out/"protocol.json").read_text())
rclpy.init()
node=rclpy.create_node("direct_dfsm_audit")
client=node.create_client(ListControllers,"/controller_manager/list_controllers")
frames={}
active=False
request=None
start=time.monotonic()
last=start-1.

def receive(msg):
    if not active or len(frames)>=32: return
    stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
    enc={"rgb8":"RGB","bgr8":"BGR","rgba8":"RGBA","bgra8":"BGRA"}[msg.encoding]
    frames[stamp]=PILImage.frombytes("RGB",(msg.width,msg.height),bytes(msg.data),"raw",enc,msg.step,1)

if protocol["camera"]:
    node.create_subscription(Image,"/dfsm/frame",receive,qos_profile_sensor_data)
try:
    while rclpy.ok() and not (out/"samples.csv").exists():
        rclpy.spin_once(node,timeout_sec=.08)
        if time.monotonic()-start>145: raise RuntimeError("Timed out before Gazebo logged the trial")
        if not active and request is None and time.monotonic()-last>.25 and client.service_is_ready():
            last=time.monotonic()
            request=client.call_async(ListControllers.Request())
        if request is not None and request.done():
            report={c.name:dict(type=c.type,state=c.state,claimed=list(c.claimed_interfaces))
                    for c in request.result().controller}
            request=None
            c=report.get("bayesian_dfsm",{})
            if c.get("state")=="active":
                expected={f"j_{j}_{side}/effort" for side in ("r","l") for j in ("hip","knee")}
                if (set(report)!={"bayesian_dfsm","joint_state_broadcaster"} or
                    set(c["claimed"])!=expected or c["type"]!="lle2026_dfsm/Direct"):
                    raise RuntimeError(str(report))
                (out/"controller_audit.json").write_text(json.dumps(report,indent=2))
                active=True
                print("Direct plugin owns all four hip and knee effort commands.",flush=True)
    if not active: raise RuntimeError("Controller audit was not completed")
    if protocol["camera"]:
        with (out/"samples.csv").open() as file:
            t0=int(next(csv.DictReader(file))["sim_ns"])+2500000000
        eligible=[stamp for stamp in frames if t0<=stamp<t0+20000000000]
        if not eligible: raise RuntimeError("No Gazebo camera frame during the scored trial")
        # Select a frame around right knee flexion on the second cycle.
        stamp=min(eligible,key=lambda t:abs(t-t0-4250000000))
        frames[stamp].save(out/"gazebo.png")
        (out/"frame.json").write_text(json.dumps(dict(sim_ns=stamp,scored_time_s=(stamp-t0)*1e-9,
                       topic="/dfsm/frame",source="Gazebo Fortress RGB sensor"),indent=2))
    (out/"complete").write_text("ok\n")
except KeyboardInterrupt:
    print("Simulation interrupted before completion.",flush=True)
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
