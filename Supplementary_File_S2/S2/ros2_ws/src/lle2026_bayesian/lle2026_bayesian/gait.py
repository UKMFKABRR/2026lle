"""Six-joint, simulation-time playback of the computed Bayesian DFSM model."""
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .model import simulate, read_ranges, DT, SAMPLES
from .trajectory import Track, JOINTS, DURATION, RAMP, unpack, write_trial


class BayesianGait(Node):
    def __init__(self):
        super().__init__('bayesian_gait')
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('Use gazebo.launch.py with the Gazebo simulation clock')
        def param(name, default):
            return self.declare_parameter(name, default).value
        self.mode = param('mode', 'dual')
        self.seed = param('seed', 7)
        self.patient = param('patient', False)
        self.requested = param('autostart', True)
        self.repeat = param('repeat', False)
        self.exit_on_finish = param('exit_on_finish', True)
        self.directory = Path(param('out_dir', '~/lle2026_results')).expanduser()
        self.limits = read_ranges(param('ranges_file', ''))
        self.get_logger().info(f'Simulating 20,000 samples per joint. Mode {self.mode}, seed {self.seed}.')
        self.track = Track(simulate(self.limits, mode=self.mode, seed=self.seed))
        self._trajectory = JointTrajectory()
        self._trajectory.joint_names = list(JOINTS)
        for sec,q,v in zip(self.track.seconds,self.track.q,self.track.v):
            pt = JointTrajectoryPoint()
            pt.positions, pt.velocities = q.tolist(), v.tolist()
            pt.time_from_start = Duration(nanoseconds=round((sec+RAMP)*1e9)).to_msg()
            self._trajectory.points.append(pt)
        self.origin = None
        self.finished = False
        self.valid_rig = False
        self.latest = None
        self.records = []
        self.last_tick = None
        self.startup = time.monotonic()
        self.pub = self.create_publisher(JointTrajectory, '/gait_controller/joint_trajectory', 1)
        self.ref = self.create_publisher(JointState, '/lle/gait/reference', 10)
        self.signal = [self.create_publisher(Float64MultiArray,'/lle/bayesian/'+n,10)
                       for n in ['voltage_v','gain_v','layer_deg_s2']]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String,'/robot_description',self.description,latched)
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState,'/joint_states',self.feedback,qos)
        self.create_service(Trigger,'~/start',self.start)
        self.create_service(Trigger,'~/stop',self.stop)
        self.create_service(Trigger,'~/halt',self.halt)
        self.create_timer(.01,self.tick)
        self.get_logger().info('Waiting for the Gazebo rig, joint states and trajectory controller.')

    def description(self, message):
        plugins = ET.fromstring(message.data).findall('./ros2_control/hardware/plugin')
        if len(plugins)!=1 or plugins[0].text.strip()!='gz_ros2_control/GazeboSimSystem':
            raise RuntimeError('The description is not a GazeboSimSystem. Playback disabled.')
        self.valid_rig = True

    def feedback(self, message):
        sample = unpack(message.name,message.position,message.effort)
        if sample is None:
            return
        now = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
        self.latest = (now,sample[0])
        if self.origin is None:
            return
        t = (now-self.origin)*1e-9
        if 0 <= t < DURATION and (not self.records or self.records[-1][0]<t):
            self.records.append((t,*sample))

    def start(self, _, res):
        if self.origin is not None:
            res.success, res.message = False, 'A trial is already running.'
        else:
            self.requested = True
            self.startup = time.monotonic()
            res.success, res.message = True, 'Requested a new trial.'
        return res

    def park(self, hold):
        self.requested = False
        if self.origin is None or self.latest is None or not self.valid_rig:
            return
        command = JointTrajectory()
        command.joint_names = list(JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = list(self.latest[1]) if hold else [0.]*6
        pt.velocities = [0.]*6
        pt.time_from_start = Duration(seconds=.05 if hold else 1.).to_msg()
        command.points = [pt]
        self.pub.publish(command)
        self.origin = None
        self.records = []

    def stop(self, _, res):
        self.park(False)
        res.success,res.message = True,'Standing target requested. Interrupted trial discarded.'
        return res

    def halt(self, _, res):
        self.park(True)
        res.success,res.message = True,'Holding simulated positions. Interrupted trial discarded.'
        return res

    def tick(self):
        clock = self.get_clock().now()
        now = clock.nanoseconds
        if self.last_tick is not None and now < self.last_tick and self.origin is not None:
            raise RuntimeError('Gazebo clock reset during trial')
        self.last_tick = now
        if self.origin is None:
            if not self.requested:
                return
            ready = (self.valid_rig and self.latest is not None
                     and abs(now-self.latest[0]) < 250_000_000
                     and self.pub.get_subscription_count()>0)
            if not ready:
                if time.monotonic()-self.startup>45:
                    raise RuntimeError(f'Gazebo stream unavailable. rig={self.valid_rig}, '
                                       f'state={self.latest is not None}, '
                                       f'controller readers={self.pub.get_subscription_count()}')
                return
            if self.count_publishers(self.pub.topic_name)>1:
                raise RuntimeError('A second trajectory source is active in this ROS domain')
            start = clock + Duration(seconds=.5)
            self._trajectory.header.stamp = start.to_msg()
            self.origin = start.nanoseconds + int(RAMP*1e9)
            self.records = []
            self.requested = False
            self.pub.publish(self._trajectory)
            self.get_logger().info('Sent the six-joint spline. Measuring 20 s between the two ramps.')
        t = (now-self.origin)*1e-9
        if t > DURATION+RAMP+.20:
            out, summary = write_trial(self.directory,self.track,self.records,
                                        dict(mode=self.mode,seed=self.seed,patient=self.patient,
                                             ranges=self.limits))
            self.get_logger().info(f"Saved {summary['sample_count']} states to {out}. "
                                   f"RMSE (degrees) {summary['rmse_deg']}")
            if not summary['complete']:
                raise RuntimeError('Incomplete trial. Inspect the recorded time coverage and joint motion.')
            self.origin = None
            self.records = []
            self.requested = self.repeat
            self.startup = time.monotonic()
            self.finished = self.exit_on_finish and not self.repeat
            return
        q,v = self.track.desired(t)
        reference = JointState()
        reference.header.stamp = clock.to_msg()
        reference.name,reference.position,reference.velocity = list(JOINTS),q.tolist(),v.tolist()
        self.ref.publish(reference)
        if 0<=t<DURATION:
            row = self.track.trace[min(SAMPLES-1,round(t/DT))]
            for i,pub in enumerate(self.signal,2):
                pub.publish(Float64MultiArray(data=row[:,i].tolist()))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BayesianGait()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=.5)
            if node.requested and time.monotonic()-node.startup>60:
                raise RuntimeError('No simulation clock. Check the Fortress clock bridge.')
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
