"""ROS 2 node that turns gait parameters into joint trajectories for the LLE.

Replaces ROS 1 ``lle_gazebo/src/walker.py``. Instead of publishing one Float64 per
joint at 100 Hz, it streams short look-ahead JointTrajectory messages (receding
horizon) to the joint_trajectory_controller, which interpolates and closes the
effort PID loop inside ros2_control at the controller rate.

Interfaces
----------
Services   ~/start, ~/stop (fade out), ~/halt (immediate hold)   std_srvs/Trigger
Parameters see config/gait_params.yaml; all gait parameters can be changed at
           run time (ros2 param set / GUI) and are applied without phase jumps.
Topics out <controller>/joint_trajectory   trajectory_msgs/JointTrajectory
           /lle/gait/reference             sensor_msgs/JointState  (desired q, qd)
           /lle/gait/phase                 std_msgs/Float64MultiArray
               data = [stamp (s, sim time), phase_r, phase_l, cycle, envelope,
                       walking, cycle_period, step_length]
           /lle/gait/params                std_msgs/String (JSON of current parameters)
"""
from __future__ import annotations

import json
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, MultiArrayDimension, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import JOINTS
from .gait_patterns import GaitClock, GaitParams, make_pattern, joint_targets

PHASE_LABELS = ['stamp', 'phase_r', 'phase_l', 'cycle', 'envelope', 'walking', 'cycle_period', 'step_length']

_GAIT_FIELDS = {
    'pattern': str, 'cycle_period': float, 'step_length': float,
    'reference_step_length': float, 'hip_gain': float, 'knee_gain': float,
    'ankle_gain': float, 'hip_offset_deg': float, 'knee_offset_deg': float,
    'ankle_offset_deg': float, 'ramp_cycles': float, 'csv_file': str,
}
_LIMITS = {'cycle_period': (0.5, 20.0), 'step_length': (0.0, 0.9),
           'reference_step_length': (0.05, 0.9), 'ramp_cycles': (0.0, 10.0),
           'hip_gain': (0.0, 2.0), 'knee_gain': (0.0, 2.0), 'ankle_gain': (0.0, 2.0)}


class GaitGenerator(Node):
    def __init__(self):
        super().__init__('gait_generator')
        defaults = GaitParams()
        for name, typ in _GAIT_FIELDS.items():
            self.declare_parameter(name, getattr(defaults, name))
        for dof, s in defaults.joint_sign.items():
            self.declare_parameter(f'joint_sign.{dof}', float(s))
        self.declare_parameter('controller', 'gait_controller')
        self.declare_parameter('rate', 100.0)          # Hz, reference/phase publishing
        self.declare_parameter('trajectory_rate', 20.0)  # Hz, look-ahead trajectories
        self.declare_parameter('horizon', 0.5)         # s
        self.declare_parameter('sample_dt', 0.02)      # s between trajectory points
        self.declare_parameter('auto_start', False)

        self.params = self._read_params()
        self.pattern = make_pattern(self.params)
        self.clock_state = GaitClock(self.params)

        ctrl = self.get_parameter('controller').value
        self.pub_traj = self.create_publisher(JointTrajectory, f'/{ctrl}/joint_trajectory', 10)
        self.pub_ref = self.create_publisher(JointState, '/lle/gait/reference', 10)
        self.pub_phase = self.create_publisher(Float64MultiArray, '/lle/gait/phase', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_params = self.create_publisher(String, '/lle/gait/params', latched)

        self.create_service(Trigger, '~/start', self._srv_start)
        self.create_service(Trigger, '~/stop', self._srv_stop)
        self.create_service(Trigger, '~/halt', self._srv_halt)
        self.add_on_set_parameters_callback(self._on_params)

        self._last_time = None
        self._traj_accum = 0.0
        self._was_running = False
        rate = float(self.get_parameter('rate').value)
        self.create_timer(1.0 / rate, self._tick)
        self._publish_params()
        if self.get_parameter('auto_start').value:
            self.clock_state.start()
        self.get_logger().info(
            f'Gait generator ready (pattern={self.params.pattern}, T={self.params.cycle_period:.2f} s, '
            f'step={self.params.step_length:.2f} m). Call ~/start to walk.')

    # -- parameters ------------------------------------------------------------
    def _read_params(self) -> GaitParams:
        p = GaitParams()
        for name in _GAIT_FIELDS:
            setattr(p, name, self.get_parameter(name).value)
        p.joint_sign = {d: float(self.get_parameter(f'joint_sign.{d}').value)
                        for d in ('hip', 'knee', 'ankle')}
        return p

    def _on_params(self, params) -> SetParametersResult:
        new = GaitParams(**{k: getattr(self.params, k) for k in _GAIT_FIELDS},
                         joint_sign=dict(self.params.joint_sign))
        for prm in params:
            name = prm.name
            if name in _GAIT_FIELDS:
                val = prm.value
                if _GAIT_FIELDS[name] is float:
                    if prm.type_ not in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                        return SetParametersResult(successful=False, reason=f'{name} must be a number')
                    val = float(val)
                    lo, hi = _LIMITS.get(name, (-math.inf, math.inf))
                    if not lo <= val <= hi:
                        return SetParametersResult(successful=False,
                                                   reason=f'{name}={val} outside [{lo}, {hi}]')
                setattr(new, name, val)
            elif name.startswith('joint_sign.'):
                if self.clock_state.running:
                    return SetParametersResult(successful=False, reason='stop walking before changing joint signs')
                new.joint_sign[name.split('.', 1)[1]] = 1.0 if float(prm.value) >= 0 else -1.0
            elif name in ('controller', 'rate', 'trajectory_rate'):
                return SetParametersResult(successful=False, reason=f'{name} is read-only at run time')
        try:
            pattern = make_pattern(new) if (new.pattern != self.params.pattern or
                                            new.csv_file != self.params.csv_file) else self.pattern
        except Exception as exc:  # noqa: BLE001 - report any pattern loading problem
            return SetParametersResult(successful=False, reason=f'cannot load pattern: {exc}')
        if pattern is not self.pattern and self.clock_state.running:
            return SetParametersResult(successful=False, reason='stop walking before changing the pattern')
        # mutate in place so the clock sees the new values
        for k in _GAIT_FIELDS:
            setattr(self.params, k, getattr(new, k))
        self.params.joint_sign = new.joint_sign
        self.pattern = pattern
        self._publish_params()
        return SetParametersResult(successful=True)

    def _publish_params(self):
        self.pub_params.publish(String(data=json.dumps(self.params.to_dict())))

    # -- services ----------------------------------------------------------------
    def _srv_start(self, _req, res):
        self.clock_state.start()
        res.success, res.message = True, 'walking'
        self.get_logger().info('Gait started')
        return res

    def _srv_stop(self, _req, res):
        self.clock_state.stop()
        res.success, res.message = True, 'stopping (fade out)'
        self.get_logger().info('Gait stopping')
        return res

    def _srv_halt(self, _req, res):
        self.clock_state.halt()
        self._send_hold()
        res.success, res.message = True, 'halted'
        self.get_logger().warn('Gait halted (hold current reference)')
        return res

    # -- main loop -------------------------------------------------------------
    def _tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self._last_time is None or t < self._last_time:  # first tick or sim reset
            self._last_time = t
            return
        dt = t - self._last_time
        self._last_time = t
        if dt <= 0.0:
            return
        cs = self.clock_state
        running_before = cs.running
        phi, rate, env, env_rate = cs.step(dt)
        pos, vel = joint_targets(self.pattern, self.params, phi, env, rate, env_rate)
        self._publish_reference(now, pos, vel, phi, env)

        if cs.running:
            self._traj_accum += dt
            period = 1.0 / float(self.get_parameter('trajectory_rate').value)
            if self._traj_accum >= period or not self._was_running:
                self._traj_accum = 0.0
                self._send_lookahead(now)
        elif running_before:
            self._send_hold()  # fade-out complete: park at standing posture
            self.get_logger().info('Gait stopped')
        self._was_running = cs.running

    def _publish_reference(self, now, pos, vel, phi, env):
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = list(JOINTS)
        js.position = [pos[j] for j in JOINTS]
        js.velocity = [vel[j] for j in JOINTS]
        self.pub_ref.publish(js)
        msg = Float64MultiArray()
        msg.layout.dim = [MultiArrayDimension(label=','.join(PHASE_LABELS), size=len(PHASE_LABELS),
                                              stride=len(PHASE_LABELS))]
        msg.data = [now.nanoseconds * 1e-9, float(phi), float((phi + 0.5) % 1.0), float(self.clock_state.cycle), float(env),
                    1.0 if self.clock_state.running else 0.0, float(self.params.cycle_period),
                    float(self.params.step_length)]
        self.pub_phase.publish(msg)

    def _send_lookahead(self, now):
        horizon = float(self.get_parameter('horizon').value)
        sdt = float(self.get_parameter('sample_dt').value)
        traj = JointTrajectory()
        traj.header.stamp = now.to_msg()
        traj.joint_names = list(JOINTS)
        # The first point (t = 0) is the current reference. Because the header stamp is
        # 'now', the controller receives the message after that point's time and samples
        # inside the trajectory, so it never blends from the measured state (which would
        # inject velocity/acceleration jumps and torque spikes at every update).
        for t, phi, rate, env, env_rate in self.clock_state.preview(horizon, sdt):
            pos, vel = joint_targets(self.pattern, self.params, phi, env, rate, env_rate)
            pt = JointTrajectoryPoint()
            pt.positions = [pos[j] for j in JOINTS]
            pt.velocities = [vel[j] for j in JOINTS]
            pt.time_from_start = Duration(seconds=t).to_msg()
            traj.points.append(pt)
        self.pub_traj.publish(traj)

    def _send_hold(self):
        pos, _ = joint_targets(self.pattern, self.params, self.clock_state.phi, 0.0)
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [pos[j] for j in JOINTS]
        pt.velocities = [0.0] * len(JOINTS)
        pt.time_from_start = Duration(seconds=0.5).to_msg()
        traj.points.append(pt)
        self.pub_traj.publish(traj)


def main(args=None):
    rclpy.init(args=args)
    node = GaitGenerator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
