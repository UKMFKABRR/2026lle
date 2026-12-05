"""ROS 2 side of the GUI: subscriptions, services and parameter calls.

Runs its own executor in a background thread; the Tk main loop only reads the
thread-safe buffers and calls the non-blocking request methods.
"""
from __future__ import annotations

import bisect
import collections
import json
import math
import threading
from typing import Callable, Optional

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rcl_interfaces.srv import SetParametersAtomically
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from .. import DOFS, DOF_JOINT, JOINTS
from ..gait_patterns import DEFAULT_JOINT_SIGN


class RosBridge(Node):
    def __init__(self, generator: str = 'gait_generator', live_rate: float = 100.0,
                 live_seconds: float = 120.0):
        super().__init__('lle_gui')
        self.generator = generator
        self.lock = threading.Lock()
        self.live = collections.deque(maxlen=int(live_rate * live_seconds))
        self._live_dt = 1.0 / live_rate
        self._last_live_t = -math.inf
        self._last_js_t = None
        self.ref_buf = collections.deque(maxlen=400)     # (t, pos[6], vel[6])
        self.phase_buf = collections.deque(maxlen=400)   # (t, [phase_r, phase_l, cycle, env, walking, ...])
        self.pending = collections.deque(maxlen=5000)    # measured samples awaiting reference
        self.phase = [0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.params: dict = {}
        self.joint_sign = dict(DEFAULT_JOINT_SIGN)
        self.n_joint_msgs = 0
        self.row_sink: Optional[Callable] = None   # recorder callback (full rate)
        self.messages = collections.deque(maxlen=50)

        # reliable + deep queue: the recorder must not drop samples
        self.create_subscription(JointState, '/joint_states', self._on_js, QoSProfile(depth=200))
        self.create_subscription(JointState, '/lle/gait/reference', self._on_ref, 10)
        self.create_subscription(Float64MultiArray, '/lle/gait/phase', self._on_phase, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/lle/gait/params', self._on_params, latched)
        self.cli = {n: self.create_client(Trigger, f'/{generator}/{n}') for n in ('start', 'stop', 'halt')}
        # atomic: e.g. pattern=csv and csv_file must be validated together
        self.param_cli = self.create_client(SetParametersAtomically, f'/{generator}/set_parameters_atomically')

        self.executor_ = SingleThreadedExecutor()
        self.executor_.add_node(self)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor_.spin()
        except Exception:  # noqa: BLE001 - shutting down
            pass

    # -- callbacks ---------------------------------------------------------------
    def _on_params(self, msg: String):
        try:
            p = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.params = p
            self.joint_sign = p.get('joint_sign', self.joint_sign)

    # Reference, phase and measured joint states arrive on separate topics and at
    # different rates. Each measured sample is paired with the reference and phase
    # linearly interpolated at the SAME simulation time stamp, so that logged
    # tracking errors are not corrupted by message delays.
    def _on_ref(self, msg: JointState):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        idx = [msg.name.index(j) for j in JOINTS]
        with self.lock:
            self.ref_buf.append((t, [msg.position[i] for i in idx], [msg.velocity[i] for i in idx]))
            self._drain()

    def _on_phase(self, msg: Float64MultiArray):
        with self.lock:
            self.phase = list(msg.data[1:])
            self.phase_buf.append((msg.data[0], self.phase))
            self._drain()

    def _on_js(self, msg: JointState):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        with self.lock:
            if t == self._last_js_t:           # duplicate sample (same simulation time)
                return
            if self._last_js_t is not None and t < self._last_js_t:   # simulation reset
                self.live.clear()
                self.pending.clear()
                self._last_live_t = -math.inf
            self._last_js_t = t
            self.pending.append((t, list(msg.name), list(msg.position), list(msg.velocity),
                                 list(msg.effort)))
            self._drain()

    @staticmethod
    def _interp(buf, t):
        """Linearly interpolate the vectors of a deque of (t, vec, vec, ...) at time t."""
        if not buf:
            return None
        if t <= buf[0][0]:
            return list(buf[0][1:])
        if t >= buf[-1][0]:
            return list(buf[-1][1:])
        i = bisect.bisect_right(buf, t, key=lambda e: e[0])
        t0, t1 = buf[i - 1][0], buf[i][0]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return [[x0 + a * (x1 - x0) for x0, x1 in zip(v0, v1)]
                for v0, v1 in zip(buf[i - 1][1:], buf[i][1:])]

    def _phase_at(self, t):
        b = self.phase_buf
        if not b:
            return [0.0, 0.5, 0.0, 0.0, 0.0]
        if t <= b[0][0] or t >= b[-1][0]:
            return (b[0] if t <= b[0][0] else b[-1])[1][:5]
        i = bisect.bisect_right(b, t, key=lambda e: e[0])
        (t0, p0), (t1, p1) = b[i - 1], b[i]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        out = []
        for k in (0, 1):  # wrapped phases
            x0, x1 = p0[k], p1[k]
            if x1 < x0 - 0.5:
                x1 += 1.0
            out.append((x0 + a * (x1 - x0)) % 1.0)
        # cycle count and walking flag are held; envelope interpolated
        out += [p0[2] if out[0] >= p0[0] - 1e-9 else p1[2], p0[3] + a * (p1[3] - p0[3]), p0[4]]
        return out

    def _drain(self):
        """Process measured samples whose reference/phase are available (lock held)."""
        while self.pending:
            t = self.pending[0][0]
            newest = self.pending[-1][0]
            ready = (self.ref_buf and self.phase_buf and
                     self.ref_buf[-1][0] >= t and self.phase_buf[-1][0] >= t)
            if not ready and newest - t < 0.5:   # wait (bounded) for the reference
                break
            self._emit(*self.pending.popleft())

    def _emit(self, t, names, position, velocity, effort):
        pos = dict(zip(names, position))
        vel = dict(zip(names, velocity))
        eff = dict(zip(names, effort))
        r = self._interp(self.ref_buf, t)
        ref_pos, ref_vel = r if r is not None else ([math.nan] * len(JOINTS),) * 2
        rp = dict(zip(JOINTS, ref_pos))
        rv = dict(zip(JOINTS, ref_vel))
        ph = self._phase_at(t)
        row = [t, ph[0], ph[1], ph[2], ph[3], ph[4]]
        for side in ('r', 'l'):
            for dof in DOFS:
                j = DOF_JOINT[(dof, side)]
                s = float(self.joint_sign.get(dof, 1.0))
                row += [math.degrees(s * pos.get(j, math.nan)),
                        math.degrees(s * rp.get(j, math.nan)),
                        math.degrees(s * vel.get(j, math.nan)),
                        math.degrees(s * rv.get(j, math.nan)),
                        s * eff.get(j, math.nan)]
        self.n_joint_msgs += 1
        if t - self._last_live_t >= self._live_dt - 1e-9:
            self.live.append(row)
            self._last_live_t = t
        self.latest_row = row
        if self.row_sink is not None:
            self.row_sink(row)

    # -- requests (non-blocking) -------------------------------------------------
    def call(self, name: str, done: Optional[Callable[[bool, str], None]] = None):
        cli = self.cli[name]
        if not cli.service_is_ready():
            msg = f'service /{self.generator}/{name} not available - is the simulation running?'
            self.messages.append(msg)
            if done:
                done(False, msg)
            return
        fut = cli.call_async(Trigger.Request())
        if done:
            fut.add_done_callback(lambda f: done(bool(f.result() and f.result().success),
                                                 f.result().message if f.result() else 'no reply'))

    def set_params(self, values: dict, done: Optional[Callable[[bool, str], None]] = None):
        if not self.param_cli.service_is_ready():
            msg = 'gait_generator parameter service not available'
            self.messages.append(msg)
            if done:
                done(False, msg)
            return
        req = SetParametersAtomically.Request()
        req.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in values.items()]

        def _cb(f):
            res = f.result()
            if res is None:
                ok, why = False, 'no reply'
            else:
                ok = res.result.successful
                why = 'parameters applied' if ok else res.result.reason
            if done:
                done(ok, why)
        self.param_cli.call_async(req).add_done_callback(_cb)

    def snapshot(self):
        with self.lock:
            return (list(self.live), list(self.phase), dict(self.params),
                    getattr(self, 'latest_row', None), self.n_joint_msgs)

    def connected(self) -> bool:
        return self.cli['start'].service_is_ready()

    def shutdown(self):
        """Stop the spin thread cleanly, then destroy the node."""
        try:
            self.executor_.shutdown(timeout_sec=1.0)
            self.thread.join(timeout=2.0)
        finally:
            self.destroy_node()
