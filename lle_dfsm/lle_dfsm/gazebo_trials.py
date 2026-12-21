"""Gazebo backend of the Bayesian range search: one trial = 20 s of the DFSM controller with a
fixed (gain, layer) pair or scheduled ranges, scored on the noise-free joint angle.

The controller (lle_dfsm/DfsmController) keeps tracking the gait between trials, starts a
requested trial at the next cycle boundary, and publishes RMSE, voltage variation, peak error,
clipped and outer-layer percentages per joint on ~/trial_result.
"""
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

LOAD_CODES = {'none': 0, 'training': 1, 'evaluation': 2}
METRICS = ('rmse_deg', 'tv_V_s', 'peak_error_deg', 'sat_pct', 'outer_pct')


class GazeboTrials(Node):
    def __init__(self, controller='dfsm_controller',
                 joints=('j_hip_r', 'j_knee_r', 'j_hip_l', 'j_knee_l')):
        super().__init__('dfsm_bayesian_search')
        self.joints = list(joints)
        self.pub = self.create_publisher(Float64MultiArray, f'/{controller}/trial_request', 10)
        self.create_subscription(Float64MultiArray, f'/{controller}/trial_result', self._result, 10)
        self.results = {}
        self.next_id = 1

    def _result(self, msg):
        data = list(msg.data)
        if not data:
            return
        per_joint = {}
        for i, name in enumerate(self.joints):
            vals = data[1 + 5 * i: 6 + 5 * i]
            per_joint[name] = dict(zip(METRICS, vals))
        self.results[int(round(data[0]))] = per_joint

    def wait_for_controller(self, timeout=120.0):
        start = time.monotonic()
        while self.pub.get_subscription_count() == 0 or self.count_publishers(
                self.pub.topic_name.replace('trial_request', 'trial_result')) == 0:
            rclpy.spin_once(self, timeout_sec=0.2)
            if time.monotonic() - start > timeout:
                raise TimeoutError('dfsm_controller is not running (launch dfsm_sim.launch.py)')

    def run(self, hip=(math.nan, math.nan), knee=(math.nan, math.nan), seed=1, load='training',
            ranges=None, timeout=600.0):
        """hip / knee = (gain V, layer deg/s^2); NaN schedules that parameter. ranges =
        {'hip': (k_min, k_max, phi_min, phi_max), 'knee': ...} replaces the controller's ranges
        from this trial on. Returns {joint: metrics}."""
        trial_id = self.next_id
        self.next_id += 1
        msg = Float64MultiArray()
        data = [float(trial_id), float(seed), float(LOAD_CODES[load]),
                float(hip[0]), float(hip[1]), float(knee[0]), float(knee[1])]
        if ranges is not None:
            data += [float(v) for v in ranges['hip']] + [float(v) for v in ranges['knee']]
        msg.data = data
        self.pub.publish(msg)
        start = time.monotonic()
        while trial_id not in self.results:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - start > timeout:
                raise TimeoutError(f'trial {trial_id} timed out')
        return self.results.pop(trial_id)
