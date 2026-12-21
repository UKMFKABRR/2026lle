"""Joint models: the identified third-order model of the paper and a DC-motor equivalent.

Both are b / (a3 s^3 + a2 s^2 + a1 s + a0) from voltage (V) to joint angle (deg).
"""
import math

import numpy as np


def expm(a):
    """Matrix exponential (scaling and squaring with a Taylor series); avoids scipy."""
    norm = np.linalg.norm(a, 1)
    s = max(0, int(math.ceil(math.log2(norm))) + 1) if norm > 0.5 else 0
    a = a / (2 ** s)
    result = np.eye(len(a))
    term = np.eye(len(a))
    for k in range(1, 30):
        term = term @ a / k
        result = result + term
    for _ in range(s):
        result = result @ result
    return result


class ThirdOrderModel:
    def __init__(self, b, a3, a2, a1, a0):
        if a3 <= 0 or b <= 0:
            raise ValueError('need a3 > 0 and b > 0')
        self.coefficients = (b, a3, a2, a1, a0)
        self.alpha = (a0 / a3, a1 / a3, a2 / a3)   # alpha0, alpha1, alpha2
        self.beta = b / a3

    def discrete(self, dt):
        """Exact zero-order hold of q''' = -a2 q'' - a1 q' - a0 q + beta u; returns (Ad, Bd)."""
        a0, a1, a2 = self.alpha
        aug = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [-a0, -a1, -a2, self.beta], [0, 0, 0, 0]],
                       dtype=float)
        m = expm(aug * dt)
        return m[:3, :3], m[:3, 3]

    def nominal(self, jerk, q, dq, ddq, de, dde, lambda1, lambda2):
        """H of Equation (4)."""
        a0, a1, a2 = self.alpha
        return jerk + a2 * ddq + a1 * dq + a0 * q + lambda2 * dde + lambda1 * de


def dc_motor_coefficients(torque_constant, resistance, inductance, gear_ratio, efficiency,
                          inertia, damping=0.0, stiffness=0.0, degrees=True):
    """Voltage-to-angle model of a geared DC motor driving a joint.

    L di/dt + R i = u - kt N dq/dt,  J q'' + B q' + K q = N eta kt i  gives
    q/u = N eta kt / [L J s^3 + (L B + R J) s^2 + (L K + R B + eta kt^2 N^2) s + R K].
    inertia J, damping B and stiffness K (gravity linearized about the hanging pose) are at
    the joint and include the reflected rotor inertia N^2 J_rotor. degrees=True returns b in
    deg/V like the paper's Table 2.
    """
    kt, r, l, n, eta = torque_constant, resistance, inductance, gear_ratio, efficiency
    b = n * eta * kt * (180.0 / math.pi if degrees else 1.0)
    a3 = l * inertia
    a2 = l * damping + r * inertia
    a1 = l * stiffness + r * damping + eta * kt * kt * n * n
    a0 = r * stiffness
    return b, a3, a2, a1, a0
