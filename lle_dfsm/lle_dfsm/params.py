"""Constants of the Bayesian range selection / dual fuzzy sliding-mode (DFSM) study.

Units follow the paper: angles in degrees, time in seconds, voltage in volts, layer thickness
in deg/s^2. Values are copied from the paper's Supplementary File S1 (replicate.py and
tune_hip_knee_smc.py).
"""
import numpy as np

DT = 0.001          # controller and plant sample time (s)
DURATION = 20.0     # one trial (s)
LAMBDA1 = 625.0     # S = e'' + LAMBDA2 e' + LAMBDA1 e, (p + 25)^2
LAMBDA2 = 50.0
FILTER_BW = 50.0    # first-order derivative filter of the fuzzy inputs (rad/s)
VOLTAGE_LIMIT = 12.0

# Table 2: b / (a3 s^3 + a2 s^2 + a1 s + a0), deg/V (Amiri and Ramli 2024).
PLANTS = {
    'hip': (26.459, 0.002, 0.237, 1.607, 4.661),
    'knee': (25.991, 0.002, 0.065, 0.566, 1.733),
}
# Training RMSE limits E0 (deg).
E0 = {'hip': 0.0467794, 'knee': 0.0724734}

# WBDS01 comfortable overground walking, three-decimal development coefficients
# c0, (cos, sin) for harmonics 1..4. Hip flexion positive, knee flexion negative (deg).
GAIT_WBDS01 = {
    'hip': (21.512, 19.001, -3.136, -2.851, -1.094, -0.608, 1.993, -0.468, -0.123),
    'knee': (-23.336, 1.033, 24.393, 17.376, -5.320, 2.236, -5.523, 2.016, -0.929),
}
GAIT_PERIOD = 2.5

# Search grid: 19 gains x 29 thicknesses (551 pairs).
GAINS = np.arange(19) * 0.375 + 1.25          # k_u, V
LAYERS = np.arange(29) * 25.0 + 200.0         # phi, deg/s^2

# Paper Table 5 (the result the search should reproduce on the nominal model).
PAPER_RANGES = {'hip': (4.625, 8.0, 200.0, 425.0), 'knee': (5.75, 8.0, 200.0, 350.0)}

# Mamdani rules, VL..VH = 0..4. Rows: scaled signal NL..PL, columns: scaled derivative NL..PL.
RULE_GAIN = np.array([[4, 4, 3, 2, 1],
                      [4, 3, 2, 1, 2],
                      [3, 2, 0, 2, 3],
                      [2, 1, 2, 3, 4],
                      [1, 2, 3, 4, 4]])
RULE_LAYER = np.array([[0, 0, 0, 1, 1],
                       [1, 1, 1, 2, 2],
                       [2, 3, 4, 3, 2],
                       [2, 2, 1, 1, 1],
                       [1, 1, 0, 0, 0]])
# Input scaling of Equations (9) and (10).
SCALE_S, SCALE_DS = 0.0512, 2.56e-5
SCALE_E, SCALE_DE = 50.0, 0.05

# Measurement noise standard deviations for position, velocity, acceleration.
NOISE_STD = (0.02, 0.5, 10.0)

# Load schedule of Equation (17): resistance c (V s/deg), dead band v0 (deg/s),
# step interval A (0.8 V), oscillation interval B (0.3 V at f Hz).
LOADS = {
    'training': dict(c=0.010, v0=20.0, step=(6.0, 8.0), osc=(12.0, 16.0), f=5.0),
    'evaluation': dict(c=0.015, v0=15.0, step=(4.0, 7.0), osc=(10.0, 15.0), f=6.0),
    'none': dict(c=0.0, v0=0.0, step=(0.0, 0.0), osc=(0.0, 0.0), f=0.0),
}
