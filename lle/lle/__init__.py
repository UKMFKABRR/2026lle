"""Lower Limb Exoskeleton (LLE) ROS 2 package: gait generation, GUI and analysis."""

JOINTS = ['j_hip_r', 'j_knee_r', 'j_foot_r', 'j_hip_l', 'j_knee_l', 'j_foot_l']
"""Joint names in the order used by the controllers, logs and figures."""

JOINT_LABELS = {
    'j_hip_r': 'Right hip', 'j_knee_r': 'Right knee', 'j_foot_r': 'Right ankle',
    'j_hip_l': 'Left hip', 'j_knee_l': 'Left knee', 'j_foot_l': 'Left ankle',
}
SIDES = {'r': 'Right', 'l': 'Left'}
DOFS = ['hip', 'knee', 'ankle']
DOF_JOINT = {('hip', 'r'): 'j_hip_r', ('knee', 'r'): 'j_knee_r', ('ankle', 'r'): 'j_foot_r',
             ('hip', 'l'): 'j_hip_l', ('knee', 'l'): 'j_knee_l', ('ankle', 'l'): 'j_foot_l'}
