"""Joint models of the LLE for the DFSM control law, computed from the URDF.

For each joint the subtree inertia about the joint axis (leg straight, zero pose), the
gravity stiffness about the hanging pose and the URDF joint damping are combined with the
current-mode drive of the controller (torque = torque_per_volt * u through a first-order lag of
bandwidth wc) into the paper's form b / (a3 s^3 + a2 s^2 + a1 s + a0) in deg/V.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

GRAVITY = 9.81


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(el):
    o = el.find('origin') if el is not None else None
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    return np.array(xyz), _rpy(*rpy)


def joint_dynamics(urdf_xml, joint_name):
    """(inertia kg m^2, damping N m s/rad, stiffness N m/rad) about a revolute joint."""
    root = ET.fromstring(urdf_xml)
    links = {l.get('name'): l for l in root.findall('link')}
    joints = {j.get('name'): j for j in root.findall('joint')}
    children = {}
    parent_joint = {}
    for j in joints.values():
        children.setdefault(j.find('parent').get('link'), []).append(j)
        parent_joint[j.find('child').get('link')] = j

    def world_pose(link):
        pos, rot = np.zeros(3), np.eye(3)
        chain = []
        while link in parent_joint:
            j = parent_joint[link]
            chain.append(j)
            link = j.find('parent').get('link')
        for j in reversed(chain):
            xyz, r = _origin(j)
            pos = pos + rot @ xyz
            rot = rot @ r
        return pos, rot

    joint = joints[joint_name]
    child = joint.find('child').get('link')
    jpos, jrot = world_pose(child)
    axis = jrot @ np.array([float(v) for v in joint.find('axis').get('xyz').split()])
    axis /= np.linalg.norm(axis)
    inertia = stiffness = 0.0
    stack = [child]
    while stack:
        name = stack.pop()
        stack += [j.find('child').get('link') for j in children.get(name, [])]
        inertial = links[name].find('inertial')
        if inertial is None:
            continue
        m = float(inertial.find('mass').get('value'))
        i = inertial.find('inertia')
        ixx, ixy, ixz, iyy, iyz, izz = (float(i.get(k)) for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'))
        lpos, lrot = world_pose(name)
        cxyz, crot = _origin(inertial)
        com = lpos + lrot @ cxyz
        r_c = lrot @ crot
        i_world = r_c @ np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]) @ r_c.T
        d = com - jpos
        d_perp = d - axis * (d @ axis)
        inertia += axis @ i_world @ axis + m * (d_perp @ d_perp)
        # U = m g z: second derivative of the COM height under rotation about the axis.
        g = np.array([0.0, 0.0, -GRAVITY])
        stiffness += m * (g @ d_perp)
    dyn = joint.find('dynamics')
    damping = float(dyn.get('damping', 0.0)) if dyn is not None else 0.0
    return inertia, damping, stiffness


def drive_model(torque_per_volt, bandwidth, inertia, damping, stiffness):
    """[b, a3, a2, a1, a0] (deg/V) of the current-mode drive and the rigid joint."""
    wc = bandwidth
    return [torque_per_volt * 180.0 / math.pi, inertia / wc, inertia + damping / wc,
            damping + stiffness / wc, stiffness]


def lle_models(urdf_xml, torque_per_volt=(0.5, 0.25), bandwidth=100.0,
               joints=('j_hip_r', 'j_knee_r')):
    out = {}
    for name, joint, ktv in zip(('hip', 'knee'), joints, torque_per_volt):
        j, b, k = joint_dynamics(urdf_xml, joint)
        out[name] = dict(inertia=j, damping=b, stiffness=k,
                         model=drive_model(ktv, bandwidth, j, b, k))
    return out
