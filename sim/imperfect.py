"""Turn the ideal rover model into an imperfect one. Only Gazebo and the judge get this model.

Joint error: the joint's zero is off by a fixed angle, so the encoder reads q and the link is at q + error.
Looseness:   a free joint after each motor, moved by gravity and motion. The encoder is on the motor
             side and cannot see it. Damping and friction are guesses, not measurements.
"""
import math
import random
import xml.etree.ElementTree as ET

JOINTS = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4']   # Joint_5 turns the finger on its own axis


def imperfect(urdf, joint_error_deg, play_deg, seed):
    """Every joint is off by joint_error_deg (random sign) and has play_deg of total free travel."""
    root = ET.fromstring(urdf)
    rng = random.Random(1000 + seed)
    for name in JOINTS:
        sign = rng.choice((-1, 1))
        if not joint_error_deg and not play_deg:
            continue
        joint = next(j for j in root.findall('joint') if j.get('name') == name)
        child, axis = joint.find('child'), joint.find('axis').get('xyz')
        link, motor = child.get('link'), child.get('link') + '_motor'
        child.set('link', motor)
        root.append(ET.fromstring(
            f'<link name="{motor}"><inertial><mass value="0.05"/>'
            '<inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial></link>'))
        half = math.radians(play_deg) / 2
        error = sign * math.radians(joint_error_deg) * float(axis.split()[2])   # every axis is +z or -z
        root.append(ET.fromstring(
            f'<joint name="{name}_play" type="revolute"><origin xyz="0 0 0" rpy="0 0 {error}"/>'
            f'<parent link="{motor}"/><child link="{link}"/><axis xyz="{axis}"/>'
            f'<limit lower="{-half}" upper="{half}" effort="0" velocity="10"/>'
            '<dynamics damping="0.5" friction="0.1"/></joint>' if half else
            f'<joint name="{name}_play" type="fixed"><origin xyz="0 0 0" rpy="0 0 {error}"/>'
            f'<parent link="{motor}"/><child link="{link}"/></joint>'))
    root.append(ET.fromstring(
        '<gazebo><plugin filename="ignition-gazebo-pose-publisher-system" '
        'name="ignition::gazebo::systems::PosePublisher"><publish_link_pose>true</publish_link_pose>'
        '<use_pose_vector_msg>true</use_pose_vector_msg><update_frequency>200</update_frequency>'
        '</plugin></gazebo>'))
    return ET.tostring(root, encoding='unicode')
