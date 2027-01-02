"""Turn the ideal rover model into an imperfect one. Only Gazebo and the judge get this model.

Joint error: the joint's zero is off by a fixed angle, so the encoder reads q and the link is at q + error.
Looseness:   a free joint after each motor, moved by gravity and motion. The encoder is on the motor
             side and cannot see it. Damping and friction are guesses, not measurements.
Wobble:      the arm stands on a spring, so it sags forward and keeps swinging after every move.
             bend_deg is how far the arm's own weight bends it. The damping is a guess.
"""
import math
import random
import xml.etree.ElementTree as ET

JOINTS = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4']   # Joint_5 turns the finger on its own axis
WEIGHT = 20.0    # N m, about what the arm weighs on its base when it reaches for the keyboard
INERTIA = 1.2    # kg m2, about the same pose
SWING = 0.05     # damping ratio of the wobble: it takes about 7 swings to fade to a tenth


def add_wobble(root, bend_deg):
    """Put the arm on two springs: one nods it forward and back, the other turns it sideways."""
    stiffness = WEIGHT / math.radians(bend_deg)
    damping = 2 * SWING * math.sqrt(stiffness * INERTIA)
    mount = next(j for j in root.findall('joint') if j.get('name') == 'chasis_a_brazo_joint')
    mount.find('child').set('link', 'wobble_0')
    for i, (axis, child) in enumerate((('0 1 0', 'wobble_1'), ('0 0 1', 'base'))):
        root.append(ET.fromstring(
            f'<link name="wobble_{i}"><inertial><mass value="0.05"/>'
            '<inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial></link>'))
        root.append(ET.fromstring(
            f'<joint name="wobble_joint_{i}" type="revolute"><parent link="wobble_{i}"/><child link="{child}"/>'
            f'<axis xyz="{axis}"/><limit lower="-0.3" upper="0.3" effort="0" velocity="10"/>'
            f'<dynamics damping="{damping}" friction="0"/></joint>'))
        root.append(ET.fromstring(
            f'<gazebo reference="wobble_joint_{i}"><springStiffness>{stiffness}</springStiffness>'
            '<springReference>0</springReference></gazebo>'))


def imperfect(urdf, joint_error_deg, play_deg, seed, base_play_deg=None, bend_deg=0):
    """Every joint is off by joint_error_deg (random sign) and has play_deg of total free travel.

    base_play_deg is the free travel of Joint_1 alone, if it is not the same as the others.
    """
    root = ET.fromstring(urdf)
    rng = random.Random(1000 + seed)
    if bend_deg:
        add_wobble(root, bend_deg)
    for name in JOINTS:
        sign = rng.choice((-1, 1))
        play = base_play_deg if name == 'Joint_1' and base_play_deg is not None else play_deg
        if not joint_error_deg and not play:
            continue
        joint = next(j for j in root.findall('joint') if j.get('name') == name)
        child, axis = joint.find('child'), joint.find('axis').get('xyz')
        link, motor = child.get('link'), child.get('link') + '_motor'
        child.set('link', motor)
        root.append(ET.fromstring(
            f'<link name="{motor}"><inertial><mass value="0.05"/>'
            '<inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial></link>'))
        half = math.radians(play) / 2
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
