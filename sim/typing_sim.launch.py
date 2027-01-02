"""Headless typing simulation: Gazebo, arm, camera on the forearm, finger, keyboard."""
import math
import os
import random
import sys

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imperfect import imperfect  # noqa: E402
from keyboard import CASE_H, CASE_W  # noqa: E402



def raised_keys(out, high):
    """The keyboard as a dark box standing out from the panel, with the keys drawn on its face."""
    return f"""
      <visual name="case"><pose>{high/2 + 0.0005} 0 0 0 0 0</pose>
        <geometry><box><size>{high} {CASE_W} {CASE_H}</size></box></geometry>
        <material><ambient>.06 .06 .06 1</ambient><diffuse>.06 .06 .06 1</diffuse><specular>0 0 0 1</specular></material></visual>
      <visual name="face"><pose>0 0 0 0 -1.570796 0</pose>
        <geometry><plane><normal>0 0 1</normal><size>{CASE_H} {CASE_W}</size></plane></geometry>
        <material><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
          <pbr><metal><albedo_map>{os.path.join(out, 'face_turned.png')}</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr></material>
      </visual>"""


def sunlight(on, seed):
    """Flat light, or a low sun from a random side that casts shadows, also of a post beside the keyboard."""
    if not on:
        return {'SHADOWS': 'false', 'AMBIENT': '0.7 0.7 0.7 1', 'SUN_FROM': '0.8 0.1 -0.6', 'POST': ''}
    rng = random.Random(2000 + seed)
    side, down = rng.choice((-1, 1)) * rng.uniform(0.2, 0.7), rng.uniform(0.4, 0.9)
    # Put the post on the line from the keyboard to the sun, so that its shadow falls on the keys.
    x, y = 1.05 - 0.25*0.8, rng.uniform(-0.1, 0.1) - 0.25*side
    post = f"""
    <model name="post"><static>true</static><pose>{x} {y} {0.80 + 0.25*down + 0.30} 0 0 0</pose>
      <link name="link"><visual name="v"><geometry><box><size>0.02 0.03 0.5</size></box></geometry>
        <material><diffuse>.5 .5 .5 1</diffuse></material></visual></link></model>"""
    return {'SHADOWS': 'true', 'AMBIENT': '0.2 0.2 0.22 1', 'SUN_FROM': f'0.8 {side} {-down}', 'POST': post}


def generate_launch_description():
    share = get_package_share_directory('mi_rover_description')
    out = os.environ['SIM_OUT']
    here = os.path.dirname(os.path.abspath(__file__))
    world = os.path.join(out, 'world.sdf')
    with open(os.path.join(here, 'world.sdf')) as f, open(world, 'w') as g:
        # The model's origin is the surface of the keys. The panel with the markers is behind it.
        high = float(os.environ.get('SIM_KEY_HEIGHT_MM') or 0) / 1000
        text = f.read()
        for word, value in sunlight(os.environ.get('SIM_SUN') == '1', int(os.environ.get('SIM_SEED') or 1)).items():
            text = text.replace(word, value)
        g.write(text.replace('TEXTURE_PATH', os.path.join(out, 'keyboard.png'))
                .replace('KEY_HEIGHT', str(high)).replace('RAISED_KEYS', raised_keys(out, high) if high else ''))
    model = lambda **kw: xacro.process_file(os.path.join(share, 'urdf', 'rover_completo.urdf.xacro'),
                                            mappings={'typing_sim': 'true', **kw}).toxml()
    urdf = model()   # what the software believes
    # What Gazebo builds: the same rover with errors nobody tells the software about.
    real = os.path.join(out, 'real.urdf')
    with open(real, 'w') as f:
        deg = lambda name: float(os.environ.get(name) or 0)
        f.write(imperfect(model(cam_tilt=str(math.radians(deg('SIM_CAM_TILT_DEG'))),
                                cam_pan=str(math.radians(deg('SIM_CAM_PAN_DEG'))),
                                cam_hz=os.environ.get('SIM_CAM_HZ') or '30'),
                          deg('SIM_JOINT_ERR_DEG'), deg('SIM_PLAY_DEG'), int(os.environ.get('SIM_SEED') or 1),
                          float(os.environ['SIM_BASE_PLAY_DEG']) if os.environ.get('SIM_BASE_PLAY_DEG') else None,
                          deg('SIM_WOBBLE_DEG')))
    show = bool(os.environ.get('SIM_VIEW') or os.environ.get('SIM_RECORD'))
    delayed = float(os.environ.get('SIM_CAM_DELAY_MS') or 0) > 0
    lit = any(os.environ.get(k) not in (None, '', '0') for k in ('SIM_SUN', 'SIM_EXPOSURE', 'SIM_WARM'))
    spawner = lambda c: Node(package='controller_manager', executable='spawner', arguments=[c])
    return LaunchDescription([
        ExecuteProcess(cmd=['ign', 'gazebo', '-v', '2', '-r', '-s', '--headless-rendering', world],
                       additional_env={'IGN_GAZEBO_RESOURCE_PATH': os.path.dirname(share),
                                       'GZ_SIM_RESOURCE_PATH': os.path.dirname(share),
                                       'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': os.environ['LD_LIBRARY_PATH']}),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'publish_frequency': 100.0}],
             remappings=[('joint_states', '/joint_states_known')]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'typing', '-file', real, '-name', 'mi_rover']),
        spawner('joint_state_broadcaster'), spawner('brazo_controller'), spawner('finger_controller'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/zed/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                        '/zed/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                        '/model/mi_rover/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
             remappings=[('/zed/image', '/zed/image_raw')] if lit else
             [('/zed/image', '/zed/image_now')] if delayed else []),
        *([ExecuteProcess(cmd=['python3', os.path.join(here, 'light.py')])] if lit else []),
        *([ExecuteProcess(cmd=['python3', os.path.join(here, 'delay.py')])] if delayed else []),
        ExecuteProcess(cmd=['python3', os.path.join(here, 'rover.py')], output='screen'),
        Node(package='arm_ik', executable='arm_node',
             output='screen',
             parameters=[{'publish_on_action': True, 'start_pose_deg': [0.0, 90.0, 0.0, 0.0, 0.0],
                          'max_step_deg_per_tick': 0.6,      # 30 degrees a second
                          'joint_state_topic': '/arm_feedback', 'joint_state_in_degrees': True}]),
        Node(package='zed_aruco', executable='key_typer', output='screen',
             parameters=[{'keymap': os.path.join(out, 'keymap.json'),
                          'save_look': os.path.join(out, 'look.png'),
                          'contact_sensor': os.environ.get('SIM_CONTACT') != 'none',
                          'visual_servo': os.environ.get('SIM_SERVO', '1') != '0',
                          'compensate_delay': os.environ.get('SIM_COMP') != '0',
                          **{k: float(os.environ['SIM_' + k.upper()]) for k in ('kp', 'ki')
                             if os.environ.get('SIM_' + k.upper())}}]),
        *([Node(package='zed_aruco', executable='vision_view', output='screen',
                parameters=[{'keymap': os.path.join(out, 'keymap.json'), 'record': out,
                             'window': bool(os.environ.get('SIM_VIEW'))}])] if show else []),
    ])
