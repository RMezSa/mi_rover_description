#!/usr/bin/env python3
"""Runs typing trials and scores them. The controller never sees anything in here."""
import json
import math
import os
import random
import re
import subprocess
import sys
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Quaternion
from tf2_msgs.msg import TFMessage
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keyboard  # noqa: E402

PRESS_DEPTH = 0.002   # a key counts once the tip is 2 mm past the key surface
JAWS = np.array([[0, 0.040, 0.144], [0, -0.132, 0.144]])   # the ends of the open gripper, in the frame of Link_5
TRIP_DEPTH = 0.003    # the fingertip switch is stiffer than the key, so it trips after the key does


def quat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def labels(word):
    """The keys that type this word."""
    return ['space' if c == ' ' else c for c in word]


def words(n, rng):
    """The words to type: given on the command line, asked for one at a time, or random."""
    given = [w.strip().lower() for w in os.environ.get('SIM_WORDS', '').splitlines() if w.strip()]
    if given:
        yield from given
    elif os.environ.get('SIM_ASK'):
        while True:
            try:
                word = input('\nWord to type (just Enter to finish): ').strip().lower()
            except (EOFError, KeyboardInterrupt):
                return
            if not word:
                return
            yield word
    else:
        for _ in range(n):
            yield ''.join(rng.choice('abcdefghijklmnopqrstuvwxyz') for _ in range(rng.randint(3, 6)))


def placement(rng, i):
    """Where the keyboard is, seen from the rover: x, y, z in metres, then yaw, tilt and roll in radians.

    Only where one is from the other matters, so this also stands for a rover parked in the wrong place.
    """
    exact = os.environ.get('SIM_PLACE')
    cm, deg = (float(os.environ.get(k) or 0) for k in ('SIM_PLACE_CM', 'SIM_PLACE_DEG'))
    if exact:
        each = exact.split(';')
        off = [float(v) for v in each[i % len(each)].split()] + [0.0]*6
    elif cm or deg:
        off = [rng.uniform(-cm, cm) for _ in range(3)] + [rng.uniform(-deg, deg) for _ in range(3)]
    else:
        off = [100*rng.uniform(-.03, .03), 100*rng.uniform(-.05, .05), 100*rng.uniform(-.04, .04), rng.uniform(-8, 8), 0, 0]
    return (1.07 + off[0]/100, off[1]/100, 0.80 + off[2]/100, *(math.radians(v) for v in off[3:6]))


class Judge(Node):
    def __init__(self):
        super().__init__('judge')
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.status = None
        self.create_subscription(String, '/keyboard/typing_status', self.on_status, 10)
        self.pub = self.create_publisher(String, '/keyboard/launch_key', 10)
        self.mode_pub = self.create_publisher(String, '/arm_mode/current', 10)
        self.jam_pub = self.create_publisher(Bool, '/sim/jam', 10)
        self.stuck_pub = self.create_publisher(Bool, '/sim/finger_stuck', 1)
        self.safety, self.raw = '', {}
        self.create_subscription(String, '/keyboard/safety', lambda m: setattr(self, 'safety', m.data), 10)
        self.joint_pubs = [self.create_publisher(Float64, f'/arm_teleop/joint{i}', 1) for i in range(1, 5)]
        self.go_pub = self.create_publisher(Bool, '/keyboard/go', 10)      # the operator's button
        self.keys = keyboard.keys()
        self.typed, self.errors, self.down = [], [], False
        self.pos, self.R, self.word = None, None, ''
        self.path = []     # the true fingertip over time, to measure wobble
        self.jaw, self.key_height = -1e3, float(os.environ.get('SIM_KEY_HEIGHT_MM') or 0)     # mm the gripper went in
        self.peak, self.depths = 0.0, []
        self.contact_pub = self.create_publisher(Bool, '/keyboard/contact_pressed', 10)   # the simulated sensor
        self.belief = []   # how far the real tip is from where the software believes it is, in mm
        self.create_subscription(TFMessage, '/model/mi_rover/pose', self.on_pose, 50)
        self.image, self.joints, self.frames = None, {}, 0
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(CameraInfo, '/zed/camera_info', self.on_info, qos_profile_sensor_data)

    def on_joints(self, m):
        self.raw = dict(zip(m.name, m.position))
        self.joints = {n: round(math.degrees(p), 1) for n, p in zip(m.name, m.position) if 'Joint' in n}

    def on_info(self, m):
        self.frames += 1

    def on_image(self, m):
        self.image = m

    def on_status(self, m):
        self.status = m.data

    def on_pose(self, m):
        for t in m.transforms:
            if t.child_frame_id.split('::')[-1].split('/')[-1] == 'finger_tip':
                p, at = t.transform.translation, t.header.stamp
                self.path.append([at.sec + at.nanosec*1e-9, p.x, p.y, p.z])
                self.watch(p)
            if t.child_frame_id.split('::')[-1].split('/')[-1] == 'Link_5' and self.pos is not None:
                p = t.transform.translation
                jaws = JAWS @ quat(t.transform.rotation).T + [p.x, p.y, p.z]
                for x, y, z in (jaws - self.pos) @ self.R:
                    if abs(x) < keyboard.PANEL_W/2 and abs(y) < keyboard.PANEL_H/2:
                        on_keys = abs(x) < keyboard.CASE_W/2 and abs(y) < keyboard.CASE_H/2
                        self.jaw = max(self.jaw, float(1000*z) - (0 if on_keys else self.key_height))

    def watch(self, t):
        """t is the true fingertip position from Gazebo. The rover model sits at the world origin."""
        if self.pos is None:
            return
        p = self.R.T @ (np.array([t.x, t.y, t.z]) - self.pos)
        if abs(p[0]) > keyboard.PANEL_W/2 or abs(p[1]) > keyboard.PANEL_H/2:
            p[2] = -1.0      # beside the panel there is nothing to touch
        if os.environ.get('SIM_CONTACT') not in ('dead', 'none'):
            self.contact_pub.publish(Bool(data=bool(p[2] > TRIP_DEPTH)))
        if p[2] > 0:
            self.peak = max(self.peak, p[2])
        elif self.peak > 0:
            self.depths.append(round(1000*self.peak, 1))   # how far past the surface each push went
            self.peak = 0.0
        if p[2] < 0:
            self.down = False
        elif p[2] > PRESS_DEPTH and not self.down:
            self.down = True
            near = min(self.keys, key=lambda k: math.hypot(self.keys[k][0]-p[0], self.keys[k][1]-p[1]))
            x, y, w, h = self.keys[near]
            inside = abs(p[0]-x) < w/2 - .0015 and abs(p[1]-y) < h/2 - .0015
            self.typed.append(near if inside else '?')
            # Miss distance is to the key that was asked for, not to the nearest one.
            n = len(self.typed) - 1
            x, y = self.keys[self.word[n]][:2] if n < len(self.word) else (x, y)
            self.errors.append((near, 1000*(p[0]-x), 1000*(p[1]-y)))
            try:
                b = self.buf.lookup_transform('world', 'finger_tip', Time()).transform.translation
                self.belief.append(round(1000*math.dist((b.x, b.y, b.z), (t.x, t.y, t.z)), 1))
            except tf2_ros.TransformException:
                pass

    def start_arm(self, rng, deg):
        """Leave the arm somewhere else, as a person would: every joint up to deg from the usual start."""
        now = [-self.joints['Joint_1'], 90 - self.joints['Joint_2'], -self.joints['Joint_3'], -self.joints['Joint_4']]
        to = [q + rng.uniform(-deg, deg) for q in (0, 90, 0, 0)]
        steps = int(max(abs(a - b) for a, b in zip(now, to))) + 1
        for n in range(1, steps + 1):       # one degree at a time
            for pub, a, b in zip(self.joint_pubs, now, to):
                pub.publish(Float64(data=a + (b - a)*n/steps))
            self.wait(lambda: False, 0.03)
        self.wait(lambda: False, 1.0)
        return to

    def place(self, x, y, z, yaw, tilt=0.0, roll=0.0):
        """Move the keyboard. x right, y down and z into the panel, seen from the rover.

        yaw: turned to one side. tilt: the top leans away. roll: one end higher than the other.
        """
        self.pos = np.array([x, y, z])
        (a, b), (c, d), (e, f) = ((math.cos(v/2), math.sin(v/2)) for v in (yaw, tilt, roll))
        q = Quaternion(w=a*c*e + b*d*f, x=a*c*f - b*d*e, y=a*d*e + b*c*f, z=b*c*e - a*d*f)
        self.R = quat(q) @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        req = (f'name: "keyboard", position: {{x: {x}, y: {y}, z: {z}}}, '
               f'orientation: {{x: {q.x}, y: {q.y}, z: {q.z}, w: {q.w}}}')
        r = subprocess.run(['ign', 'service', '-s', '/world/typing/set_pose', '--reqtype', 'ignition.msgs.Pose',
                            '--reptype', 'ignition.msgs.Boolean', '--timeout', '2000', '--req', req],
                           capture_output=True, text=True)
        return 'true' in r.stdout

    def fault(self, name, ended):
        """Break something in the middle of the word, when the finger is going out to the second key."""
        finger = lambda: 1000*self.raw.get('finger_joint', 0.0)
        arm = lambda: np.degrees([self.raw[f'Joint_{i}'] for i in range(1, 5)])
        pushing = lambda: len(self.typed) == 1 and not self.down and finger() > 5
        moving = lambda: len(self.typed) == 1 and self.down is False and finger() < 1
        # A jam only shows when the arm has to move, so break that one between two keys.
        self.wait(lambda: ended() or (moving if name == 'jam' else pushing)(), 90)
        if ended():
            print(f'FAULT {name}: never got to cause it, {self.status}')
            return
        if name == 'hiccup':       # the camera misses more than a second: it should go on typing
            subprocess.run(['pkill', '-STOP', '-f', 'sim/light.py'])
            self.wait(lambda: False, 1.3)
            subprocess.run(['pkill', '-CONT', '-f', 'sim/light.py'])
            print('FAULT hiccup: the camera stopped for 1.3 s')
            return
        if name == 'finger':       # it stays out: the arm must not move with it there
            self.stuck_pub.publish(Bool(data=True))
            self.wait(lambda: ended() or len(self.typed) == 2, 60)      # until then it still goes to that key
            held, moved = arm(), 0.0
            while not ended():
                self.wait(lambda: False, 0.05)
                moved = max(moved, np.abs(arm() - held).max())
            print(f'FAULT finger: {self.status}. The arm moved {moved:.2f} deg with the finger {finger():.0f} mm out', flush=True)
            return
        end = time.time() + 15
        if name == 'crash':
            subprocess.run(['pkill', '-STOP', '-f', 'lib/zed_aruco/key_typer'])
        if name == 'camera':
            subprocess.run(['pkill', '-STOP', '-f', 'sim/light.py'])
        if name == 'stop':
            self.go_pub.publish(Bool(data=False))
        if name == 'jam':
            self.jam_pub.publish(Bool(data=True))
        t0, when = time.time(), None
        before = arm()
        while time.time() < end:
            if name == 'manual':
                self.mode_pub.publish(String(data='jog'))
            self.wait(lambda: False, 0.05)
            if when is None and self.safety.startswith('stopped'):
                when, held, out, letters = time.time() - t0, arm(), finger(), len(self.typed)
                self.wait(lambda: False, 0.3)      # the order needs a moment to reach the motors
                held, out = arm(), finger()
        if when is None:
            print(f'FAULT {name}: NOT CAUGHT. Arm moved {np.abs(arm() - before).max():.1f} deg, finger at {finger():.0f} mm')
            return
        print(f'FAULT {name}: caught after {when:.2f} s ({self.safety}). In the seconds after that the arm moved '
              f'{np.abs(arm() - held).max():.2f} deg and the finger {finger() - out:+.1f} mm; letters typed later: {len(self.typed) - letters}', flush=True)

    def wait(self, cond, seconds):
        end = time.time() + seconds
        while time.time() < end and not cond():
            rclpy.spin_once(self, timeout_sec=0.02)
        return cond()


def main():
    n, seed = int(sys.argv[1]), int(sys.argv[2])
    rng = random.Random(seed)
    rclpy.init()
    j = Judge()
    if not j.wait(lambda: j.status == 'ready', 25):
        sys.exit('controller never became ready')
    for _ in range(20):      # Gazebo stutters while it loads; an operator would not start before a steady picture
        j.frames = 0
        j.wait(lambda: False, 1.5)
        if j.frames > 0.8*1.5*float(os.environ.get('SIM_CAM_HZ') or 30):
            break
    rows, frames, watched = [], 0, 0.0
    for i, word in enumerate(words(n, rng)):
        pose = placement(rng, i)
        j.word = labels(word)
        placed = j.place(*pose)
        j.wait(lambda: False, 0.5)
        if os.environ.get('SIM_ARM_START_DEG'):
            j.go_pub.publish(Bool(data=False))      # the arm node lets go of the joints while it is stopped
            j.wait(lambda: False, 1.2)
            j.start_arm(rng, float(os.environ['SIM_ARM_START_DEG']))
        # down=True: a key only counts after the finger has first been clear of the panel.
        j.typed, j.errors, j.down, j.status, t0 = [], [], True, None, time.time()
        j.peak, j.depths, j.jaw = 0.0, [], -1e3
        for go in (False, True):      # a new attempt: the button has to be released and pressed
            j.go_pub.publish(Bool(data=go))
            j.wait(lambda: False, 0.2)
        j.pub.publish(String(data=word))
        j.frames = 0
        ended = lambda: j.status is not None and j.status.startswith(('done', 'fail'))
        if os.environ.get('SIM_FAULT'):
            j.fault(os.environ['SIM_FAULT'], ended)
        j.wait(ended, 5 if os.environ.get('SIM_FAULT') not in (None, '', 'hiccup') else 60 + 25*len(word))
        frames, watched = frames + j.frames, watched + time.time() - t0
        ok = bool(placed and j.typed == j.word and j.jaw < 0)
        j.pos = None   # stop judging before the keyboard moves
        rows.append(dict(word=word, typed=j.typed, ok=ok, status=j.status, seconds=time.time()-t0,
                         pose=pose, errors=j.errors, depths=j.depths, gripper=j.jaw, joints=j.joints))
        j.typed, j.errors, errors, depths = [], [], j.errors, j.depths
        j.image, sub = None, j.create_subscription(Image, '/zed/image', j.on_image, qos_profile_sensor_data)
        j.wait(lambda: j.image, 2)
        j.destroy_subscription(sub)
        if j.image:   # what the camera saw at the end of the trial
            cv2.imwrite(os.path.join(os.environ['SIM_OUT'], f'trial_{i+1}.jpg'),
                        CvBridge().imgmsg_to_cv2(j.image, 'bgr8'))
        e = [math.hypot(a, b) for _, a, b in errors]
        print(f"{i+1:3d} {word:7s}-> {''.join(k if len(k)==1 else '<'+k+'>' for k in rows[-1]['typed']):10s} "
              f"{'OK  ' if ok else 'FAIL'} {rows[-1]['seconds']:5.1f}s  worst miss {max(e, default=float('nan')):4.1f} mm  shallowest {min(depths, default=float('nan')):3.1f} mm  gripper {'HIT the keyboard, ' if rows[-1]['gripper'] > 0 else ''}{abs(rows[-1]['gripper']):.0f} mm {'deep' if rows[-1]['gripper'] > 0 else 'away'}  {rows[-1]['status']}", flush=True)
    if not rows:
        return
    fps, asked = frames / watched, float(os.environ.get('SIM_CAM_HZ') or 30)
    e = [math.hypot(a, b) for r in rows for _, a, b in r['errors']]
    letters = sum(len(r['word']) for r in rows)
    good = sum(a == b for r in rows for a, b in zip(labels(r['word']), r['typed']))
    print(f"\nWORDS {sum(r['ok'] for r in rows)}/{len(rows)}   LETTERS {good}/{letters}   "
          f"miss median {np.median(e) if e else float('nan'):.1f} mm, max {max(e, default=float('nan')):.1f} mm   "
          f"{sum(r['seconds'] for r in rows)/letters:.1f} s per letter   "
          f"software wrong about the tip by {np.median(j.belief) if j.belief else float('nan'):.1f} mm")
    # The camera can keep its speed while the control loop falls behind, so count what the loop really used.
    with open(os.path.join(os.environ['SIM_OUT'], 'sim.log'), errors='ignore') as f:
        aligned = re.findall(r'error per frame \[([^\]]*)\].*took ([\d.]+) s', f.read())
    seconds = sum(float(t) for _, t in aligned)
    used = sum(len(x.split(',')) for x, _ in aligned) / seconds if seconds else float('nan')
    print(f'camera {fps:.0f} frames per second, control loop used {used:.0f}' + ('' if min(fps, used) > 0.7*asked else
          f'. Asked for {asked:.0f}: the computer could not keep up, so do not judge the loop tuning with this run'))
    json.dump(j.path, open(os.path.join(os.environ['SIM_OUT'], 'tip_path.json'), 'w'))
    json.dump(rows, open(os.path.join(os.environ['SIM_OUT'], f'result_{seed}.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
