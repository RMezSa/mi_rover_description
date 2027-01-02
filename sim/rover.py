"""The parts of the real rover that Gazebo does not have, between the software and the simulated motors.

Finger:   the real actuator only understands out (1), in (-1) and stop (0), and nothing tells where it is.
          It obeys the last order forever, the worst its firmware could do. Its speed is a hidden guess.
Motors:   0.1 s behind their orders. With SIM_STICK_DEG a joint ignores moves smaller than that. /sim/jam makes the shoulder stop dead.
          /sim/finger_stuck: the finger goes out but no longer comes in.
Feedback: the angles of joints 1 to 4 in the arm's own convention, in degrees.
"""
import math
import os
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Int32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

STROKE, PERIOD, DELAY = 0.060, 0.01, 0.05     # m, s, s from the order until it moves
NAMES = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4']


class Rover(Node):
    def __init__(self):
        super().__init__('simulated_rover')
        seed = int(os.environ.get('SIM_SEED') or 1)
        self.speed = 0.020 * random.Random(3000 + seed).uniform(0.8, 1.2)
        self.stick, self.at, self.jam, self.stuck = float(os.environ.get('SIM_STICK_DEG') or 0), {}, False, False
        self.orders, self.out = [(0.0, 0.0)], 0.0
        self.finger = self.create_publisher(JointTrajectory, '/finger_controller/joint_trajectory', 1)
        self.known = self.create_publisher(JointState, '/joint_states_known', 10)
        self.feedback = self.create_publisher(JointState, '/arm_feedback', 10)
        self.create_subscription(Float64, '/arm_teleop/linear_actuator', self.on_finger, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Bool, '/sim/jam', lambda m: setattr(self, 'jam', m.data), 1)
        self.create_subscription(Bool, '/sim/finger_stuck', lambda m: setattr(self, 'stuck', m.data), 1)
        self.arm, self.arm_sent = self.create_publisher(JointTrajectory, '/brazo_controller/joint_trajectory', 1), None
        for i in range(1, 5):
            self.create_subscription(Float64, f'/arm_teleop/joint{i}', lambda m, i=i: self.on_joint(i, m.data), 1)
        self.create_subscription(Int32, '/arm_teleop/joint5', lambda m: self.at.update({5: m.data - 178.0}), 1)
        self.create_timer(0.02, self.move_arm)
        self.create_timer(PERIOD, self.move_finger)

    def on_joint(self, i, deg):
        stuck = self.jam and i == 2
        if i not in self.at or (abs(deg - self.at[i]) > self.stick and not stuck):
            self.at[i] = deg

    def move_arm(self):
        """The real arm counts from the horizontal and up; the model stands with its upper arm vertical."""
        if len(self.at) < 5 or self.at == self.arm_sent:
            return
        self.arm_sent = dict(self.at)
        a, b, c, d, e = (self.at[i] for i in range(1, 6))
        p = JointTrajectoryPoint(positions=[math.radians(q) for q in (-a, 90 - b, -c, -d, e)])
        p.time_from_start.nanosec = 10_000_000      # the simulated motors add their own 0.1 s
        self.arm.publish(JointTrajectory(joint_names=NAMES + ['Joint_5'], points=[p]))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_finger(self, m):
        if m.data != self.orders[-1][1]:
            self.orders.append((self.now() + DELAY, m.data))

    def move_finger(self):
        """One smooth movement for each new order, to the end of the stroke or until the next order."""
        if len(self.orders) < 2 or self.orders[1][0] > self.now():
            return
        self.orders.pop(0)
        order = self.orders[0][1]
        to = STROKE if order > 0 else 0.0 if order < 0 and not self.stuck else self.out
        seconds = max(abs(to - self.out) / self.speed, 0.02)
        p = JointTrajectoryPoint(positions=[to])
        p.time_from_start.sec, p.time_from_start.nanosec = int(seconds), int(seconds % 1 * 1e9)
        self.finger.publish(JointTrajectory(joint_names=['finger_joint'], points=[p]))

    def on_joints(self, m):
        q = dict(zip(m.name, m.position))
        self.out = q.get('finger_joint', self.out)
        # The software never learns how far out the finger is: for it, the finger is always in.
        self.known.publish(JointState(header=m.header, name=m.name,
                                      position=[0.0 if n == 'finger_joint' else p for n, p in q.items()]))
        if all(n in q for n in NAMES):
            a, b, c, d = (math.degrees(q[n]) for n in NAMES)
            self.feedback.publish(JointState(header=m.header, name=['joint1', 'joint2', 'joint3', 'joint4'],
                                             position=[-a, 90 - b, -c, -d]))


rclpy.init()
rclpy.spin(Rover())
