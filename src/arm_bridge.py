#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Float64, Int32
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math

JOINT_NAMES = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_5']

class ArmBridge(Node):
    def __init__(self):
        super().__init__('arm_bridge')

        self.joints = [0.0, 0.0, 0.0, 0.0, 0.0]
        self._received = [False] * 5  # track which joints have arrived at least once
        self._pending = False          # trajectory waiting to be sent

        self.create_subscription(Float64, 'arm_teleop/joint1', lambda m: self._update(0, math.radians(m.data)), 1)
        self.create_subscription(Float64, 'arm_teleop/joint2', lambda m: self._update(1, math.radians(m.data)), 1)
        self.create_subscription(Float64, 'arm_teleop/joint3', lambda m: self._update(2, math.radians(m.data)), 1)
        self.create_subscription(Float64, 'arm_teleop/joint4', lambda m: self._update(3, math.radians(m.data)), 1)
        self.create_subscription(Int32,   'arm_teleop/joint5', lambda m: self._update(4, math.radians(
            (m.data - 88) * 180.0 / (268 - 88) - 90.0  # inverse of arm_node myMap(-90,90 -> 88,268)
        )), 1)

        self._action_client = ActionClient(self, FollowJointTrajectory, '/brazo_controller/follow_joint_trajectory')

        # Flush at 50 Hz. A single publishJoints() call fires all 5 topics within
        # a few microseconds; the timer batches them into one trajectory goal.
        self.create_timer(0.02, self._flush)

        self.get_logger().info('arm_bridge listo')

    def _update(self, idx: int, value_rad: float):
        # arm_node speaks the real arm's convention (0 = horizontal link, + = up).
        # The URDF rests with the upper arm vertical and pitches the other way.
        self.joints[idx] = (-value_rad, math.pi / 2 - value_rad, -value_rad,
                            -value_rad, value_rad)[idx]
        self._received[idx] = True
        if all(self._received):
            self._pending = True

    def _flush(self):
        if not self._pending:
            return
        self._pending = False

        if not self._action_client.wait_for_server(timeout_sec=0.0):
            self.get_logger().warn('brazo_controller action server not available', throttle_duration_sec=2.0)
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions = list(self.joints)
        point.time_from_start = Duration(sec=0, nanosec=100_000_000)

        goal.trajectory.points = [point]
        self._action_client.send_goal_async(goal)

def main():
    rclpy.init()
    rclpy.spin(ArmBridge())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
