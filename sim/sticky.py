"""Motors that ignore small moves: a joint stays put until it is asked for more than SIM_STICK_DEG."""
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

rclpy.init()
node, stick, at = Node('sticky_motors'), float(os.environ['SIM_STICK_DEG']), {}


def relay(name):
    pub = node.create_publisher(Float64, f'motor/{name}', 1)

    def on_command(m):
        if name not in at or abs(m.data - at[name]) > stick:
            at[name] = m.data
        pub.publish(Float64(data=at[name]))
    node.create_subscription(Float64, f'arm_teleop/{name}', on_command, 1)


for i in range(1, 5):
    relay(f'joint{i}')
rclpy.spin(node)
