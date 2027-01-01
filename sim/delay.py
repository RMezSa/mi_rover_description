"""Hold every camera image back by SIM_CAM_DELAY_MS, like the delay of a real camera and its driver."""
from collections import deque
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

rclpy.init()
node, waiting = Node('camera_delay'), deque()
delay = float(os.environ['SIM_CAM_DELAY_MS']) / 1000
pub = node.create_publisher(Image, '/zed/image', qos_profile_sensor_data)
# raw=True passes the bytes along without unpacking them; the time stamp stays that of the real image.
node.create_subscription(Image, '/zed/image_now', lambda m: waiting.append((time.monotonic() + delay, m)),
                         qos_profile_sensor_data, raw=True)
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.002)
    while waiting and waiting[0][0] <= time.monotonic():
        pub.publish(waiting.popleft()[1])
