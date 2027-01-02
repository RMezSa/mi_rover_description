"""What the light does to the camera, added to every image. The shadows come from Gazebo (SIM_SUN=1).

SIM_EXPOSURE  3: three times too much light reaches the sensor, 0.1: ten times too little
SIM_WARM      0.5: sunset, more red and less blue. Negative: blue shade
It changes slowly by a third up and down, like thin clouds passing, and adds sensor noise.
"""
import math
import os
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

cv2.setNumThreads(2)
rclpy.init()
node, bridge, latest = Node('camera_light'), CvBridge(), []
gain, warm = float(os.environ.get('SIM_EXPOSURE') or 1), float(os.environ.get('SIM_WARM') or 0)
out = '/zed/image_now' if float(os.environ.get('SIM_CAM_DELAY_MS') or 0) > 0 else '/zed/image'
pub = node.create_publisher(Image, out, qos_profile_sensor_data)
light = (np.arange(256) / 255) ** 2.2          # pixel value to light
noise = np.random.default_rng(1).normal(128, 4, (1200, 2100, 3)).clip(0, 255).astype(np.uint8)


def on_image(m):
    im = bridge.imgmsg_to_cv2(m, 'bgr8')
    now = gain * (1 + math.sin(time.time()) / 3)
    table = np.stack([np.clip(light * now * (1 + k * warm), 0, 1) ** (1 / 2.2) * 255 for k in (-1, 0, 1)], 1)
    im = cv2.LUT(im, table.astype(np.uint8).reshape(256, 1, 3))
    y, x = np.random.randint(0, 100, 2)
    im = cv2.addWeighted(im, 1, noise[y:y + im.shape[0], x:x + im.shape[1]], 1, -128)
    new = bridge.cv2_to_imgmsg(im, 'bgr8')
    new.header = m.header
    pub.publish(new)


node.create_subscription(Image, '/zed/image_raw', on_image, qos_profile_sensor_data)
rclpy.spin(node)
