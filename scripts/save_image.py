"""Save one picture from the robot's camera."""
import sys

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'camera.png'
    rclpy.init()
    node = rclpy.create_node('save_image')
    got = []
    node.create_subscription(Image, '/camera/image', got.append, qos_profile_sensor_data)
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if got:
            break
    if not got:
        sys.exit('No picture arrived on /camera/image after 10 s. Is the simulation running?')
    m = got[0]
    img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
    cv2.imwrite(path, cv2.cvtColor(img.reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR))
    print(f'Saved {path} ({m.width} x {m.height})')


main()
