"""Find plants in the camera picture and mark them on the map.

For each picture:
  1. YOLO finds the plants (in detector_server.py)
  2. each box centre is turned into a point on the ground
  3. sightings close together are merged into one plant
Red markers are weeds, green ones are crops. Results go to results/<name>/.
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import tempfile
from collections import deque
from multiprocessing.connection import Listener
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

ROOT = Path(__file__).resolve().parent.parent
GROUND_Z = -0.10     # the ground is one wheel radius below base_link
MERGE_DIST = 0.06    # sightings closer than this (m) are the same plant
MIN_SIGHTINGS = 3    # ignore plants seen fewer times than this
WEED_SHARE = 0.7     # call it a weed only if 70 % of the votes agree
EDGE = 8             # ignore boxes cut off by the picture's edge (pixels)


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Plant:
    def __init__(self, xy):
        self.xy, self.seen, self.votes = np.array(xy), 0, [0.0, 0.0]

    def add(self, xy, cls, score):
        self.seen += 1
        self.xy += (np.array(xy) - self.xy) / self.seen
        self.votes[cls] += score

    @property
    def kind(self):
        # When unsure, say crop: killing a crop is worse than missing a weed
        return 'weed' if self.votes[1] >= WEED_SHARE * sum(self.votes) else 'crop'


class WeedMapper(Node):
    def __init__(self, args, link):
        super().__init__('weed_mapper', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.frame, self.link = args.frame, link
        self.out = ROOT / 'results' / args.name
        self.out.mkdir(parents=True, exist_ok=True)
        self.K, self.images, self.plants, self.views = None, deque(maxlen=5), [], []
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image', lambda m: self.images.append(m), qos_profile_sensor_data)
        self.pub = self.create_publisher(MarkerArray, '/plants', 1)
        self.create_timer(0.05, self.process)
        self.create_timer(1.0, self.publish)

    def on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def process(self):
        if self.K is None:
            return
        # Take the newest picture for which we already know the camera's position
        while self.images:
            m = self.images.pop()
            if self.tf.can_transform(self.frame, m.header.frame_id, Time.from_msg(m.header.stamp)):
                self.images.clear()
                break
        else:
            return
        t = self.tf.lookup_transform(self.frame, m.header.frame_id, Time.from_msg(m.header.stamp)).transform
        R, cam = rotation(t.rotation), np.array([t.translation.x, t.translation.y, t.translation.z])
        self.link.send((m.height, m.width, bytes(m.data)))
        boxes = self.link.recv()

        for cls, score, x1, y1, x2, y2 in boxes:
            if x1 < EDGE or y1 < EDGE or x2 > m.width - EDGE or y2 > m.height - EDGE:
                continue
            xy = self.to_ground(R, cam, (x1 + x2) / 2, (y1 + y2) / 2)
            if xy is None:
                continue
            near = min(self.plants, key=lambda p: math.dist(p.xy, xy), default=None)
            if near is None or math.dist(near.xy, xy) > MERGE_DIST:
                near = Plant(xy)
                self.plants.append(near)
            near.add(xy, cls, score)
        corners = [self.to_ground(R, cam, u, v) for u, v in
                   ((0, 0), (m.width, 0), (m.width, m.height), (0, m.height))]
        if None not in corners:
            self.views.append([round(float(c), 3) for xy in corners for c in xy])

    def to_ground(self, R, cam, u, v):
        fx, fy, cx, cy = self.K
        ray = R @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        if ray[2] > -1e-3:
            return None  # this ray never reaches the ground
        p = cam + ray * (GROUND_Z - cam[2]) / ray[2]
        return float(p[0]), float(p[1])

    def found(self):
        return [p for p in self.plants if p.seen >= MIN_SIGHTINGS]

    def publish(self):
        msg = MarkerArray()
        clear = Marker()
        clear.header.frame_id, clear.action = self.frame, Marker.DELETEALL
        msg.markers.append(clear)
        for i, p in enumerate(self.found()):
            k = Marker()
            k.header.frame_id, k.ns, k.id, k.type = self.frame, 'plants', i, Marker.CYLINDER
            k.pose.position.x, k.pose.position.y = float(p.xy[0]), float(p.xy[1])
            k.pose.position.z, k.pose.orientation.w = GROUND_Z + 0.05, 1.0
            k.scale.x = k.scale.y = 0.08
            k.scale.z = 0.1
            weed = p.kind == 'weed'
            k.color.r, k.color.g, k.color.a = (1.0, 0.1, 1.0) if weed else (0.1, 0.8, 1.0)
            msg.markers.append(k)
        self.pub.publish(msg)
        weeds = sum(p.kind == 'weed' for p in self.found())
        self.get_logger().info(f'{weeds} weeds, {len(self.found()) - weeds} crops',
                               throttle_duration_sec=5.0)

    def save(self):
        with open(self.out / 'found.csv', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['type', 'x', 'y', 'sightings'])
            w.writerows([p.kind, round(float(p.xy[0]), 4), round(float(p.xy[1]), 4), p.seen] for p in self.found())
        with open(self.out / 'views.csv', 'w', newline='') as fh:
            csv.writer(fh).writerows(self.views)
        print(f'\nSaved {len(self.found())} plants to {self.out}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default=str(ROOT / 'detector/runs/weeds/weights/best.pt'))
    ap.add_argument('--venv', default=str(ROOT / 'detector/.venv'))
    ap.add_argument('--frame', default='odom', help='odom (wheels only) or map (SLAM)')
    ap.add_argument('--name', default='run1', help='name of the results folder')
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--imgsz', type=int, default=1024)
    args = ap.parse_args()
    python = Path(args.venv).expanduser() / 'bin' / 'python'
    for f in (python, Path(args.model).expanduser()):
        if not f.exists():
            sys.exit(f'File not found: {f}')

    env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}
    with tempfile.TemporaryDirectory() as tmp:
        address = f'{tmp}/link'
        with Listener(address, family='AF_UNIX') as listener:
            print('Loading the detector ...')
            server = subprocess.Popen([str(python), str(Path(__file__).with_name('detector_server.py')), address,
                                       str(Path(args.model).expanduser()), str(args.imgsz), str(args.conf)],
                                      env=env, start_new_session=True)
            listener._listener._socket.settimeout(1.0)
            link = None
            while link is None:
                try:
                    link = listener.accept()
                except TimeoutError:
                    if server.poll() is not None:
                        sys.exit('The detector stopped. See the error above.')
            link.recv()
            print('Detector ready. Drive over the field. Press Ctrl+C to finish and save.')
            rclpy.init()
            node = WeedMapper(args, link)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
            finally:
                node.save()
                link.close()
                server.terminate()
                server.wait()
                rclpy.try_shutdown()


if __name__ == '__main__':
    main()
