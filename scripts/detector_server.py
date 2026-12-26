"""Runs YOLO in its own Python environment. weed_mapper.py starts this for you.

ROS and the training tools need different versions of some packages, so they
run as two programs that pass plain bytes to each other.
"""
import sys
from multiprocessing.connection import Client

import numpy as np
from ultralytics import YOLO


def main():
    address, model_path, imgsz, conf = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4])
    model = YOLO(model_path)
    model.predict(np.zeros((imgsz, imgsz, 3), np.uint8), imgsz=imgsz, verbose=False)  # warm up
    with Client(address, family='AF_UNIX') as link:
        link.send('ready')
        while True:
            try:
                height, width, data = link.recv()
            except EOFError:
                return
            rgb = np.frombuffer(data, np.uint8).reshape(height, width, 3)
            res = model.predict(rgb[:, :, ::-1].copy(), imgsz=imgsz, conf=conf, verbose=False)[0].boxes
            link.send([(int(c), float(s), *map(float, b)) for c, s, b in
                       zip(res.cls.tolist(), res.conf.tolist(), res.xyxy.tolist())])


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
