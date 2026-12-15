#!/usr/bin/env python3
"""Capture RGB frames from the camera and save augmented copies for labelling.

For each captured frame it saves the original plus N variants with random
brightness, zoom and shear (small changes only).

Usage (simulation running):
  python3 capture_images.py --frames 5 --variants 10 --interval 3 --out ~/wipro_ws/raw_images
Move the items (or the lighting) between captures for more variety.
"""
import argparse
import os
import random
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


def augment(img, rng):
    h, w = img.shape[:2]
    # brightness: scale pixel values by 0.7 .. 1.3
    out = cv2.convertScaleAbs(img, alpha=rng.uniform(0.7, 1.3), beta=0)
    # zoom: crop the centre by up to 15 %, resize back to the original size
    z = rng.uniform(1.0, 1.15)
    cw, ch = int(w / z), int(h / z)
    x0, y0 = (w - cw) // 2, (h - ch) // 2
    out = cv2.resize(out[y0:y0 + ch, x0:x0 + cw], (w, h), interpolation=cv2.INTER_LINEAR)
    # shear: small horizontal shear of up to +-0.1
    s = rng.uniform(-0.1, 0.1)
    M = np.float32([[1, s, -s * h / 2], [0, 1, 0]])
    out = cv2.warpAffine(out, M, (w, h), borderMode=cv2.BORDER_REFLECT)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/camera/color/image_raw')
    ap.add_argument('--frames', type=int, default=10, help='frames to capture')
    ap.add_argument('--variants', type=int, default=10, help='augmented copies per frame')
    ap.add_argument('--interval', type=float, default=3.0, help='seconds between captures')
    ap.add_argument('--out', default='~/wipro_ws/raw_images')
    args = ap.parse_args()

    out_dir = os.path.expanduser(args.out)
    os.makedirs(out_dir, exist_ok=True)
    rng = random.Random()
    bridge = CvBridge()

    rclpy.init()
    node = rclpy.create_node('capture_images')
    latest = {'img': None}
    node.create_subscription(Image, args.topic,
                             lambda m: latest.update(img=bridge.imgmsg_to_cv2(m, 'bgr8')), 5)

    stamp = time.strftime('%H%M%S')
    for f in range(args.frames):
        latest['img'] = None
        while latest['img'] is None and rclpy.ok():          # wait for a fresh frame
            rclpy.spin_once(node, timeout_sec=0.1)
        img = latest['img']
        base = f'{stamp}_f{f:02d}'
        cv2.imwrite(os.path.join(out_dir, f'{base}_orig.jpg'), img)
        for v in range(args.variants):
            cv2.imwrite(os.path.join(out_dir, f'{base}_aug{v:02d}.jpg'), augment(img, rng))
        print(f'frame {f + 1}/{args.frames}: saved original + {args.variants} variants')
        if f < args.frames - 1:
            time.sleep(args.interval)

    print(f'Done. Images in {out_dir}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()