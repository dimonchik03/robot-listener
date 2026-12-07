#!/usr/bin/env python3
"""Grab the virtual X screen of the Gazebo GUI as timestamped JPEG frames (runs INSIDE the sim container).

    python3 capture.py /ws/logs/demo/take1 [--fps 10] [--max 600]

Frames are named by wall-clock milliseconds, the same clock demo_driver.py stamps its events with, so
make_video.py can line captions up with the picture. The top bar of the Gazebo window is cropped here.
Stops when <out>/stop appears or after --max seconds.
"""
import argparse
import time
from pathlib import Path

from PIL import ImageGrab

parser = argparse.ArgumentParser()
parser.add_argument('out')
parser.add_argument('--fps', type=float, default=10.0)
parser.add_argument('--max', type=float, default=600.0)
parser.add_argument('--top', type=int, default=48, help='height of the window bar to crop')
parser.add_argument('--display', default=':1')
args = parser.parse_args()

out = Path(args.out)
frames = out / 'frames'
frames.mkdir(parents=True, exist_ok=True)
stop = out / 'stop'
stop.unlink(missing_ok=True)
period = 1.0 / args.fps
start = time.time()
count = 0
while time.time() - start < args.max and not stop.exists():
    tick = time.time()
    image = ImageGrab.grab(xdisplay=args.display)
    width, height = image.size
    box_h = (height - args.top) // 2 * 2
    image.crop((0, args.top, width, args.top + box_h)).save(frames / ('%d.jpg' % int(tick * 1000)), 'JPEG', quality=90)
    count += 1
    time.sleep(max(0.0, period - (time.time() - tick)))
print('captured %d frames in %.0f s' % (count, time.time() - start), flush=True)
