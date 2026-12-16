"""Capture documentation screenshots from a running traffic_world launch.

- Spawns two temporary 'docs cameras' into the Gazebo world (overview + junction).
- Saves robot debug image + world shots at key moments:
    debug_red.png      : behavior state STOP (red light detected)
    gazebo_world.png   : overview while stopped at red
    debug_arrow.png    : shortly after APPROACH_TURN (arrow detected)
    gazebo_turn.png    : junction view mid-turn
usage: capture.py <out_dir> [world_name]
"""
import json
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.image_pb2 import Image as GzImage
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

OUT = sys.argv[1]
WORLD = sys.argv[2] if len(sys.argv) > 2 else 'traffic_t_junction'
os.makedirs(OUT, exist_ok=True)

CAMS = {
    # name: (x, y, z, roll, pitch, yaw, hfov)
    'overview': (0.0, -4.2, 4.6, 0, 0.62, 1.5708, 1.15),
    'junction': (2.6, 4.6, 3.4, 0, 0.62, 2.19, 1.25),
}


def cam_sdf(name, pose, hfov):
    return f"""<?xml version="1.0"?>
<sdf version="1.6"><model name="docs_cam_{name}"><static>true</static>
<pose>{' '.join(str(v) for v in pose)}</pose>
<link name="link"><sensor name="cam" type="camera">
<always_on>true</always_on><update_rate>5</update_rate><topic>/docs_cam/{name}</topic>
<camera><horizontal_fov>{hfov}</horizontal_fov>
<image><width>1280</width><height>720</height><format>R8G8B8</format></image>
<clip><near>0.05</near><far>60</far></clip></camera>
</sensor></link></model></sdf>"""


gz = GzNode()
latest = {}
lock = threading.Lock()


def make_cb(name):
    def cb(msg):
        buf = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = buf[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        with lock:
            latest[name] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return cb


srv = f'/world/{WORLD}/create'
while srv not in gz.service_list():
    time.sleep(0.5)
for name, (*pose, hfov) in CAMS.items():
    req = EntityFactory(name=f'docs_cam_{name}', sdf=cam_sdf(name, pose, hfov))
    ok, rep = gz.request(srv, req, EntityFactory, Boolean, 3000)
    print('spawn docs cam', name, ok and rep.data, flush=True)
    gz.subscribe(GzImage, f'/docs_cam/{name}', make_cb(name))


class Cap(Node):
    def __init__(self):
        super().__init__('docs_capture')
        self.state = None
        self.state_since = None
        self.debug = None
        self.perc = {}
        self.saved = set()
        self.create_subscription(String, '/behavior/state', self.on_state, 10)
        self.create_subscription(String, '/traffic/state', lambda m: setattr(self, 'perc', json.loads(m.data)), 10)
        self.create_subscription(Image, '/traffic/debug_image', self.on_debug, 1)
        self.create_timer(0.1, self.tick)

    def on_debug(self, m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
        self.debug = img.reshape(m.height, m.width, 3).copy()

    def on_state(self, m):
        if m.data != self.state:
            self.state, self.state_since = m.data, time.monotonic()
            print('state', m.data, flush=True)

    def save_debug(self, fname):
        big = cv2.resize(self.debug, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        cv2.imwrite(os.path.join(OUT, fname), big)
        print('saved', fname, self.perc, flush=True)
        self.saved.add(fname)

    def save_cam(self, cam, fname):
        with lock:
            img = latest.get(cam)
        if img is None:
            print('no frame yet for', cam, flush=True)
            return
        cv2.imwrite(os.path.join(OUT, fname), img)
        print('saved', fname, flush=True)
        self.saved.add(fname)

    def tick(self):
        dt = time.monotonic() - (self.state_since or time.monotonic())
        if self.state == 'STOP' and dt > 2.0 and self.debug is not None:
            if 'debug_red.png' not in self.saved and self.perc.get('light') == 'RED':
                self.save_debug('debug_red.png')
            if 'gazebo_world.png' not in self.saved:
                self.save_cam('overview', 'gazebo_world.png')
        if self.state == 'APPROACH_TURN' and dt > 0.8 and 'debug_arrow.png' not in self.saved:
            self.save_debug('debug_arrow.png')
        if self.state in ('TURN_LEFT', 'TURN_RIGHT'):
            self.turned = True
        if getattr(self, 'turned', False) and self.state == 'DRIVE' and dt > 4.0 \
                and 'gazebo_turn.png' not in self.saved:
            self.save_cam('junction', 'gazebo_turn.png')


rclpy.init()
n = Cap()
deadline = time.monotonic() + 420
want = {'debug_red.png', 'gazebo_world.png', 'debug_arrow.png', 'gazebo_turn.png'}
while rclpy.ok() and not want <= n.saved and time.monotonic() < deadline:
    rclpy.spin_once(n, timeout_sec=0.1)
print('DONE', sorted(n.saved & want), flush=True)
