"""Record composited demo frames (sim-time paced, 15 fps) from a running traffic_world launch.

World view (docs camera, switches overview -> junction) + robot debug image PiP + HUD + caption.
Frames are written as JPEG to <out_dir>/f_00000.jpg plus <out_dir>/frames.txt with "<idx> <state>".
usage: record.py <out_dir> <arrow: left|right>
"""
import json
import math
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
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import String

OUT, ARROW = sys.argv[1], sys.argv[2].upper()
WORLD = 'traffic_t_junction'
FPS = 15
W, H = 1280, 720
os.makedirs(OUT, exist_ok=True)

CAMS = {
    'overview': (0.0, -4.2, 4.6, 0, 0.55, 1.5708, 1.15),
    'junction': (0.0, 2.0, 5.5, 0, 0.85, 1.5708, 1.45),
}
ARROW_ID = 'KIRI' if ARROW == 'LEFT' else 'KANAN'


def cam_sdf(name, pose, hfov):
    return f"""<?xml version="1.0"?>
<sdf version="1.6"><model name="docs_cam_{name}"><static>true</static>
<pose>{' '.join(str(v) for v in pose)}</pose>
<link name="link"><sensor name="cam" type="camera">
<always_on>true</always_on><update_rate>{FPS}</update_rate><topic>/docs_cam/{name}</topic>
<camera><horizontal_fov>{hfov}</horizontal_fov>
<image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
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

FONT = cv2.FONT_HERSHEY_SIMPLEX
STATE_COLORS = {'DRIVE': (90, 200, 90), 'SLOW': (0, 200, 255), 'STOP': (60, 60, 235),
                'APPROACH_TURN': (230, 160, 60), 'TURN_LEFT': (230, 160, 60),
                'TURN_RIGHT': (230, 160, 60), 'EMERGENCY': (40, 40, 255), 'WAIT_CAMERA': (160, 160, 160)}
LAMP_COLORS = {'RED': (40, 40, 255), 'GREEN': (60, 220, 60), 'YELLOW': (0, 220, 255)}


def text(img, s, org, scale, color, thick=1):
    cv2.putText(img, s, org, FONT, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(img, s, org, FONT, scale, color, thick, cv2.LINE_AA)


class Rec(Node):
    def __init__(self):
        super().__init__('docs_recorder')
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.state, self.lamp, self.perc, self.debug, self.odom = None, None, {}, None, None
        self.phase = 'start'          # start -> stopped -> green -> turned
        self.idx, self.t0, self.done_at = 0, None, None
        self.meta = open(os.path.join(OUT, 'frames.txt'), 'w')
        self.create_subscription(String, '/behavior/state', self.on_state, 10)
        self.create_subscription(String, '/traffic_light/color', lambda m: setattr(self, 'lamp', m.data), 10)
        self.create_subscription(String, '/traffic/state', lambda m: setattr(self, 'perc', json.loads(m.data)), 10)
        self.create_subscription(Image, '/traffic/debug_image', self.on_debug, 1)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m.pose.pose.position), 10)
        self.create_timer(1.0 / FPS, self.tick)

    def on_debug(self, m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
        self.debug = img.reshape(m.height, m.width, 3).copy()

    def on_state(self, m):
        if m.data == self.state:
            return
        self.state = m.data
        if m.data == 'STOP':
            self.phase = 'stopped'
        elif m.data == 'DRIVE' and self.phase == 'stopped':
            self.phase = 'green'
        elif m.data.startswith('TURN_'):
            self.phase = 'turned'
        elif m.data == 'EMERGENCY' and self.done_at is None:
            self.done_at = self.now()
        print('state', m.data, flush=True)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def caption(self):
        s = self.state
        if s == 'EMERGENCY':
            return 'Dinding < 0.35 m di depan -> REM DARURAT (LiDAR, safety_node)'
        if s == 'STOP':
            return 'Lampu MERAH terdeteksi -> berhenti tepat sebelum garis stop'
        if s == 'SLOW':
            return 'Lampu KUNING -> robot melambat'
        if s == 'APPROACH_TURN':
            return f'Panah {ARROW_ID} terbaca -> maju 0.45 m ke tengah persimpangan'
        if s and s.startswith('TURN_'):
            return f'Belok {ARROW_ID} 90 derajat (pakai odometri /odom)'
        if self.phase == 'turned':
            return f'Masuk cabang {ARROW_ID.lower()}, jalan lurus (heading hold)'
        if self.phase == 'green':
            return 'Lampu HIJAU -> jalan lagi, menuju persimpangan T'
        return 'Robot maju ke utara, kamera mencari lampu lalu lintas'

    def tick(self):
        now = self.now()
        if self.t0 is None:
            if self.state is None:
                return
            self.t0 = now
        with lock:
            cam = 'junction' if (self.odom is not None and self.odom.x > 5.0) else 'overview'
            world = latest.get(cam)
        if world is None or self.debug is None:
            return
        f = world.copy()
        # PiP robot camera
        pip = cv2.resize(self.debug, (400, 300), interpolation=cv2.INTER_NEAREST)
        x0, y0 = W - 400 - 20, H - 300 - 20
        f[y0 - 3:y0 + 303, x0 - 3:x0 + 403] = (255, 255, 255)
        f[y0:y0 + 300, x0:x0 + 400] = pip
        text(f, 'Kamera robot (/traffic/debug_image)', (x0, y0 - 10), 0.5, (255, 255, 255))
        # HUD
        cv2.rectangle(f, (0, 0), (W, 56), (25, 25, 25), cv2.FILLED)
        st = self.state or '-'
        text(f, f'State: {st}', (16, 38), 0.9, STATE_COLORS.get(st, (255, 255, 255)), 2)
        lamp = self.lamp or '-'
        text(f, 'Lampu:', (400, 38), 0.8, (230, 230, 230), 2)
        cv2.circle(f, (530, 30), 13, LAMP_COLORS.get(lamp, (90, 90, 90)), cv2.FILLED)
        text(f, lamp, (552, 38), 0.8, LAMP_COLORS.get(lamp, (230, 230, 230)), 2)
        text(f, f'Panah: {self.perc.get("arrow", "-")}', (720, 38), 0.8, (230, 230, 230), 2)
        text(f, f't = {now - self.t0:5.1f} s', (1080, 38), 0.8, (230, 230, 230), 2)
        # caption
        cap = self.caption()
        (tw, th), _ = cv2.getTextSize(cap, FONT, 0.8, 2)
        cv2.rectangle(f, (16, H - 70), (16 + tw + 24, H - 26), (25, 25, 25), cv2.FILLED)
        text(f, cap, (28, H - 38), 0.8, (255, 255, 255), 2)
        cv2.imwrite(os.path.join(OUT, f'f_{self.idx:05d}.jpg'), f, [cv2.IMWRITE_JPEG_QUALITY, 92])
        self.meta.write(f'{self.idx} {st}\n')
        self.idx += 1

    def finished(self):
        return self.done_at is not None and self.now() - self.done_at > 3.0


rclpy.init()
n = Rec()
deadline = time.monotonic() + 540
while rclpy.ok() and not n.finished() and time.monotonic() < deadline:
    rclpy.spin_once(n, timeout_sec=0.05)
n.meta.close()
print('DONE frames', n.idx, flush=True)
os._exit(0)
