"""perception_node: kamera -> status lampu lalu lintas & arah panah.

Subscribe : /camera/image_raw      (sensor_msgs/Image)
Publish   : /traffic/state         (std_msgs/String, JSON)
            /traffic/debug_image   (sensor_msgs/Image, bgr8) -> lihat di rqt_image_view

Contoh isi /traffic/state:
  {"light": "RED", "light_area": 512, "arrow": "NONE", "arrow_area": 0,
   "arrow_offset": 0.0, "raw_light": "RED", "raw_arrow": "NONE"}
"""
import json

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from traffic_reactive.vision import (DEFAULT_HSV, Debouncer, detect_arrow,
                                     detect_light, draw_debug)


def image_to_bgr(msg: Image) -> np.ndarray:
    """Konversi sensor_msgs/Image -> array BGR tanpa cv_bridge (hindari masalah versi numpy)."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Encoding {msg.encoding} belum didukung (pakai rgb8/bgr8)')
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()


def bgr_to_image(img: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = img.shape[:2]
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(img).tobytes()
    return msg


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('process_width', 320)          # resize sebelum diproses (hemat CPU)
        p('process_every_n', 1)          # lewati frame jika CPU berat
        p('red_hsv', DEFAULT_HSV['RED'])
        p('green_hsv', DEFAULT_HSV['GREEN'])
        p('yellow_hsv', DEFAULT_HSV['YELLOW'])
        p('white_s_max', 40)
        p('white_v_min', 220)
        p('min_blob_area', 40.0)         # blob terkecil yang digambar di debug
        p('light_active_area', 350.0)    # lampu dianggap "dekat" jika luas >= ini
        p('arrow_active_area', 1200.0)   # panah dianggap "dekat" jika luas >= ini
        p('arrow_margin', 0.08)
        p('debounce_frames', 3)
        p('publish_debug', True)

        gp = self.get_parameter
        self.hsv = {
            'RED': list(gp('red_hsv').value),
            'GREEN': list(gp('green_hsv').value),
            'YELLOW': list(gp('yellow_hsv').value),
        }
        self.process_width = int(gp('process_width').value)
        self.every_n = max(1, int(gp('process_every_n').value))
        self.white_s_max = int(gp('white_s_max').value)
        self.white_v_min = int(gp('white_v_min').value)
        self.min_area = float(gp('min_blob_area').value)
        self.light_active = float(gp('light_active_area').value)
        self.arrow_active = float(gp('arrow_active_area').value)
        self.arrow_margin = float(gp('arrow_margin').value)
        self.publish_debug = bool(gp('publish_debug').value)
        n = int(gp('debounce_frames').value)
        self.light_deb = Debouncer(n)
        self.arrow_deb = Debouncer(n)
        self.frame_count = 0

        self.state_pub = self.create_publisher(String, '/traffic/state', 10)
        self.debug_pub = self.create_publisher(Image, '/traffic/debug_image', 1)
        self.create_subscription(Image, gp('image_topic').value, self.on_image,
                                 qos_profile_sensor_data)
        self.get_logger().info('perception_node siap, menunggu gambar kamera...')

    def on_image(self, msg: Image):
        self.frame_count += 1
        if self.frame_count % self.every_n:
            return
        try:
            bgr = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return

        if self.process_width > 0 and bgr.shape[1] != self.process_width:
            scale = self.process_width / bgr.shape[1]
            bgr = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        light = detect_light(hsv, self.hsv, self.min_area)
        arrow = detect_arrow(hsv, self.white_s_max, self.white_v_min, self.min_area,
                             self.arrow_margin)

        light_area = light.blob.area if light.blob else 0.0
        arrow_area = arrow.blob.area if arrow.blob else 0.0
        light_on = light.color != 'NONE' and light_area >= self.light_active
        arrow_on = arrow.direction in ('LEFT', 'RIGHT') and arrow_area >= self.arrow_active

        stable_light = self.light_deb.update(light.color if light_on else 'NONE')
        stable_arrow = self.arrow_deb.update(arrow.direction if arrow_on else 'NONE')

        out = String()
        out.data = json.dumps({
            'light': stable_light, 'light_area': int(light_area),
            'arrow': stable_arrow, 'arrow_area': int(arrow_area),
            'arrow_offset': round(arrow.offset, 3),
            'raw_light': light.color, 'raw_arrow': arrow.direction,
        })
        self.state_pub.publish(out)

        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            text = f'light={stable_light} arrow={stable_arrow}'
            dbg = draw_debug(bgr, light, arrow, light_on, arrow_on, text)
            self.debug_pub.publish(bgr_to_image(dbg, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
