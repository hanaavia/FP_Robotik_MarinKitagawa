# unit test deteksi (tanpa ROS / Gazebo) : jalankan `python3 -m pytest test/

import xml.etree.ElementTree as ET

import cv2
import numpy as np
import pytest

from traffic_reactive.scene_models import arrow_sdf, lamp_sdf
from traffic_reactive.vision import (DEFAULT_HSV, Debouncer, detect_arrow,
                                     detect_light)

W, H = 320, 240

# membuat latar polos (langit dan jalan)
def blank(bg=(90, 60, 40)):
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = bg            # langit biru gelap (BGR)
    img[150:] = (60, 60, 60)  # jalan abu-abu
    return img

# mengubah warna BGR ke HSV, supaya warna lebih mudah dipisahkan
def hsv(img):
    return cv2.cvtColor(img, cv2.COLOR_BGR2HSV)


@pytest.mark.parametrize('color,bgr', [('RED', (0, 0, 255)),
                                       ('GREEN', (0, 255, 0)),
                                       ('YELLOW', (0, 255, 255))])
def test_detect_light_colors(color, bgr):                           # kotak merah, hijau, kuning dikenali dengan benar
    img = blank()
    cv2.rectangle(img, (150, 40), (172, 62), bgr, cv2.FILLED)
    res = detect_light(hsv(img), DEFAULT_HSV, 40)
    assert res.color == color
    assert res.blob.area > 350

# latar kosong tidak dianggap lampu
def test_no_light_on_plain_scene():
    res = detect_light(hsv(blank()), DEFAULT_HSV, 40)
    assert res.color == 'NONE'

# dinding abu-abu bukan lampu (walau namanya menyebut pink, yang digambar hanya abu-abu)
def test_pink_robot_or_grey_wall_is_not_light():
    img = blank()
    cv2.rectangle(img, (0, 120), (319, 160), (107, 107, 102), cv2.FILLED)  # dinding abu
    res = detect_light(hsv(img), DEFAULT_HSV, 40)
    assert res.color == 'NONE'

# menggambar papan panah dari model yang sama dengan yang muncul di Gazebo
def render_arrow_front(direction, px_per_m=300):
    """Render papan panah dari SDF hasil generator (tampak depan, seperti kamera).

    Kamera menghadap +Y, jadi sumbu -X model muncul di KIRI gambar.
    """
    root = ET.fromstring(arrow_sdf('a', direction))
    img = blank()
    cx0, cy0 = W // 2, 90
    for vis in root.iter('visual'):
        size = [float(v) for v in vis.find('geometry/box/size').text.split()]
        pose_el = vis.find('pose')
        pose = [float(v) for v in pose_el.text.split()] if pose_el is not None else [0] * 6
        r, g, b = [float(v) for v in vis.find('material/emissive').text.split()[:3]]
        color = (int(b * 255) or 5, int(g * 255) or 5, int(r * 255) or 5)
        x0 = int(cx0 + (pose[0] - size[0] / 2) * px_per_m)
        x1 = int(cx0 + (pose[0] + size[0] / 2) * px_per_m)
        y0 = int(cy0 - (pose[2] + size[2] / 2) * px_per_m)
        y1 = int(cy0 - (pose[2] - size[2] / 2) * px_per_m)
        cv2.rectangle(img, (x0, y0), (x1 - 1, y1 - 1), color, cv2.FILLED)
    return img


@pytest.mark.parametrize('direction', ['LEFT', 'RIGHT'])
def test_arrow_from_generated_sdf(direction):               # panah kiri / kanan terbaca, termasuk saat kecil (jauh)
    img = render_arrow_front(direction.lower())
    res = detect_arrow(hsv(img), 40, 220, 40)
    assert res.direction == direction
    assert abs(res.offset) > 0.1


@pytest.mark.parametrize('direction', ['LEFT', 'RIGHT'])
def test_arrow_small_far_away(direction):
    img = render_arrow_front(direction.lower(), px_per_m=110)
    res = detect_arrow(hsv(img), 40, 220, 40)
    assert res.direction == direction

# kotak putih bukan panah
def test_square_white_is_not_arrow():
    img = blank()
    cv2.rectangle(img, (140, 50), (180, 90), (255, 255, 255), cv2.FILLED)
    res = detect_arrow(hsv(img), 40, 220, 40)
    assert res.direction == 'UNKNOWN'

# file model lampu formatnya benar
def test_lamp_sdf_is_valid_xml():
    for c in ('RED', 'GREEN', 'YELLOW'):
        ET.fromstring(lamp_sdf('lamp', c))

# asil baru diterima setelah 3 frame berturut-turut, supaya satu frame salah tidak mengubah keputusan
def test_debouncer():
    d = Debouncer(3)
    assert d.update('RED') == 'NONE'
    assert d.update('RED') == 'NONE'
    assert d.update('RED') == 'RED'
    assert d.update('NONE') == 'RED'      # 1 frame hilang tidak langsung ganti
    assert d.update('RED') == 'RED'
