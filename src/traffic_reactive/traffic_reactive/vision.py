"""Fungsi pengolahan citra murni (tanpa ROS) agar bisa di-unit-test.

Deteksi dibuat sederhana dan stabil:
  * Lampu  : threshold HSV merah/hijau/kuning, ambil kontur terbesar.
  * Panah  : threshold putih (saturasi rendah, value tinggi), lalu bandingkan
             pusat massa piksel putih terhadap pusat bounding box.
             Kepala panah lebih "berat", jadi massa condong ke arah panah.
"""
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

LIGHT_COLORS = ('RED', 'GREEN', 'YELLOW')

# Rentang HSV OpenCV (H: 0-180, S/V: 0-255). Satu rentang = 6 angka
# [h_lo, s_lo, v_lo, h_hi, s_hi, v_hi]. Merah butuh 2 rentang (hue melingkar).
DEFAULT_HSV: Dict[str, List[int]] = {
    'RED': [0, 120, 120, 10, 255, 255, 170, 120, 120, 180, 255, 255],
    'GREEN': [45, 120, 100, 85, 255, 255],
    'YELLOW': [20, 120, 120, 35, 255, 255],
}

_KERNEL = np.ones((3, 3), np.uint8)


@dataclass
class Blob:
    area: float
    bbox: Tuple[int, int, int, int]   # x, y, w, h
    contour: np.ndarray


@dataclass
class LightResult:
    color: str                 # RED / GREEN / YELLOW / NONE
    blob: Optional[Blob]


@dataclass
class ArrowResult:
    direction: str             # LEFT / RIGHT / UNKNOWN / NONE
    blob: Optional[Blob]
    offset: float              # -1 (kiri) .. +1 (kanan)


def mask_from_ranges(hsv: np.ndarray, flat_ranges: Sequence[int]) -> np.ndarray:
    """Gabungkan (OR) beberapa rentang HSV menjadi satu mask biner."""
    if len(flat_ranges) == 0 or len(flat_ranges) % 6 != 0:
        raise ValueError('Rentang HSV harus kelipatan 6 angka')
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for i in range(0, len(flat_ranges), 6):
        lo = np.array(flat_ranges[i:i + 3], np.uint8)
        hi = np.array(flat_ranges[i + 3:i + 6], np.uint8)
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lo, hi))
    return mask


def largest_blob(mask: np.ndarray, min_area: float) -> Optional[Blob]:
    """Kontur terbesar dengan luas >= min_area (setelah opening untuk buang noise)."""
    clean = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
    contours, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best: Optional[Blob] = None
    for c in contours:
        area = cv2.contourArea(c)
        if area >= min_area and (best is None or area > best.area):
            best = Blob(area, cv2.boundingRect(c), c)
    return best


def detect_light(hsv: np.ndarray, hsv_ranges: Dict[str, Sequence[int]],
                 min_area: float) -> LightResult:
    """Cari blob lampu terbesar di antara semua warna lampu."""
    best_color, best_blob = 'NONE', None
    for color in LIGHT_COLORS:
        blob = largest_blob(mask_from_ranges(hsv, hsv_ranges[color]), min_area)
        if blob is not None and (best_blob is None or blob.area > best_blob.area):
            best_color, best_blob = color, blob
    return LightResult(best_color, best_blob)


def detect_arrow(hsv: np.ndarray, white_s_max: int, white_v_min: int,
                 min_area: float, margin: float = 0.08,
                 min_aspect: float = 1.2) -> ArrowResult:
    """Deteksi panah putih dan arahnya lewat centroid vs pusat bounding box."""
    white = cv2.inRange(hsv, np.array([0, 0, white_v_min], np.uint8),
                        np.array([180, white_s_max, 255], np.uint8))
    blob = largest_blob(white, min_area)
    if blob is None:
        return ArrowResult('NONE', None, 0.0)

    x, y, w, h = blob.bbox
    if w < min_aspect * h:          # panah horizontal harus lebih lebar dari tinggi
        return ArrowResult('UNKNOWN', blob, 0.0)

    region = np.zeros_like(white)
    cv2.drawContours(region, [blob.contour], -1, 255, thickness=cv2.FILLED)
    region = cv2.bitwise_and(region, white)[y:y + h, x:x + w]
    m = cv2.moments(region, binaryImage=True)
    if m['m00'] == 0:
        return ArrowResult('UNKNOWN', blob, 0.0)

    cx = m['m10'] / m['m00']
    offset = (cx - w / 2.0) / (w / 2.0)
    if offset < -margin:
        direction = 'LEFT'
    elif offset > margin:
        direction = 'RIGHT'
    else:
        direction = 'UNKNOWN'
    return ArrowResult(direction, blob, float(offset))


def draw_debug(bgr: np.ndarray, light: LightResult, arrow: ArrowResult,
               light_active: bool, arrow_active: bool, text: str) -> np.ndarray:
    """Gambar bounding box + label untuk ditampilkan di rqt_image_view."""
    out = bgr.copy()
    colors = {'RED': (0, 0, 255), 'GREEN': (0, 255, 0), 'YELLOW': (0, 255, 255)}
    if light.blob is not None:
        x, y, w, h = light.blob.bbox
        thick = 2 if light_active else 1
        cv2.rectangle(out, (x, y), (x + w, y + h), colors.get(light.color, (255, 255, 255)), thick)
        cv2.putText(out, f'{light.color} {int(light.blob.area)}', (x, max(10, y - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
    if arrow.blob is not None:
        x, y, w, h = arrow.blob.bbox
        thick = 2 if arrow_active else 1
        cv2.rectangle(out, (x, y), (x + w, y + h), (255, 0, 255), thick)
        cv2.line(out, (x + w // 2, y), (x + w // 2, y + h), (255, 0, 255), 1)
        cv2.putText(out, f'{arrow.direction} {arrow.offset:+.2f}', (x, y + h + 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 0, 255), 1)
    cv2.rectangle(out, (0, 0), (out.shape[1], 14), (0, 0, 0), cv2.FILLED)
    cv2.putText(out, text, (3, 10), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 255, 255), 1)
    return out


class Debouncer:
    """State baru baru diterima setelah muncul N frame berturut-turut."""

    def __init__(self, frames: int, initial: str = 'NONE'):
        self.frames = max(1, int(frames))
        self.stable = initial
        self._candidate = initial
        self._count = 0

    def update(self, value: str) -> str:
        if value == self.stable:
            self._candidate, self._count = value, 0
            return self.stable
        if value == self._candidate:
            self._count += 1
        else:
            self._candidate, self._count = value, 1
        if self._count >= self.frames:
            self.stable, self._count = value, 0
        return self.stable
