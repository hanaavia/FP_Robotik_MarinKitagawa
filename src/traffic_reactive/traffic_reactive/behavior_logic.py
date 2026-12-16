# alurnya : DRIVE -> (lampu merah) STOP -> (hijau) DRIVE -> (lihat panah)
# APPROACH_TURN -> TURN_LEFT / TURN_RIGHT -> DRIVE
# sedikit tambahan : slow saat kuning, emergency saat safety_node melaporkan ada halangan

import math
from dataclasses import dataclass
from typing import Optional, Tuple

WAIT_CAMERA = 'WAIT_CAMERA'         # menunggu data kamera dan odometri
DRIVE = 'DRIVE'                     # jalan normal
SLOW = 'SLOW'                       # lampu kuning, pelan
STOP = 'STOP'                       # lampu merah, stop
APPROACH_TURN = 'APPROACH_TURN'     # melihat panah, maju sedikit dulu, indikasi belok
TURN_LEFT = 'TURN_LEFT'             # belok, berputar di tempat 90 derajat
TURN_RIGHT = 'TURN_RIGHT'           # ada halangan
EMERGENCY = 'EMERGENCY'

Pose2D = Tuple[float, float, float]   # x, y, yaw

# menjaga sudut di rentang (-180) - 180, contoh : selisih 350 dibaca (-10), jadi robot tidak berputar jauh
def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))

# membatasi nilai agar tidak melewati batas bawah dan atas
def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))

@dataclass
class BehaviorConfig:                      # set-up awal
    drive_speed: float = 0.22              # kecepatan biasa
    slow_speed: float = 0.10               # kecepatan pelan
    turn_speed: float = 0.6                # kecepatan berputar
    turn_min_speed: float = 0.12
    turn_kp: float = 2.0
    turn_tolerance: float = 0.03
    heading_kp: float = 1.5
    max_heading_correction: float = 0.4
    approach_distance: float = 0.45
    arrow_cooldown: float = 6.0


@dataclass
class Perception:           # apa yang dilihat oleh robot = light dan arrow
    light: str = 'NONE'     # RED / GREEN / YELLOW / NONE
    arrow: str = 'NONE'     # LEFT / RIGHT / UNKNOWN / NONE


class TrafficStateMachine:
    # menyiapkan ingatan robot, misalnya : state sekarang, arah lurus, 
    def __init__(self, cfg: BehaviorConfig):
        self.cfg = cfg
        self.state = WAIT_CAMERA
        self._resume_state = DRIVE
        self.heading_ref: Optional[float] = None                        # arah lurus
        self.turn_target: Optional[float] = None                        # target belok
        self._approach_start: Optional[Tuple[float, float]] = None
        self._pending_turn: Optional[str] = None
        self._arrow_block_until = -math.inf
        self.turns_done = 0

    # helpers
    def _hold_heading(self, yaw: float) -> float:
        if self.heading_ref is None:
            self.heading_ref = yaw                                      # menjaga robot tetap lurus
        err = wrap_angle(self.heading_ref - yaw)
        m = self.cfg.max_heading_correction
        return clamp(self.cfg.heading_kp * err, -m, m)

    def _drive(self, speed: float, yaw: float) -> Tuple[float, float]:  # mengembalikan kecepatan maju plus koreksi arah
        return speed, self._hold_heading(yaw)

    # step
    # fungsi paling penting. Dipanggil 20 kali per detik
    # hasilnya (v, w) : kecepatan maju dan kecepatan putar
    def step(self, now: float, perc: Optional[Perception], pose: Optional[Pose2D],
             emergency: bool) -> Tuple[float, float]:
        """Hitung (v linear, w angular) untuk satu siklus kontrol."""
        if perc is None or pose is None:            # data kamera atau odometri belum ada → diam
            self.state = WAIT_CAMERA
            return 0.0, 0.0
        x, y, yaw = pose

        if self.state == WAIT_CAMERA:               # data pertama masuk,
            self.state = DRIVE                      # → state jadi DRIVE
            self.heading_ref = yaw                  # arah awal disimpan

        # rem darurat, sehingga punya prioritas tertinggi
        # emergency dicek duluan, apakah ada halangan?
        if emergency:
            if self.state != EMERGENCY:
                self._resume_state = self.state     # state lama disimpan di _resume_state
                self.state = EMERGENCY
            return 0.0, 0.0
        if self.state == EMERGENCY:
            self.state = self._resume_state

        if self.state in (DRIVE, SLOW):             # cek saat DRIVE/SLOW : merah → STOP
            if perc.light == 'RED':                 # jika merah = STOP
                self.state = STOP
                return 0.0, 0.0
            
            # cek arah panah
            if perc.arrow in ('LEFT', 'RIGHT') and now >= self._arrow_block_until:
                self._pending_turn = perc.arrow
                self._approach_start = (x, y)
                self.state = APPROACH_TURN      # jika ada, persiapan belok
            else:
                self.state = SLOW if perc.light == 'YELLOW' else DRIVE                          # jika kuning = SLOW
                speed = self.cfg.slow_speed if self.state == SLOW else self.cfg.drive_speed
                return self._drive(speed, yaw)

        if self.state == STOP:                                  # jika stop
            if perc.light == 'GREEN':                           # tunggu hingga hijau
                self.state = DRIVE
                return self._drive(self.cfg.drive_speed, yaw)   # jalan
            return 0.0, 0.0

        if self.state == APPROACH_TURN:                                         # jika ada panah
            sx, sy = self._approach_start
            if math.hypot(x - sx, y - sy) < self.cfg.approach_distance:         # maju pelan sampai 0.45 m
                return self._drive(self.cfg.slow_speed, yaw)                    
            sign = 1.0 if self._pending_turn == 'LEFT' else -1.0                # 1.0 jika kiri, (-1.0) jika kanan
            base = self.heading_ref if self.heading_ref is not None else yaw
            self.turn_target = wrap_angle(base + sign * math.pi / 2.0)          
            self.state = TURN_LEFT if sign > 0 else TURN_RIGHT

        if self.state in (TURN_LEFT, TURN_RIGHT):                               # jika fix belok
            err = wrap_angle(self.turn_target - yaw)
            if abs(err) < self.cfg.turn_tolerance:                              # target belok = arah awal ±90
                self.heading_ref = self.turn_target
                self.state = DRIVE                                              # jalan
                self.turns_done += 1
                self._arrow_block_until = now + self.cfg.arrow_cooldown         # (6 detik) membuat panah yang sama tidak memicu belok dua kali
                return 0.0, 0.0

            # kecepatan putar sebanding dengan sisa sudut (turn_kp * err), maksimal 0.6 dan minimal 0.12 rad/s
            w = clamp(self.cfg.turn_kp * err, -self.cfg.turn_speed, self.cfg.turn_speed)
            if abs(w) < self.cfg.turn_min_speed:                                # kalau sisa error < 0.03 rad
                w = math.copysign(self.cfg.turn_min_speed, err)                 # belok selesai dan kembali
            return 0.0, w

        return 0.0, 0.0
