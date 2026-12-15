# alurnya : DRIVE -> (lampu merah) STOP -> (hijau) DRIVE -> (lihat panah)
# APPROACH_TURN -> TURN_LEFT / TURN_RIGHT -> DRIVE
# sedikit tambahan : slow saat kuning, emergency saat safety_node melaporkan ada halangan

import math
from dataclasses import dataclass
from typing import Optional, Tuple

WAIT_CAMERA = 'WAIT_CAMERA'
DRIVE = 'DRIVE'
SLOW = 'SLOW'
STOP = 'STOP'
APPROACH_TURN = 'APPROACH_TURN'
TURN_LEFT = 'TURN_LEFT'
TURN_RIGHT = 'TURN_RIGHT'
EMERGENCY = 'EMERGENCY'

Pose2D = Tuple[float, float, float]   # x, y, yaw


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


@dataclass
class BehaviorConfig:
    drive_speed: float = 0.22
    slow_speed: float = 0.10
    turn_speed: float = 0.6
    turn_min_speed: float = 0.12
    turn_kp: float = 2.0
    turn_tolerance: float = 0.03
    heading_kp: float = 1.5
    max_heading_correction: float = 0.4
    approach_distance: float = 0.45
    arrow_cooldown: float = 6.0


@dataclass
class Perception:
    light: str = 'NONE'     # RED / GREEN / YELLOW / NONE
    arrow: str = 'NONE'     # LEFT / RIGHT / UNKNOWN / NONE


class TrafficStateMachine:
    def __init__(self, cfg: BehaviorConfig):
        self.cfg = cfg
        self.state = WAIT_CAMERA
        self._resume_state = DRIVE
        self.heading_ref: Optional[float] = None
        self.turn_target: Optional[float] = None
        self._approach_start: Optional[Tuple[float, float]] = None
        self._pending_turn: Optional[str] = None
        self._arrow_block_until = -math.inf
        self.turns_done = 0

    # helpers
    def _hold_heading(self, yaw: float) -> float:
        if self.heading_ref is None:
            self.heading_ref = yaw
        err = wrap_angle(self.heading_ref - yaw)
        m = self.cfg.max_heading_correction
        return clamp(self.cfg.heading_kp * err, -m, m)

    def _drive(self, speed: float, yaw: float) -> Tuple[float, float]:
        return speed, self._hold_heading(yaw)

    # step
    def step(self, now: float, perc: Optional[Perception], pose: Optional[Pose2D],
             emergency: bool) -> Tuple[float, float]:
        """Hitung (v linear, w angular) untuk satu siklus kontrol."""
        if perc is None or pose is None:
            self.state = WAIT_CAMERA
            return 0.0, 0.0
        x, y, yaw = pose

        if self.state == WAIT_CAMERA:
            self.state = DRIVE
            self.heading_ref = yaw

        # rem darurat, sehingga punya prioritas tertinggi
        if emergency:
            if self.state != EMERGENCY:
                self._resume_state = self.state
                self.state = EMERGENCY
            return 0.0, 0.0
        if self.state == EMERGENCY:
            self.state = self._resume_state

        if self.state in (DRIVE, SLOW):
            if perc.light == 'RED':
                self.state = STOP
                return 0.0, 0.0
            if perc.arrow in ('LEFT', 'RIGHT') and now >= self._arrow_block_until:
                self._pending_turn = perc.arrow
                self._approach_start = (x, y)
                self.state = APPROACH_TURN
            else:
                self.state = SLOW if perc.light == 'YELLOW' else DRIVE
                speed = self.cfg.slow_speed if self.state == SLOW else self.cfg.drive_speed
                return self._drive(speed, yaw)

        if self.state == STOP:
            if perc.light == 'GREEN':
                self.state = DRIVE
                return self._drive(self.cfg.drive_speed, yaw)
            return 0.0, 0.0

        if self.state == APPROACH_TURN:
            sx, sy = self._approach_start
            if math.hypot(x - sx, y - sy) < self.cfg.approach_distance:
                return self._drive(self.cfg.slow_speed, yaw)
            sign = 1.0 if self._pending_turn == 'LEFT' else -1.0
            base = self.heading_ref if self.heading_ref is not None else yaw
            self.turn_target = wrap_angle(base + sign * math.pi / 2.0)
            self.state = TURN_LEFT if sign > 0 else TURN_RIGHT

        if self.state in (TURN_LEFT, TURN_RIGHT):
            err = wrap_angle(self.turn_target - yaw)
            if abs(err) < self.cfg.turn_tolerance:
                self.heading_ref = self.turn_target
                self.state = DRIVE
                self.turns_done += 1
                self._arrow_block_until = now + self.cfg.arrow_cooldown
                return 0.0, 0.0
            w = clamp(self.cfg.turn_kp * err, -self.cfg.turn_speed, self.cfg.turn_speed)
            if abs(w) < self.cfg.turn_min_speed:
                w = math.copysign(self.cfg.turn_min_speed, err)
            return 0.0, w

        return 0.0, 0.0
