# unit test state machine + simulasi sederhana

import math

from traffic_reactive.behavior_logic import (DRIVE, EMERGENCY, SLOW, STOP,
                                             TURN_LEFT, BehaviorConfig,
                                             Perception, TrafficStateMachine)

CFG = BehaviorConfig()
F = 210.0  # focal length piksel kamera 320 px, hfov 1.3 rad

# merah berhenti, tetap berhenti walau lampu tidak terlihat, hijau jalan
def test_red_stops_and_green_resumes():
    sm = TrafficStateMachine(CFG)
    pose = (0.0, 0.0, math.pi / 2)
    v, _ = sm.step(0.0, Perception(), pose, False)
    assert sm.state == DRIVE and v > 0
    v, _ = sm.step(0.1, Perception(light='RED'), pose, False)    # merah stop
    assert sm.state == STOP and v == 0
    v, _ = sm.step(0.2, Perception(light='NONE'), pose, False)   # tetap berhenti
    assert sm.state == STOP and v == 0
    v, _ = sm.step(0.3, Perception(light='GREEN'), pose, False)  # hijau jalan
    assert sm.state == DRIVE and v > 0

# kuning membuat robot pelan
def test_yellow_slows():
    sm = TrafficStateMachine(CFG)
    pose = (0.0, 0.0, 0.0)
    sm.step(0.0, Perception(), pose, False)
    v, _ = sm.step(0.1, Perception(light='YELLOW'), pose, False)
    assert sm.state == SLOW and v == CFG.slow_speed

# emergency menghentikan robot, lalu kembali ke state semula
def test_emergency_overrides_and_resumes():
    sm = TrafficStateMachine(CFG)
    pose = (0.0, 0.0, 0.0)
    sm.step(0.0, Perception(), pose, False)
    v, w = sm.step(0.1, Perception(), pose, True)
    assert sm.state == EMERGENCY and v == 0 and w == 0
    sm.step(0.2, Perception(), pose, False)
    assert sm.state == DRIVE

# simulator mini : posisi robot dihitung dengan rumus gerak sederhana
# dan lampu serta panah dianggap terlihat berdasarkan jarak.
def simulate(arrow_dir, red_until=25.0, dt=0.05, t_end=90.0):
    """Robot unicycle + persepsi geometris dari world (bukan render)."""
    sm = TrafficStateMachine(CFG)
    x, y, yaw = 0.0, -0.8, math.pi / 2
    lamp = (0.0, 3.925, 0.65)
    arrow_wall_y = 8.94
    log, t = [], 0.0
    while t < t_end:
        # lampu : area proyeksi panel 0.22 m jika masih di depan & dalam FOV vertikal
        light = 'NONE'
        dy = lamp[1] - y
        if abs(yaw - math.pi / 2) < 0.2 and dy > 0.91:
            area = (0.22 * F / dy) ** 2
            if area >= 350:
                cyc = t - red_until
                light = 'RED' if cyc < 0 else ['GREEN', 'YELLOW', 'RED'][
                    0 if cyc % 25 < 10 else (1 if cyc % 25 < 13 else 2)]
        arrow = 'NONE'
        da = arrow_wall_y - y
        if abs(yaw - math.pi / 2) < 0.3 and da > 0.2:
            if 0.051 * (F / da) ** 2 >= 1200:
                arrow = arrow_dir
        # safety: dinding ujung cabang di x = +-6
        emergency = abs(x) > 5.6 and abs(math.cos(yaw)) > 0.9
        v, w = sm.step(t, Perception(light, arrow), (x, y, yaw), emergency)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
        log.append((t, sm.state, x, y))
        t += dt
    return sm, log, (x, y, yaw)

# berhenti di lampu, belok kiri sekali, masuk cabang kiri
def test_full_scenario_left():
    sm, log, (x, y, yaw) = simulate('LEFT')
    states = [s for _, s, _, _ in log]
    assert STOP in states and TURN_LEFT in states
    stop_y = next(py for _, s, _, py in log if s == STOP)
    assert 1.4 < stop_y < 2.0                 # berhenti sebelum lampu (sekitar garis stop)
    assert sm.turns_done == 1
    assert x < -5.0 and 7.5 < y < 8.5         # sudah belok kiri dan masuk cabang kiri
    assert abs(yaw - math.pi) < 0.1 or abs(yaw + math.pi) < 0.1

# sama, tapi untuk kanan
def test_full_scenario_right():
    sm, _, (x, y, _) = simulate('RIGHT')
    assert sm.turns_done == 1
    assert x > 5.0 and 7.5 < y < 8.5
