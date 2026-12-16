"""Assemble recorded frames into one H.264 MP4 demo (title cards, 4x on STOP waits)."""
import os
import sys

import cv2
import imageio_ffmpeg
import numpy as np

REC = sys.argv[1]
OUT = sys.argv[2]
FPS = 15
W, H = 1280, 720
FONT = cv2.FONT_HERSHEY_SIMPLEX
SPEEDUP = 4


def card(lines, seconds):
    img = np.full((H, W, 3), (32, 28, 28), np.uint8)
    y = H // 2 - (len(lines) - 1) * 35
    for i, (s, scale, color) in enumerate(lines):
        (tw, _), _ = cv2.getTextSize(s, FONT, scale, 2)
        cv2.putText(img, s, ((W - tw) // 2, y + i * 70), FONT, scale, color, 2, cv2.LINE_AA)
    return [img] * int(seconds * FPS)


def badge(img, s):
    cv2.rectangle(img, (W - 130, 70), (W - 20, 125), (0, 140, 255), cv2.FILLED)
    cv2.putText(img, s, (W - 112, 112), FONT, 1.2, (255, 255, 255), 3, cv2.LINE_AA)
    return img


def run_frames(name):
    d = os.path.join(REC, name)
    meta = [ln.split() for ln in open(os.path.join(d, 'frames.txt')) if ln.strip()]
    stop_n = 0
    for idx, state in meta:
        if state == 'STOP':
            stop_n += 1
            if stop_n > 15 and stop_n % SPEEDUP:      # 1 s real time, then 4x
                continue
        img = cv2.imread(os.path.join(d, f'f_{int(idx):05d}.jpg'))
        if state == 'STOP' and stop_n > 15:
            badge(img, f'{SPEEDUP}x')
        yield img


WHITE, GREY, ACC = (255, 255, 255), (190, 190, 190), (120, 200, 255)
segments = [
    card([('FP Robotik - Marin Kitagawa', 1.6, WHITE),
          ('marin_bot: robot reaktif lampu lalu lintas & panah arah', 0.9, GREY),
          ('ROS 2 Jazzy + Gazebo Harmonic', 0.9, ACC)], 3.5),
    card([('Skenario 1:  arrow:=left', 1.4, WHITE),
          ('ros2 launch traffic_reactive traffic_world.launch.py arrow:=left', 0.7, GREY)], 2.5),
    run_frames('left'),
    card([('Skenario 2:  arrow:=right', 1.4, WHITE),
          ('ros2 launch traffic_reactive traffic_world.launch.py arrow:=right', 0.7, GREY),
          ('World & kode sama - hanya papan panah yang berbeda', 0.8, ACC)], 3.0),
    run_frames('right'),
    card([('Merah: berhenti  |  Hijau: jalan  |  Panah: belok', 1.0, WHITE),
          ('Rem darurat LiDAR saat ada halangan < 0.35 m', 0.9, GREY),
          ('github.com/hanaavia/FP_Robotik_MarinKitagawa', 0.8, ACC)], 3.5),
]

writer = imageio_ffmpeg.write_frames(
    OUT, (W, H), fps=FPS, codec='libx264', pix_fmt_in='rgb24', pix_fmt_out='yuv420p',
    quality=None, bitrate=None, output_params=['-crf', '22', '-preset', 'slow', '-movflags', '+faststart'],
    macro_block_size=16)
writer.send(None)
n = 0
for seg in segments:
    for img in seg:
        writer.send(np.ascontiguousarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)))
        n += 1
writer.close()
print(f'frames={n} duration={n / FPS:.1f}s size={os.path.getsize(OUT) / 1e6:.1f} MB')
