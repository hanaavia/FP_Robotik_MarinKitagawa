"""Generator SDF untuk model yang di-spawn saat runtime (lampu & papan panah)."""

LAMP_RGB = {
    'RED': (1.0, 0.0, 0.0),
    'GREEN': (0.0, 1.0, 0.0),
    'YELLOW': (1.0, 1.0, 0.0),
}


def _material(r, g, b, emissive=True):
    e = f'{r} {g} {b} 1' if emissive else '0 0 0 1'
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0 0 0 1</specular><emissive>{e}</emissive></material>')


def lamp_sdf(name: str, color: str) -> str:
    """Panel lampu 0.22 x 0.22 m, menghadap -Y (ke arah robot yang datang dari selatan)."""
    r, g, b = LAMP_RGB[color]
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="lamp">
      <visual name="lamp_visual">
        <geometry><box><size>0.22 0.02 0.22</size></box></geometry>
        {_material(r, g, b)}
      </visual>
    </link>
  </model>
</sdf>"""


def arrow_sdf(name: str, direction: str) -> str:
    """Papan hitam + panah putih (emissive) menghadap -Y.

    Kepala panah dibuat dari 5 kolom bertingkat (segitiga) + batang.
    Di gambar kamera, sumbu -X model = sisi kiri gambar.
    """
    sign = 1.0 if direction.upper() == 'LEFT' else -1.0    # LEFT: kepala di sisi -X
    pieces = []
    col_w = 0.04
    heights = [0.06, 0.12, 0.18, 0.24, 0.30]        # ujung -> pangkal kepala
    start = -0.225                                   # lebar total panah 0.45 m
    for i, h in enumerate(heights):
        cx = sign * (start + col_w * (i + 0.5))
        pieces.append((cx, col_w, h))
    shaft_len = 0.25
    pieces.append((sign * (start + 0.20 + shaft_len / 2.0), shaft_len, 0.06))

    visuals = []
    for i, (cx, w, h) in enumerate(pieces):
        visuals.append(f"""
      <visual name="arrow_{i}">
        <pose>{cx:.4f} -0.016 0 0 0 0</pose>
        <geometry><box><size>{w:.4f} 0.01 {h:.4f}</size></box></geometry>
        {_material(1, 1, 1)}
      </visual>""")

    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="sign">
      <visual name="board">
        <geometry><box><size>0.70 0.02 0.45</size></box></geometry>
        {_material(0.02, 0.02, 0.02, emissive=False)}
      </visual>{''.join(visuals)}
    </link>
  </model>
</sdf>"""
