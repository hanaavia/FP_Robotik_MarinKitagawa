# FP Robotik — Marin Kitagawa 

Robot diferensial (**marin_bot**) di Gazebo Harmonic yang **bereaksi terhadap lampu lalu lintas dan panah arah**:

> jalan maju → lihat lampu **merah**: berhenti → **hijau**: lanjut → lihat **panah** di persimpangan T: belok sesuai arah panah → lanjut, dan **rem darurat** otomatis jika ada halangan di depan (LiDAR).

Package: `traffic_reactive` (ament_python) · Target: **ROS 2 Jazzy + Gazebo Harmonic** (Ubuntu 24.04, juga jalan di WSL2)

---

## Checklist kontribusi minimum

| Syarat | Implementasi |
|---|---|
| Workspace ROS 2 + ≥1 package sendiri | Repo ini adalah workspace; package `src/traffic_reactive` |
| 1 launch file (bring-up satu perintah) | `ros2 launch traffic_reactive traffic_world.launch.py` |
| 1 node Python sendiri (≥30 baris logika) | `perception_node`, `behavior_node`, `safety_node`, `traffic_light_controller` |
| 1 world Gazebo kustom | `worlds/traffic_t_junction.world` (jalan + dinding + gantry lampu + persimpangan T) |
| README reproducible | Dokumen ini |

---

## 1. Dependensi

Ubuntu 24.04 + ROS 2 Jazzy sudah terpasang ([panduan resmi](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)). Lalu:

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-rqt-image-view \
                    python3-opencv python3-numpy python3-colcon-common-extensions python3-rosdep
```

`ros-jazzy-ros-gz` sudah membawa Gazebo Harmonic (`gz sim`), `ros_gz_bridge`, dan binding Python
`gz.transport13` yang dipakai `traffic_light_controller`. Tidak perlu memasang Gazebo terpisah.

## 2. Build

```bash
source /opt/ros/jazzy/setup.bash
git clone https://github.com/hanaavia/FP_Robotik_MarinKitagawa.git ~/fp_ws
cd ~/fp_ws
rosdep install --from-paths src --ignore-src -y   # sekali saja (opsional bila apt di atas sudah)
colcon build --symlink-install
source install/setup.bash
```

## 3. Jalankan (satu perintah)

```bash
ros2 launch traffic_reactive traffic_world.launch.py
```

Argumen launch:

| Argumen | Default | Keterangan |
|---|---|---|
| `arrow` | `left` | Arah panah di persimpangan T (`left` / `right`) |
| `debug_view` | `false` | `true` → buka `rqt_image_view` berisi hasil deteksi |
| `use_safety` | `true` | Jalankan `safety_node` (rem darurat LiDAR) |
| `gui` | `true` | `false` → Gazebo headless (lebih ringan) |

Contoh: `ros2 launch traffic_reactive traffic_world.launch.py arrow:=right debug_view:=true`

### Skenario yang terjadi
1. Robot start di `y = -0.8`, maju ke utara.
2. Lampu mulai **MERAH** selama 25 detik → robot berhenti ±2.4 m sebelum gantry (bagian depan robot tepat sebelum garis stop).
3. Lampu **HIJAU** → robot jalan. Siklus selanjutnya: hijau 10 s → kuning 3 s (robot pelan) → merah 12 s.
4. ±1.5 m dari dinding persimpangan, robot membaca **panah** → maju 0.45 m → belok 90° (pakai odometri) → jalan di cabang.
5. Di ujung cabang, `safety_node` mendeteksi dinding < 0.35 m → **EMERGENCY STOP**.

### Kontrol manual saat demo (terminal lain)
```bash
ros2 topic pub --once /traffic_light/set std_msgs/msg/String "{data: RED}"     # paksa merah
ros2 topic pub --once /traffic_light/set std_msgs/msg/String "{data: GREEN}"   # paksa hijau
ros2 topic pub --once /traffic_light/set std_msgs/msg/String "{data: AUTO}"    # kembali ke timer
ros2 topic echo /behavior/state     # state machine saat ini
ros2 topic echo /traffic/state      # hasil persepsi (JSON)
```

---

## 4. Arsitektur

```mermaid
flowchart LR
  subgraph Gazebo Harmonic
    SPAWN[(/world/traffic_t_junction/create<br>/world/traffic_t_junction/remove)]
  end
  subgraph ros_gz_bridge
    CAM[/camera/image_raw/]
    SCAN[/scan/]
    ODOM[/odom/]
    CMD[/cmd_vel/]
  end
  CAM --> P[perception_node]
  P -- /traffic/state --> B[behavior_node]
  P -- /traffic/debug_image --> V[rqt_image_view]
  ODOM --> B
  SCAN --> S[safety_node]
  S -- /safety/emergency --> B
  B --> CMD
  L[traffic_light_controller] -- gz-transport --> SPAWN
```

| Node | Tugas |
|---|---|
| `perception_node` | HSV threshold merah/hijau/kuning → kontur terbesar; aktif jika luasnya ≥ `light_active_area` (artinya sudah dekat). Panah: threshold putih → bandingkan centroid piksel dengan pusat bounding box (kepala panah lebih berat). Debounce N frame. Publish JSON `/traffic/state` + gambar debug. |
| `behavior_node` | State machine `DRIVE → STOP → APPROACH_TURN → TURN_LEFT/RIGHT → DRIVE` (+ `SLOW` saat kuning, `EMERGENCY` dari safety). Menjaga arah lurus (heading hold) dan belok tepat 90° pakai `/odom`. |
| `safety_node` | Jarak minimum sektor depan ±20° dari `/scan`; histeresis 0.35 m / 0.50 m. |
| `traffic_light_controller` | Timer pengganti warna lampu: spawn model lampu warna baru lalu hapus yang lama, langsung lewat service Gazebo `/world/<world>/create` & `/remove` (gz-transport, karena `ros_gz_bridge` tidak meneruskan service spawn). Juga spawn papan panah sesuai argumen `arrow`. |
| `gz_bridge` (`ros_gz_bridge`) | Meneruskan topik Gazebo ↔ ROS 2 dengan nama yang sama: `/clock`, `/cmd_vel`, `/odom`, `/tf`, `/scan`, `/camera/image_raw`, `/camera/camera_info` (`config/bridge.yaml`). |

Logika murni (tanpa ROS) dipisah ke `vision.py` dan `behavior_logic.py` supaya bisa di-unit-test.

### State machine
```mermaid
stateDiagram-v2
  [*] --> DRIVE
  DRIVE --> STOP: lampu MERAH dekat
  STOP --> DRIVE: lampu HIJAU
  DRIVE --> SLOW: KUNING
  SLOW --> DRIVE: bukan kuning
  DRIVE --> APPROACH_TURN: panah LEFT/RIGHT
  APPROACH_TURN --> TURN_LEFT: maju 0.45 m
  APPROACH_TURN --> TURN_RIGHT: maju 0.45 m
  TURN_LEFT --> DRIVE: yaw tercapai
  TURN_RIGHT --> DRIVE: yaw tercapai
  DRIVE --> EMERGENCY: halangan < 0.35 m
  EMERGENCY --> DRIVE: halangan > 0.50 m
```

### World kustom
`worlds/traffic_t_junction.world` — jalan lurus 2 m dengan dinding pembatas, gantry lampu lalu lintas di `y = 4`, garis stop, persimpangan T di `y = 7..9` dengan cabang kiri/kanan sepanjang 5 m. Pencahayaan dikunci (tanpa bayangan) dan warna lampu/panah dibuat **emissive** murni agar HSV stabil. World memuat plugin sistem Harmonic `Physics`, `UserCommands` (spawn/hapus lampu), `SceneBroadcaster`, dan `Sensors` (render ogre2). Robot `marin_bot` (model sendiri, `models/marin_bot/model.sdf`) memakai kamera 320×240 @15 Hz supaya ringan.

---

## 5. Struktur repo
```
FP_Robotik_MarinKitagawa/
├── README.md
├── docs/                         # screenshot & aset presentasi
├── tools/docs_media/             # script pembuat screenshot & video demo
└── src/traffic_reactive/
    ├── config/params.yaml        # semua tuning (HSV, ambang, kecepatan, durasi lampu)
    ├── config/bridge.yaml        # topik Gazebo <-> ROS 2 (ros_gz_bridge)
    ├── launch/traffic_world.launch.py
    ├── models/marin_bot/model.sdf
    ├── worlds/traffic_t_junction.world
    ├── traffic_reactive/
    │   ├── perception_node.py
    │   ├── behavior_node.py
    │   ├── safety_node.py
    │   ├── traffic_light_controller.py
    │   ├── vision.py             # fungsi deteksi (bisa di-test tanpa ROS)
    │   ├── behavior_logic.py     # state machine (bisa di-test tanpa ROS)
    │   └── scene_models.py       # generator SDF lampu & panah
    └── test/                     # pytest
```

## 6. Test
```bash
cd ~/fp_ws && colcon test --packages-select traffic_reactive && colcon test-result --verbose
# atau langsung:
cd src/traffic_reactive && python3 -m pytest -q test/
```
Test mencakup deteksi warna lampu, arah panah (dirender dari SDF yang sama dengan yang di-spawn), debounce, state machine, dan simulasi kinematik skenario penuh kiri & kanan.

## 7. Fitur inovasi
- Parameter HSV, ambang luas, kecepatan, durasi lampu di **YAML** (`config/params.yaml`).
- **Debug image** hasil deteksi lewat `rqt_image_view` (`debug_view:=true`).
- Lampu **kuning** → robot melambat; lampu bisa **dipaksa manual** saat demo (`/traffic_light/set`).
- Arah panah dipilih saat launch (`arrow:=left|right`) — membuktikan deteksi benar-benar membaca panah.
- **Rem darurat** LiDAR dengan histeresis.
- Unit test tanpa ROS untuk logika inti.

## 8. Troubleshooting
| Masalah | Solusi |
|---|---|
| Gazebo lambat / FPS kamera rendah | `gui:=false`, atau naikkan `process_every_n` di YAML |
| Gazebo crash di VM | `export LIBGL_ALWAYS_SOFTWARE=1` sebelum launch (lebih lambat) |
| Gazebo masih jalan dari sesi lama | `pkill -f "gz sim"; pkill -f parameter_bridge` |
| WSL2 | Butuh WSLg (Windows 11). Kamera & LiDAR memakai GPU lewat `/dev/dxg`; `gui:=false` tetap merender sensor (`--headless-rendering`) |
| Robot tidak bergerak / kamera kosong | `ros2 topic hz /camera/image_raw` dan `/clock`; kalau kosong, `ros_gz_bridge` atau plugin `Sensors` belum jalan (cek log `gz_bridge`) |
| Robot tidak berhenti di lampu merah | Cek `/traffic/debug_image`; turunkan `light_active_area` |
| Robot belok terlalu cepat/lambat | Ubah `arrow_active_area` / `approach_distance` |
| Error tipe parameter saat start | Nilai double di YAML wajib pakai titik desimal (`6.0`, bukan `6`) |

## 9. Screenshot & video demo
**Video demo (2:51):** [`docs/demo.mp4`](docs/demo.mp4) — run nyata kedua skenario (`arrow:=left` lalu `arrow:=right`): kamera world + kamera robot (`/traffic/debug_image`) + state machine. Waktu tunggu di lampu merah dipercepat 4× (ada penanda "4x"); sisanya real-time (sim time).

Diambil dari run nyata (`arrow:=left`, Gazebo Harmonic); bisa dibuat ulang dengan script di [`tools/docs_media/`](tools/docs_media/README.md). Gambar debug adalah `/traffic/debug_image` (320×240, diperbesar 2×).

| | |
|---|---|
| ![World: robot berhenti di garis stop saat lampu merah](docs/gazebo_world.png) | ![Robot sudah belok kiri sesuai panah](docs/gazebo_turn.png) |
| `docs/gazebo_world.png` — world; robot berhenti tepat sebelum garis stop karena lampu **merah** | `docs/gazebo_turn.png` — setelah membaca panah, robot belok kiri dan masuk cabang kiri |
| ![Debug: lampu merah terdeteksi](docs/debug_red.png) | ![Debug: panah kiri terdeteksi](docs/debug_arrow.png) |
| `docs/debug_red.png` — kamera robot: lampu **RED** terdeteksi (luas blob 440 ≥ `light_active_area`) → state `STOP` | `docs/debug_arrow.png` — panah **LEFT** terdeteksi (centroid condong ke kiri, offset −0.18) → state `APPROACH_TURN` |

## 10. Pembagian kerja (6 anggota)
| Anggota | Bagian |
|---|---|
| Anggota 1 | Kerangka package (`package.xml`, `setup.py`, `setup.cfg`) + `launch/traffic_world.launch.py` |
| Anggota 2 | World Gazebo `worlds/traffic_t_junction.world` |
| Anggota 3 | Robot `models/marin_bot/model.sdf` + `traffic_light_controller.py` + `scene_models.py` |
| Anggota 4 | `vision.py` + `perception_node.py` + `test/test_vision.py` (tuning HSV) |
| Anggota 5 | `behavior_logic.py` + `behavior_node.py` + `safety_node.py` + `test/test_behavior.py` |
| Anggota 6 | `config/params.yaml`, README, screenshot `docs/`, video demo (≤3 menit), slide (≤10 slide) |
- Pastikan `colcon build` sukses sebelum push.
- Jangan pernah `git push --force`. Kalau konflik, hubungi pemilik file.
- Folder `build/`, `install/`, `log/` tidak di-commit (sudah ada di `.gitignore`).
