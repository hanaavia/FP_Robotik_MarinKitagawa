# FP Robotik — Marin Kitagawa 

Robot diferensial (**marin_bot**) di Gazebo yang **bereaksi terhadap lampu lalu lintas dan panah arah**:

> jalan maju → lihat lampu **merah**: berhenti → **hijau**: lanjut → lihat **panah** di persimpangan T: belok sesuai arah panah → lanjut, dan **rem darurat** otomatis jika ada halangan di depan (LiDAR).

Package: `traffic_reactive` (ament_python) · Target: **ROS 2 Humble + Gazebo Classic 11** (Ubuntu 22.04)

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
 
Ubuntu 22.04 + ROS 2 Humble sudah terpasang [panduan resmi](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Lalu:
 
```bash
sudo apt update
sudo apt install -y ros-humble-gazebo-ros-pkgs ros-humble-rqt-image-view \
                    python3-opencv python3-numpy python3-colcon-common-extensions python3-pytest
```
 
### Jika tidak memakai Ubuntu 22.04 (misalnya 24.04 atau 26.04)
 
Gazebo Classic 11 hanya tersedia untuk ROS 2 Humble di Ubuntu 22.04, sehingga package ini perlu dijalankan di lingkungan Ubuntu 22.04 + Humble. Cara termudah tanpa mengganti OS adalah memakai Distrobox:
 
```bash
sudo apt install -y podman distrobox
distrobox create -n humble -i ubuntu:22.04
distrobox enter humble
```
 
Di dalam container, pasang ROS 2 Humble sesuai [panduan resmi](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), lalu:
 
```bash
sudo apt install -y --no-install-recommends ros-humble-ros-base ros-humble-gazebo-ros-pkgs \
  ros-humble-rqt-image-view python3-opencv python3-colcon-common-extensions python3-pytest
sudo apt clean
```
 
Catatan:
- Siapkan ruang disk kosong minimal ±6 GB, karena Gazebo Classic menarik banyak dependensi.
- Perintah `distrobox` hanya bisa dijalankan dari host, bukan dari dalam container.
- Lakukan `colcon build` di dalam container. Folder `build/` dan `install/` hasil Humble tidak bisa dipakai dari host.

## 2. Build
 
```bash
source /opt/ros/humble/setup.bash
git clone https://github.com/hanaavia/FP_Robotik_MarinKitagawa.git ~/fp_ws
cd ~/fp_ws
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
2. Lampu mulai **MERAH** selama 25 detik → robot berhenti di depan garis stop, ±2.5 m sebelum gantry.
3. Lampu **HIJAU** → robot jalan. Siklus selanjutnya: hijau 10 s → kuning 3 s (robot pelan) → merah 12 s.
4. ±1.4 m dari dinding persimpangan, robot membaca **panah** → maju 0.45 m → belok 90° (pakai odometri) → jalan di cabang.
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
  subgraph Gazebo
    CAM[/camera/image_raw/]
    SCAN[/scan/]
    ODOM[/odom/]
    CMD[/cmd_vel/]
    SPAWN[(/spawn_entity<br>/delete_entity)]
  end
  CAM --> P[perception_node]
  P -- /traffic/state --> B[behavior_node]
  P -- /traffic/debug_image --> V[rqt_image_view]
  ODOM --> B
  SCAN --> S[safety_node]
  S -- /safety/emergency --> B
  B --> CMD
  L[traffic_light_controller] --> SPAWN
```

| Node | Tugas |
|---|---|
| `perception_node` | HSV threshold merah/hijau/kuning → kontur terbesar; aktif jika luasnya ≥ `light_active_area` (artinya sudah dekat). Panah: threshold putih → bandingkan centroid piksel dengan pusat bounding box (kepala panah lebih berat). Debounce N frame. Publish JSON `/traffic/state` + gambar debug. |
| `behavior_node` | State machine `DRIVE → STOP → APPROACH_TURN → TURN_LEFT/RIGHT → DRIVE` (+ `SLOW` saat kuning, `EMERGENCY` dari safety). Menjaga arah lurus (heading hold) dan belok tepat 90° pakai `/odom`. |
| `safety_node` | Jarak minimum sektor depan ±20° dari `/scan`; histeresis 0.35 m / 0.50 m. |
| `traffic_light_controller` | Timer pengganti warna lampu: spawn model lampu warna baru lalu hapus yang lama. Juga spawn papan panah sesuai argumen `arrow`. |

Logika murni (tanpa ROS) dipisah ke `vision.py` dan `behavior_logic.py` supaya bisa di-unit-test.

### State machine
```mermaid
stateDiagram-v2
  [*] --> DRIVE
  DRIVE --> STOP: lampu MERAH dekat
  SLOW --> STOP: lampu MERAH dekat
  STOP --> DRIVE: lampu HIJAU
  DRIVE --> SLOW: KUNING
  SLOW --> DRIVE: bukan kuning
  DRIVE --> APPROACH_TURN: panah LEFT/RIGHT
  SLOW --> APPROACH_TURN: panah LEFT/RIGHT
  APPROACH_TURN --> TURN_LEFT: maju 0.45 m
  APPROACH_TURN --> TURN_RIGHT: maju 0.45 m
  TURN_LEFT --> DRIVE: yaw tercapai
  TURN_RIGHT --> DRIVE: yaw tercapai
```
 
`EMERGENCY` (halangan < 0.35 m) bisa aktif dari state mana pun dan punya prioritas tertinggi. Setelah halangan > 0.50 m, robot kembali ke state sebelumnya.

### World kustom
`worlds/traffic_t_junction.world` — jalan lurus 2 m dengan dinding pembatas, gantry lampu lalu lintas di `y = 4`, garis stop, persimpangan T di `y = 7..9` dengan cabang kiri/kanan sepanjang 5 m. Pencahayaan dikunci (tanpa bayangan) dan warna lampu/panah dibuat **emissive** murni agar HSV stabil. Robot `marin_bot` (model sendiri, `models/marin_bot/model.sdf`) memakai kamera 320×240 @15 Hz supaya ringan.

---

## 5. Struktur repo
```
FP_Robotik_MarinKitagawa/
├── README.md
├── docs/                         # screenshot & aset presentasi
└── src/traffic_reactive/
    ├── config/params.yaml        # semua tuning (HSV, ambang, kecepatan, durasi lampu)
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

## 8. Screenshot

### World dan build
![World Gazebo](docs/gazebo_world.png)
![colcon build](docs/colcon_build.png)

### Lampu lalu lintas
| Merah | Hijau | Kuning |
|---|---|---|
| ![Merah](docs/debug_red.png) | ![Hijau](docs/debug_green.png) | ![Kuning](docs/debug_yellow.png) |

### Panah kiri (`arrow:=left`)
![Robot di persimpangan, panah kiri](docs/junction_left.png)
![Deteksi panah kiri](docs/debug_arrow.png)
![Panah kiri aktif](docs/arrow_left_active.png)
![Setelah belok kiri](docs/turn_left.png)
![Log panah kiri](docs/log_arrow_left.png)

### Panah kanan (`arrow:=right`)
![Deteksi mentah vs aktif](docs/arrow_right_raw_vs_active.png)
![Setelah belok kanan](docs/turn_right.png)
![Rem darurat](docs/emergency_stop.png)
![Log panah kanan](docs/log_arrow_right.png)

### Lampu kuning (paksa manual)
![Log lampu kuning](docs/log_yellow.png)

## 9. Pembagian kerja (6 anggota)
| Anggota | Bagian |
|---|---|
| Acquirel Kriswanto | Kerangka package (`package.xml`, `setup.py`, `setup.cfg`) + `launch/traffic_world.launch.py` |
| Nabila Shafa Rahayu | World Gazebo `worlds/traffic_t_junction.world`, screenshot `docs/`, video demo (≤3 menit) |
| Via Hana Nurma Putri | Robot `models/marin_bot/model.sdf` + `traffic_light_controller.py` + `scene_models.py` |
| Reza Afzaal Faizullah Taqy | `vision.py` + `perception_node.py` + `test/test_vision.py` (tuning HSV) |
| Afsal Murtaza | `behavior_logic.py` + `behavior_node.py` + `safety_node.py` + `test/test_behavior.py` |
| Adriel Mahira Dharma | `config/params.yaml`, README, screenshot `docs/`, slide (≤10 slide) |

