# tools/docs_media — screenshot & video demo

Script yang dipakai untuk membuat `docs/*.png` dan `docs/demo.mp4`. Semua diambil dari run
nyata (headless, `gui:=false`) — robot jalan sendiri, tidak ada yang di-setting manual.
Jalankan ulang setelah mengubah world/model/parameter supaya dokumentasi tetap sesuai.

Butuh: Ubuntu 24.04 / WSL2 dengan ROS 2 Jazzy + `ros-jazzy-ros-gz` + colcon, dan `python3-opencv`.
Kedua script `.sh` menyalin `src/traffic_reactive` ke workspace `$WS` (default `~/fp_ws_jazzy`),
build, launch, lalu mematikan semua proses Gazebo di akhir.

| File | Fungsi |
|---|---|
| `shoot.sh [left\|right] [out_dir]` | 4 screenshot → `docs/` (default): `gazebo_world.png`, `gazebo_turn.png`, `debug_red.png`, `debug_arrow.png` |
| `capture.py` | dipanggil `shoot.sh`; spawn 2 kamera dokumentasi ke world (EntityFactory) dan simpan gambar saat state `STOP` / `APPROACH_TURN` / setelah belok |
| `record.sh [rec_dir]` | rekam frame skenario `left` lalu `right` → `rec_dir/{left,right}/` (default `~/fp_rec`) |
| `record.py` | dipanggil `record.sh`; 15 fps (sim time): kamera world + PiP `/traffic/debug_image` + HUD state/lampu/panah + caption |
| `encode.py <rec_dir> <out.mp4>` | gabung jadi MP4 H.264 720p: kartu judul, lampu merah dipercepat 4× (badge "4x"), kartu penutup |

```bash
# di WSL / Ubuntu, dari root repo
bash tools/docs_media/shoot.sh left
bash tools/docs_media/record.sh ~/fp_rec

# encode (di mana saja yang ada pip; WSL default tidak punya ffmpeg)
pip install opencv-python imageio-ffmpeg
python tools/docs_media/encode.py ~/fp_rec docs/demo.mp4
```

Catatan: `capture.py` bisa segfault saat keluar (teardown node gz-transport) — gambar sudah
tersimpan sebelum itu, aman diabaikan.
