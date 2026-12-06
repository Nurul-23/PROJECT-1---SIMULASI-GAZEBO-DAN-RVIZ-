# nurulnadia_uts — UTS: deteksi kamera + path planning + monitor + KAMERA 2 foto kotak

Mengikuti peta soal, satu lapangan:
- **Lapangan** segi-delapan 36 x 24 m (`CHAMFER = 4` di `course.py`), pusat (0, 0). Tata letak peta (30 x 30) diskalakan ke lapangan ini lewat fungsi `_m()`.
- **Rute berlawanan arah jarum jam**: gubuk start di kanan-bawah (robot keluar menghadap atas), naik lewat sisi kanan yang berkelok, ke kiri di sisi atas, turun di sisi kiri, pulang lewat bawah dan berhenti di depan 3 bola biru di sisi kiri gubuk.
- **Bola**: 10 pasang hijau (luar loop) + merah (dalam loop), jarak 2 m antar pasangan: kanan 3, atas 4, kiri 3. Plus 3 bola biru di gubuk.
- **Kotak** biru (dalam loop) dan hijau (luar loop) di pojok kiri-bawah; rute lewat di sela-selanya.
- **Robot** sederhana: **badan kotak pink + 4 roda hitam** (`urdf/sedan_bot.urdf`; nama file/model tetap `sedan_bot`). Penggerak, kamera, LiDAR, IMU sama seperti sebelumnya.
- **Warna**: lantai lapangan putih dengan **grid garis hitam** tiap 2 m (`GRID_STEP` di `course.py`; di RViz dan Gazebo), lintasan coklat pasir (`clay`) selebar 4.0 m (`ROAD_W`, mencakup semua bola, kotak, dan badan robot) dengan marka kuning putus-putus (bukan abu/hitam, supaya tidak mirip line-following).
- **Deteksi hijau**: pita HSV bola hijau dilebarkan (H 46-63, S>=100); tetap dipakai walau lantai sekarang putih.

## Langkah (workspace: ~/nurulnadia_utsfixok)
    cd ~/nurulnadia_utsfixok
    colcon build --packages-select nurulnadia_uts --symlink-install && source install/setup.bash
    python3 src/nurulnadia_uts/test/test_all.py          # tes tanpa ROS, harus semua OK
    # terminal 1
    ros2 launch nurulnadia_uts sim.launch.py
    # terminal 2
    source ~/nurulnadia_utsfixok/install/setup.bash
    ros2 run nurulnadia_uts monitor --ros-args -p use_sim_time:=true

Jangan jalankan dua paket simulasi bersamaan (sama-sama membuka Gazebo).

## Mengubah lapangan lagi
Semua data ada di `nurulnadia_uts/course.py`. Setelah mengubahnya, bangun ulang dunia Gazebo:
    python3 src/nurulnadia_uts/nurulnadia_uts/gen_world.py src/nurulnadia_uts/worlds/arena.sdf
    cd ~/nurulnadia_utsfixok && colcon build --packages-select nurulnadia_uts --symlink-install
- ukuran / bentuk: `ARENA_W`, `ARENA_H`, `CHAMFER` (0 = persegi panjang biasa)
- rute: `ROUTE`; bola: `RIGHT_C`, `TOP_C`, `LEFT_C` (titik tengah tiap pasang, lalu `PAIRS` dihitung otomatis) (hijau di luar loop, merah di dalam; jarak 2.0 m dari tengah rute)
- warna: `FLOOR_COLOR`, `ROAD_COLOR`, `LANE_COLOR`, `WALL_COLOR`, `ROOF_COLOR`, `OUTSIDE_COLOR` (daftar warna di `COLORS` pada `gen_world.py` dan `COL` pada `arena_markers.py`;
  pilih warna kusam/pucat supaya tidak dikira bola merah/hijau/biru oleh detektor)
- posisi gubuk start: `HUT_U`, `HUT_V`

## Opsi launch
    drive:=planner|route|none   planner = deteksi + A* (default) | route = pengikut spline lama | none = robot diam
    detect:=false          matikan detektor (kalau drive:=route)
    rviz:=false

## Monitor
    ros2 run nurulnadia_uts monitor --ros-args -p use_sim_time:=true
    ... -p plain:=true                 satu baris CSV per update
    ... -p csv_file:=log.csv           dashboard + simpan CSV
Tampil: x,y,z + roll/pitch/yaw sebenarnya, odometri roda + galat, IMU (gyro, akselerasi, orientasi),
tick encoder kiri/kanan (1320 tick/putaran, ubah `-p ticks_per_rev:=...`), perintah /cmd_vel.

## Cek cepat kalau ada yang aneh
    ros2 topic list | grep -E "imu|model|detect|plan|camera"
    ros2 topic echo /detect/status
    ros2 topic echo /detect/objects --once
    ros2 run nurulnadia_uts hsv_probe        # warna tidak terbaca? lihat klaster HSV, ubah config/detect.yaml
- Di RViz: panel "Kamera + deteksi", "Objek terdeteksi" (bola/kotak hasil deteksi), "Jalur A*" (kuning). Objek abu-abu dari
  `/arena_markers` adalah posisi sebenarnya; marker deteksi harus menimpanya (kalau meleset, cek hfov/box_height).
- `use_course_prior:=true` (di config/detect.yaml, bagian planner) membuat planner langsung tahu semua bola — hanya untuk pembanding.

## Dua kamera (baru di nurulnadia_uts)
| Kamera | Posisi | Topik | Dipakai oleh |
|---|---|---|---|
| Kamera 1 | hidung truk | `/camera/image_raw` | `detector` + `planner` (tidak diubah) |
| Kamera 2 | atap depan kabin (lebih tinggi), 800x600 | `/box_camera/image_raw` | `box_photographer` (khusus foto kotak) |

Hasil jepretan kotak langsung tampil di RViz, jadi tidak perlu membuka kamera / `rqt_image_view` terpisah:
- **Kamera 2 (kotak) live** : `/detect/box_camera_view` (siaran kamera 2, kotak biru/hijau diberi bingkai + jarak)
- **Foto kotak BIRU (terakhir)** : `/detect/box_photo_blue`
- **Foto kotak HIJAU (terakhir)** : `/detect/box_photo_green`
- Semua foto juga tersimpan: `~/nurulnadia_uts/box_photos/blue/` dan `.../green/` (`*_full.jpg` + `*_crop.jpg`)

## Fitur foto kotak biru / hijau
Begitu **kamera 2** mendeteksi **kotak biru** atau **kotak hijau**, ia langsung memotretnya secara real time
(default satu foto tiap 0.5 detik selama kotak masih terlihat; kotak hilang > 1 detik = sesi selesai, muncul lagi = sesi baru).
Node: `box_photographer` (ikut jalan otomatis di `sim.launch.py`; matikan dengan `photo:=false`).
Detektor, planner, dan rute TIDAK diubah sama sekali.
- Topik lain: `/detect/box_photo` (foto terakhir warna apa pun) dan `/detect/box_status` (event start/shoot/stop, JSON)
- Parameter: bagian `box_photographer` di `config/detect.yaml` (`image_topic`, `info_topic`, `save_dir`, `photo_period`, `max_photos`, dst.)
- Tes tanpa ROS: `python3 src/nurulnadia_uts/test/test_photo.py`
- Posisi / resolusi kamera 2 diubah di `urdf/sedan_bot.urdf` (`box_camera_joint`, sensor `box_camera`). Kalau FOV diubah, samakan `hfov_deg` di config.
