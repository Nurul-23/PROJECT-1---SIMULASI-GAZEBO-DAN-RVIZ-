# Project 1: Simulasi Robot dengan Deteksi Kamera dan Path Planning A*

> **Laporan lengkap:** [Buka laporan praktikum (PDF)](laporan.pdf)

Simulasi robot beroda diferensial di **Gazebo Sim** dan **RViz** (ROS 2 Jazzy). Robot berjalan otomatis mengelilingi arena segi-delapan 36 x 24 m, mendeteksi bola dan kotak berwarna lewat kamera, mencari jalur aman dengan algoritma **A\***, lalu memotret kotak biru dan hijau secara otomatis.

**Penulis:** Nurul Nadia (GitHub: [Nurul-23](https://github.com/Nurul-23))
**Paket ROS 2:** `nurulnadia_uts`

---

## Fitur

- **Deteksi objek:** bola merah, hijau, biru dan kotak biru, hijau dikenali dari warna (HSV) dan bentuk memakai OpenCV. Posisinya di peta diperkirakan dari tinggi bounding box.
- **Path planning:** objek yang terdeteksi menjadi rintangan pada grid. A\* memilih jalur dengan biaya yang naik di dekat rintangan, sehingga jalur lewat di tengah sela-sela bola.
- **Kendali gerak:** jalur diikuti dengan pure pursuit melalui topik `/cmd_vel`.
- **Foto kotak otomatis:** kamera kedua memotret kotak biru dan hijau saat terlihat (satu foto tiap 0,5 detik).
- **Monitor sensor:** posisi sebenarnya, odometri roda beserta galatnya, IMU, dan encoder, tampil di terminal dan bisa disimpan ke CSV.
- **Visualisasi RViz:** jalur A\* berpanah, jejak odometri berpanah, peta biaya rintangan, citra kamera dengan hasil deteksi, dan foto kotak terakhir.

## Teknologi

| Komponen | Keterangan |
|---|---|
| Middleware | ROS 2 Jazzy |
| Simulator | Gazebo Sim (`ros_gz_sim`, `ros_gz_bridge`) |
| Visualisasi | RViz2 |
| Bahasa dan pustaka | Python 3, OpenCV, NumPy |
| Build tool | colcon |

## Arena dan Robot

- **Arena:** segi-delapan 36 x 24 m (sudut dipotong 4 m), lantai putih bergaris grid tiap 2 m, lintasan coklat pasir selebar 4 m dengan marka kuning putus-putus.
- **Objek:** 10 pasang bola (hijau di luar loop, merah di dalam loop), 3 bola biru di dekat gubuk, serta satu kotak biru dan satu kotak hijau di pojok kiri-bawah.
- **Gubuk start:** berdinding tiga sisi dengan atap datar, robot keluar menghadap ke atas.
- **Robot:** badan kotak pink dengan 4 roda, penggerak diferensial (jarak roda 0,5 m, jari-jari roda 0,1 m).

| Sensor | Spesifikasi |
|---|---|
| LiDAR | 360 sampel, jangkauan 0,15 sampai 12 m, 10 Hz |
| Kamera 1 (hidung) | 640 x 480, 15 Hz, untuk deteksi dan navigasi |
| Kamera 2 (atap depan) | 800 x 600, 10 Hz, khusus foto kotak |
| IMU | 100 Hz |

## Cara Kerja Singkat

```
Kamera 1 -> detector -> /detect/objects -> planner (grid + A*) -> pure pursuit -> /cmd_vel -> robot
Kamera 2 -> box_photographer -> foto kotak biru dan hijau
/odom, IMU, encoder -> monitor (terminal + CSV)
```

1. `detector` mengubah citra ke HSV, mengambil kontur, mengklasifikasi bola atau kotak, lalu memperkirakan posisinya di peta.
2. `planner` menggambar objek sebagai rintangan di grid, menghitung jarak ke rintangan, lalu mencari jalur dengan A\*.
3. Jalur dihaluskan dan diikuti dengan pure pursuit (kecepatan 0,5 m/s, lookahead 0,9 m).
4. `box_photographer` memotret kotak biru atau hijau selama terlihat.

Planner hanya mengetahui objek yang **sudah dilihat kamera**, bukan seluruh isi peta.

## Cara Menjalankan

**Prasyarat:** Ubuntu dengan ROS 2 Jazzy.

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 python3-opencv python3-numpy
```

**1. Ambil dan build proyek**

```bash
source /opt/ros/jazzy/setup.bash
git clone https://github.com/Nurul-23/PROJECT-1---SIMULASI-GAZEBO-DAN-RVIZ-.git
cd PROJECT-1---SIMULASI-GAZEBO-DAN-RVIZ-
colcon build --packages-select nurulnadia_uts --symlink-install
source install/setup.bash
```

**2. Jalankan simulasi** (terminal 1)

```bash
ros2 launch nurulnadia_uts sim.launch.py
```

**3. Jalankan monitor sensor** (terminal 2)

```bash
source /opt/ros/jazzy/setup.bash
source ~/PROJECT-1---SIMULASI-GAZEBO-DAN-RVIZ-/install/setup.bash
ros2 run nurulnadia_uts monitor --ros-args -p use_sim_time:=true
```

Sesuaikan `~/PROJECT-1---SIMULASI-GAZEBO-DAN-RVIZ-` dengan lokasi folder hasil clone. Jangan menjalankan dua simulasi Gazebo sekaligus.

**Opsi launch**

```bash
ros2 launch nurulnadia_uts sim.launch.py rviz:=false      # tanpa RViz
ros2 launch nurulnadia_uts sim.launch.py drive:=none      # robot diam
ros2 launch nurulnadia_uts sim.launch.py photo:=false     # tanpa foto kotak
```

**Tes tanpa ROS** (semua tes harus lolos):

```bash
python3 src/nurulnadia_uts/test/test_all.py
python3 src/nurulnadia_uts/test/test_photo.py
```

## Hasil

### 1. Arena di Gazebo Sim

![Arena di Gazebo Sim](docs/images/gambar1_gazebo.png)

Dunia simulasi dimuat dari `arena.sdf`: lantai putih bergrid, lintasan coklat pasir, pasangan bola merah dan hijau, kotak biru dan hijau, serta gubuk start beratap datar. Tampilan kamera Gazebo diputar sekitar 90 derajat dibanding RViz, sehingga gubuk tampak di kanan-atas.

### 2. Kondisi awal dan deteksi objek di RViz

![Kondisi awal di RViz](docs/images/gambar2_rviz_awal.png)

Robot baru keluar dari gubuk. Panel *Kamera + deteksi* menampilkan bola merah dan hijau yang sudah dikenali. Hanya bola di sisi kanan yang sudah berlabel karena baru itu yang dilihat kamera. Panel foto kotak masih kosong (*No Image*) karena kotak belum terlihat.

### 3. Path planning dan pergerakan robot

![Jalur A* dan jejak odometri](docs/images/gambar3_rviz_jalan.png)

Robot sudah menempuh sisi kanan dan atas. Jejak odometri (magenta) halus dan mengikuti tengah jalan di antara pasangan bola. Di depan robot, jalur A\* (garis cyan dengan panah oranye) mengarah ke sela antara kotak biru dan hijau. Foto kotak biru sudah tampil.

### 4. Foto kotak biru dan hijau

![Foto kotak biru dan hijau](docs/images/gambar4_rviz_foto.png)

Setelah robot mendekati kotak, foto kotak biru diperbarui dan foto kotak hijau muncul. Sesi pemotretan tiap warna berjalan terpisah, sehingga foto hijau baru muncul saat kotak hijau terlihat.

## Struktur Proyek

```
PROJECT-1---SIMULASI-GAZEBO-DAN-RVIZ-/
├── README.md
├── laporan.pdf
├── docs/
│   └── images/
└── src/nurulnadia_uts/
    ├── nurulnadia_uts/
    │   ├── course.py            # data arena, rute, bola, kotak
    │   ├── gen_world.py         # pembangkit dunia Gazebo (arena.sdf)
    │   ├── arena_markers.py     # penanda arena di RViz
    │   ├── detect_core.py       # deteksi HSV + bentuk + proyeksi
    │   ├── detector_node.py     # node deteksi
    │   ├── planner_core.py      # grid, biaya, A*, pure pursuit
    │   ├── planner_node.py      # node planner + kendali
    │   ├── photo_core.py        # inti fitur foto kotak
    │   ├── box_photographer.py  # node foto kotak
    │   ├── monitor.py           # monitor sensor di terminal
    │   ├── route_follower.py    # pengikut rute spline (pembanding)
    │   └── hsv_probe.py         # alat bantu menyetel rentang HSV
    ├── launch/sim.launch.py
    ├── urdf/sedan_bot.urdf      # model robot
    ├── worlds/arena.sdf         # dunia Gazebo
    ├── config/detect.yaml       # parameter detektor, planner, foto
    ├── rviz/castle.rviz         # konfigurasi RViz
    └── test/                    # tes tanpa ROS
```

## Parameter Penting

Semua parameter ada di `src/nurulnadia_uts/config/detect.yaml`.

| Parameter | Nilai | Arti |
|---|---|---|
| `speed` | 0,5 m/s | kecepatan maju robot |
| `robot_radius` | 0,5 m | jari-jari inflasi rintangan |
| `safe_distance` | 1,5 m | jarak aman, biaya naik di dalamnya |
| `goal_spacing` | 2,0 m | jarak antar tujuan |
| `photo_period` | 0,5 s | jeda antar foto kotak |

Mengubah arena (ukuran, rute, posisi bola, warna) dilakukan di `course.py`, lalu bangun ulang dunia:

```bash
python3 src/nurulnadia_uts/nurulnadia_uts/gen_world.py src/nurulnadia_uts/worlds/arena.sdf
colcon build --packages-select nurulnadia_uts --symlink-install
```

## Laporan

Laporan praktikum lengkap: [laporan.pdf](laporan.pdf)
