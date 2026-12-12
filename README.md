# TB3 Explorer: Eksplorasi Otonom + SLAM + Patroli Nav2

Final Project Robotika (topik **A. Autonomous Navigation**). TurtleBot3 Waffle di Gazebo Harmonic:

1. **Fase 1, Eksplorasi:** robot menjelajah world kustom sendiri (node `explorer`, tanpa teleop) sambil SLAM Toolbox membangun peta.
2. **Fase 2, Patroli:** Nav2 memakai peta hasil Fase 1, lalu node `patrol` mengirim robot ke beberapa waypoint secara berulang.

## Pembagian Tugas (9 Anggota — Paralel & Merata)

Proyek ini dipecah menjadi **9 modul independen dengan kepemilikan file yang terpisah** sehingga seluruh anggota dapat bekerja secara paralel dengan beban teknis yang setara dan minim konflik Git.

| # | Peran | Anggota (Nama / NRP) | File Eksklusif | Tanggung Jawab Utama |
|---|---|---|---|---|
| **1** | **Infrastructure & Gazebo Bringup** | _isi nama & NRP_ | `package.xml`, `setup.py`, `setup.cfg`, `launch/sim.launch.py` | Setup package ROS 2, dependensi, build system, launch Gazebo Harmonic + spawn TurtleBot3 Waffle + verifikasi bridge (`/clock`, `/tf`, `/scan`, `/cmd_vel` `TwistStamped`), dan integrasi PR tim. |
| **2** | **World Generator & Geometry QA** | _isi nama & NRP_ | `worlds/gen_gudang.py`, `worlds/gudang.sdf`, `worlds/validate_world.py` | Merancang world gudang 8×8 m (5 zona, rak, conveyor, kantor, loading, pilar, dock) dan membuat validator geometri otomatis (tinggi halangan $\ge 0.3\text{ m}$ untuk LiDAR, area spawn `(0,0)` aman, lorong $\ge 1.0\text{ m}$). |
| **3** | **LiDAR Perception & Safety Layer** | _isi nama & NRP_ | `tb3_explorer/lidar_perception.py`, `test/test_lidar_perception.py` | Pemrosesan `/scan`: filter `range_min`/`range_max`/NaN, ekstraksi 4 sektor (`front`, `left`, `right`, `rear` termasuk *wrap-around* $\pm 180^\circ$), lapisan pengaman `apply_safety`, dan unit test sensor. |
| **4** | **Exploration State Machine** | _isi nama & NRP_ | `tb3_explorer/explorer_logic.py`, `test/test_explorer_logic.py` | Logika murni state machine (`FORWARD`, `WALL_FOLLOW` kontrol P + penyesuaian kecepatan belok, `TURN` histeresis, `RECOVERY` mundur aman & balik arah putar) beserta unit test lengkap tanpa ROS. |
| **5** | **Explorer Node & Telemetry** | _isi nama & NRP_ | `tb3_explorer/explorer.py`, `config/explorer.yaml` | Node ROS 2 `explorer`: menghubungkan `/scan` → modul #3 & #4 → publikasi `TwistStamped` ke `/cmd_vel` & `/explorer/state`, *graceful stop* saat `Ctrl+C`, logging jarak & jumlah recovery, serta tuning parameter di Gazebo. |
| **6** | **SLAM & Mapping (Fase 1)** | _isi nama & NRP_ | `config/slam.yaml`, `launch/explore.launch.py`, `maps/` | Konfigurasi `slam_toolbox`, integrasi launch Fase 1 (`sim` + `slam_toolbox` + `rviz2` + `explorer`), menjalankan pemetaan penuh hingga seluruh ruangan terpetakan rapi, dan menyimpan peta `maps/gudang.yaml` & `.pgm`. |
| **7** | **Nav2 & Localization Tuning (Fase 2)** | _isi nama & NRP_ | `config/nav2.yaml`, `launch/patrol.launch.py` | Konfigurasi Nav2 khusus gudang (AMCL `laser_max_range: 3.5`, tuning `inflation_radius: 0.35` agar lolos pintu 1.0 m & lorong 1.1 m, `enable_stamped_cmd_vel: true`), launch Fase 2, dan uji lokalisasi/navigasi manual di RViz. |
| **8** | **Patrol Mission & Waypoints** | _isi nama & NRP_ | `tb3_explorer/patrol_utils.py`, `tb3_explorer/patrol.py`, `config/patrol.yaml` | Node misi patroli berbasis `nav2_simple_commander`, validasi parameter & waypoint, penentuan 5 koordinat zona + `initial_pose`, penanganan goal ditolak, timeout, dan pembatalan aman saat `Ctrl+C`. |
| **9** | **Integration QA, Benchmark & Docs** | _isi nama & NRP_ | `test/test_patrol_utils.py`, `scripts/benchmark_check.py`, `README.md`, `docs/` | Unit test `patrol_utils`, skrip QA/verifikasi otomatis (`benchmark_check.py`), pengujian end-to-end Fase 1 & Fase 2, pencatatan metrik performa (waktu, recovery, success rate patroli), dan dokumentasi final + screenshot demo. |

### Alur Kerja Paralel

1. **Gelombang 1 (Semua 9 orang kerja paralel sejak awal):**
   * **#1** siapkan package & `sim.launch.py`, **#2** siapkan `gen_gudang.py` + `validate_world.py`.
   * **#3** (`lidar_perception.py`), **#4** (`explorer_logic.py`), **#8** (`patrol_utils.py` + `patrol.py`), dan **#9** (`test_patrol_utils.py` + `benchmark_check.py`) langsung coding & uji unit test tanpa perlu menunggu Gazebo.
   * **#5**, **#6**, dan **#7** menyiapkan node/config/launch (`explorer.yaml`, `slam.yaml`, `nav2.yaml`, `explore.launch.py`, `patrol.launch.py`).
2. **Gelombang 2 (Integrasi Fase 1 — Eksplorasi + SLAM):**
   * **#1–#5** mengintegrasikan simulasi + `explorer` pada `gudang.sdf`.
   * **#6** menjalankan pemetaan dan merilis `maps/gudang.yaml` + `maps/gudang.pgm`.
3. **Gelombang 3 (Integrasi Fase 2 — Nav2 + Patroli + QA):**
   * **#7** & **#8** menguji dan menyetel Nav2 + patroli 5 waypoint × 2 putaran memakai peta dari #6.
   * **#9** bersama **#1** menjalankan `benchmark_check.py`, uji end-to-end, dan melengkapi dokumentasi/screenshot.

---

## Arsitektur

```
           /scan       lidar_perception + explorer_logic     /cmd_vel (TwistStamped)
Gazebo ───────────► explorer ────────────────────────────────────────────► Gazebo
  │                    │                                      /explorer/state
  │ /scan, /tf         └─ safety layer + telemetry
  └──────────────► slam_toolbox ──► /map ──► map_saver ──► maps/gudang.yaml
                                                                │
Gazebo ◄── /cmd_vel ── Nav2 (AMCL + planner + controller) ◄─────┘
                          ▲  NavigateToPose (action)
                          └──────────── patrol (patrol_utils + config/patrol.yaml)
```

**State machine `explorer`:**

| State | Kondisi masuk | Aksi |
|---|---|---|
| `FORWARD` | jalan lega, tidak ada dinding kanan | maju |
| `WALL_FOLLOW` | dinding kanan < `wall_detect` | maju (kecepatan menyesuaikan belok) + kontrol P menjaga jarak `wall_distance` |
| `TURN` | halangan depan < `safe_distance` | putar di tempat ke sisi yang lebih lega |
| `RECOVERY` | `TURN` lebih lama dari `turn_timeout` (terjebak) | mundur `recovery_time` detik (berhenti dini jika belakang terhalang), balik arah putar, lalu `TURN` |

## Struktur

```
src/tb3_explorer/
├── tb3_explorer/
│   ├── lidar_perception.py # (#3) filter LaserScan, 4 sektor, safety layer
│   ├── explorer_logic.py   # (#4) logika murni state machine (tanpa ROS)
│   ├── explorer.py         # (#5) node ROS: /scan -> logika -> /cmd_vel
│   ├── patrol_utils.py     # (#8) utilitas validasi waypoint & kuaternion (tanpa ROS)
│   └── patrol.py           # (#8) node ROS: waypoint -> Nav2
├── launch/
│   ├── sim.launch.py       # (#1) Gazebo + world gudang + spawn robot
│   ├── explore.launch.py   # (#6) Fase 1: Sim + SLAM + RViz + Explorer
│   └── patrol.launch.py    # (#7) Fase 2: Sim + Nav2 + Patrol
├── worlds/
│   ├── gen_gudang.py       # (#2) generator world: edit tata letak di sini
│   ├── gudang.sdf          # (#2) world kustom 8 x 8 m (DIBUAT dari gen_gudang.py)
│   └── validate_world.py   # (#2) validator geometri SDF (tinggi LiDAR & clearance spawn)
├── config/
│   ├── explorer.yaml       # (#5) parameter explorer
│   ├── slam.yaml           # (#6) pengaturan SLAM Toolbox
│   ├── nav2.yaml           # (#7) pengaturan Nav2 khusus gudang
│   └── patrol.yaml         # (#8) waypoint patroli
├── maps/                   # (#6) peta hasil SLAM disimpan di sini
├── scripts/
│   └── benchmark_check.py  # (#9) skrip QA: jalankan semua test & cek kesiapan proyek
└── test/
    ├── test_lidar_perception.py  # (#3) unit test sensor & safety layer
    ├── test_explorer_logic.py    # (#4) unit test state machine
    └── test_patrol_utils.py      # (#9) unit test utilitas patroli
```

## World: Gudang Logistik

![Denah gudang](docs/denah_gudang.png)

Arena 8 x 8 m dengan 5 zona berwarna di lantai: **Dock charging** (titik spawn), **Area rak** (2 rak berisi kardus, lorong 1.1 m), **Area produksi** (conveyor), **Ruang loading** (tumpukan peti), dan **Ruang kantor** (meja + monitor). Ada juga 2 pilar penyangga. Kelima zona ini sekaligus jadi waypoint patroli di Fase 2.

Ubah tata letak lewat `worlds/gen_gudang.py`, lalu generate ulang dan validasi:
```bash
cd ~/robotika_ws/src/tb3_explorer
python3 worlds/gen_gudang.py
python3 worlds/validate_world.py
```
Jangan lupa, kalau tata letak berubah, peta harus dibuat ulang (Fase 1) dan waypoint di `config/patrol.yaml` dicek lagi.

## Dependensi

Ubuntu 24.04 + **ROS 2 Jazzy** + **Gazebo Harmonic**.

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz \
  ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander python3-colcon-common-extensions
```

## Build

```bash
cd ~/robotika_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Menjalankan

### Fase 1: Eksplorasi + pemetaan
```bash
ros2 launch tb3_explorer explore.launch.py
```
Robot mulai jalan sekitar 8 detik setelah Gazebo terbuka. Pantau peta di RViz. Kalau peta sudah lengkap, simpan dari terminal lain:
```bash
source ~/robotika_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/robotika_ws/src/tb3_explorer/maps/gudang
```
Lalu tutup launch (Ctrl+C) dan **build ulang** supaya peta ikut ter-install:
```bash
cd ~/robotika_ws && colcon build --symlink-install
```

Pakai teleop alih-alih explorer (misalnya untuk merapikan peta):
```bash
ros2 launch tb3_explorer explore.launch.py auto_explore:=false
ros2 run turtlebot3_teleop teleop_keyboard   # terminal lain
```

### Fase 2: Patroli otonom
```bash
ros2 launch tb3_explorer patrol.launch.py
```
Ganti peta: `map:=/path/ke/peta.yaml`. Waypoint diubah di `config/patrol.yaml`. Koordinat titik bisa dicari dengan tombol **Publish Point** di RViz, lalu `ros2 topic echo /clicked_point`.

### Pantau state explorer
```bash
ros2 topic echo /explorer/state
```

## Uji Logika & QA (tanpa ROS / Gazebo)
Jalankan seluruh unit test, validator world, dan cek konfigurasi sekaligus:
```bash
cd ~/robotika_ws/src/tb3_explorer
python3 scripts/benchmark_check.py
```
Atau jalankan masing-masing test secara terpisah:
```bash
python3 test/test_lidar_perception.py
python3 test/test_explorer_logic.py
python3 test/test_patrol_utils.py
python3 worlds/validate_world.py
```

## Troubleshooting
- **Robot tidak bergerak padahal `/cmd_vel` ada isinya:** di Jazzy, TurtleBot3 memakai `geometry_msgs/TwistStamped`. Cek dengan `ros2 topic info /cmd_vel -v`.
- **Error `TURTLEBOT3_MODEL`:** jalankan `export TURTLEBOT3_MODEL=waffle` (launch sudah mengisi default `waffle`).
- **Patrol diam di "Setting initial pose":** pastikan `maps/gudang.yaml` ada dan sudah di-build ulang, dan `initial_pose` sama dengan titik spawn.
- **Gazebo berat / lag:** tutup aplikasi lain. GUI Gazebo bisa ditutup, simulasi tetap jalan di server.

## Screenshot
_Tambahkan: peta saat terbentuk di RViz, world gudang di Gazebo, dan robot saat patroli._

## Kredit
Node `explorer` dikembangkan dari ide obstacle avoider di
[DaffaAufaAfif/TurtleBot](https://github.com/DaffaAufaAfif/TurtleBot), dengan tambahan state machine, wall following, recovery, safety layer, parameter, dan integrasi SLAM/Nav2.
