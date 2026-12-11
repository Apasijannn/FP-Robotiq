# TB3 Explorer: Eksplorasi Otonom + SLAM + Patroli Nav2

Final Project Robotika (topik **A. Autonomous Navigation**). TurtleBot3 Waffle di Gazebo Harmonic:

1. **Fase 1, Eksplorasi:** robot menjelajah world kustom sendiri (node `explorer`, tanpa teleop) sambil SLAM Toolbox membangun peta.
2. **Fase 2, Patroli:** Nav2 memakai peta hasil Fase 1, lalu node `patrol` mengirim robot ke beberapa waypoint secara berulang.

> Anggota: _isi nama, NRP, dan peran tiap anggota_

## Arsitektur

```
           /scan                         /cmd_vel (TwistStamped)
Gazebo ───────────► explorer ──────────────────────────► Gazebo
  │                (state machine)       /explorer/state
  │ /scan, /tf
  └──────────────► slam_toolbox ──► /map ──► map_saver ──► maps/gudang.yaml
                                                                │
Gazebo ◄── /cmd_vel ── Nav2 (AMCL + planner + controller) ◄─────┘
                          ▲  NavigateToPose (action)
                          └──────────── patrol (waypoint dari config/patrol.yaml)
```

**State machine `explorer`:**

| State | Kondisi masuk | Aksi |
|---|---|---|
| `FORWARD` | jalan lega, tidak ada dinding kanan | maju |
| `WALL_FOLLOW` | dinding kanan < `wall_detect` | maju + kontrol P menjaga jarak `wall_distance` |
| `TURN` | halangan depan < `safe_distance` | putar di tempat ke sisi yang lebih lega |
| `RECOVERY` | `TURN` lebih lama dari `turn_timeout` (terjebak) | mundur `recovery_time` detik, lalu `TURN` |

## Struktur

```
robotika_ws/src/tb3_explorer/
├── tb3_explorer/
│   ├── explorer_logic.py   # logika murni state machine (bisa diuji tanpa ROS)
│   ├── explorer.py         # node ROS: /scan -> logika -> /cmd_vel
│   └── patrol.py           # node ROS: waypoint -> Nav2
├── launch/
│   ├── sim.launch.py       # Gazebo + world gudang + spawn robot
│   ├── explore.launch.py   # Fase 1
│   └── patrol.launch.py    # Fase 2
├── worlds/gudang.sdf       # world kustom 8 x 8 m (DIBUAT dari gen_gudang.py)
├── worlds/gen_gudang.py    # generator world: edit tata letak di sini
├── config/explorer.yaml    # parameter explorer
├── config/patrol.yaml      # waypoint patroli
├── config/slam.yaml        # pengaturan SLAM Toolbox
├── config/nav2.yaml        # pengaturan Nav2 (opsional; tanpa file ini dipakai bawaan TurtleBot3)
├── maps/                   # peta hasil SLAM disimpan di sini
└── test/test_explorer_logic.py
```

## World: Gudang Logistik

![Denah gudang](docs/denah_gudang.png)

Arena 8 x 8 m dengan 5 zona berwarna di lantai: **Dock charging** (titik spawn), **Area rak** (2 rak berisi kardus, lorong 1.1 m), **Area produksi** (conveyor), **Ruang loading** (tumpukan peti), dan **Ruang kantor** (meja + monitor). Ada juga 2 pilar penyangga. Kelima zona ini sekaligus jadi waypoint patroli di Fase 2.

Ubah tata letak lewat `worlds/gen_gudang.py`, lalu generate ulang:
```bash
cd ~/robotika_ws/src/tb3_explorer && python3 worlds/gen_gudang.py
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

## Uji logika (tanpa ROS / Gazebo)
```bash
cd ~/robotika_ws/src/tb3_explorer
python3 test/test_explorer_logic.py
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
[DaffaAufaAfif/TurtleBot](https://github.com/DaffaAufaAfif/TurtleBot), dengan tambahan state machine, wall following, recovery, parameter, dan integrasi SLAM/Nav2.
