"""Generator worlds/gudang.sdf. Ubah tata letak di sini, lalu jalankan:

    python3 worlds/gen_gudang.py

Aturan supaya tetap aman untuk LiDAR, SLAM, dan explorer:
- Semua halangan tingginya >= 0.3 m (LiDAR waffle ada di ketinggian ~0.17 m;
  benda lebih pendek tidak terlihat dan akan ditabrak).
- Lorong minimal 1.0 m (safe_distance explorer 0.5 m, inflation Nav2 cukup besar).
- Area spawn (0, 0) dibiarkan kosong.
- Hanya bentuk primitif (box/cylinder), tanpa mesh dan tanpa bayangan, supaya ringan di WSL.

Denah 8 x 8 m (x ke timur, y ke utara):
    +-------------------------------+
    | KANTOR  |   RAK A ==========  |  utara
    |  meja   |   (lorong rak)      |
    |__  ___  |   RAK B ==========  |
    |      pilar     HOME/DOCK  pilar|
    |__  ____                       |
    | LOADING |   CONVEYOR ======== |
    | peti    |   (area produksi)   |  selatan
    +-------------------------------+
"""
import os

# Warna RGB
ABU = '0.62 0.64 0.66'
ABU_GELAP = '0.25 0.27 0.30'
KUNING = '0.95 0.78 0.10'
BIRU = '0.15 0.35 0.75'
ORANYE = '0.90 0.45 0.10'
HIJAU = '0.20 0.70 0.35'
MERAH = '0.80 0.15 0.15'
KAYU = '0.60 0.42 0.25'
PUTIH = '0.92 0.92 0.92'


def material(rgb, emissive=None):
    e = f'<emissive>{emissive} 1</emissive>' if emissive else ''
    return f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>{e}</material>'


def part(name, x, y, z, geom, rgb, collide=True, emissive=None):
    """Satu visual (+ collision) di dalam link, pose relatif ke model."""
    col = (f'<collision name="{name}_c"><pose>{x} {y} {z} 0 0 0</pose>'
           f'<geometry>{geom}</geometry></collision>') if collide else ''
    return (f'{col}<visual name="{name}_v"><pose>{x} {y} {z} 0 0 0</pose>'
            f'<geometry>{geom}</geometry>{material(rgb, emissive)}</visual>')


def box(sx, sy, sz):
    return f'<box><size>{sx} {sy} {sz}</size></box>'


def cyl(r, h):
    return f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>'


def model(name, x, y, parts, yaw=0.0):
    return (f'    <model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose>'
            f'<link name="link">{"".join(parts)}</link></model>\n')


def wall(name, x, y, sx, sy, h=1.0):
    """Dinding abu-abu dengan list kuning-hitam di bawah (hanya visual)."""
    return model(name, x, y, [
        part('dinding', 0, 0, h / 2, box(sx, sy, h), ABU),
        part('list', 0, 0, 0.06, box(sx + 0.02, sy + 0.02, 0.12), KUNING, collide=False),
    ])


def floor_mark(name, x, y, sx, sy, rgb, z=0.002):
    """Marka/zona lantai: visual tipis tanpa collision. Beda z antar marka cegah flicker."""
    return model(name, x, y, [part('marka', 0, 0, z, box(sx, sy, 0.002), rgb, collide=False)])


def shelf(name, x, y, length):
    """Rak gudang: badan padat (terlihat LiDAR) + tumpukan kardus warna-warni di atas."""
    parts = [part('badan', 0, 0, 0.35, box(length, 0.4, 0.7), BIRU)]
    colors = [ORANYE, KAYU, MERAH, KAYU, HIJAU, ORANYE]
    n = 6
    for i in range(n):
        px = -length / 2 + (i + 0.5) * length / n
        h = 0.25 + 0.1 * (i % 3)
        parts.append(part(f'kardus{i}', px, 0, 0.7 + h / 2, box(length / n - 0.08, 0.34, h), colors[i]))
    return model(name, x, y, parts)


def conveyor(name, x, y, length):
    parts = [
        part('rangka', 0, 0, 0.2, box(length, 0.5, 0.4), ABU_GELAP),
        part('sabuk', 0, 0, 0.41, box(length, 0.42, 0.02), '0.08 0.08 0.08', collide=False),
    ]
    for i, px in enumerate([-0.8, -0.1, 0.45, 0.85]):
        parts.append(part(f'barang{i}', px, 0, 0.55, box(0.25, 0.25, 0.25), [ORANYE, KAYU, MERAH, KAYU][i]))
    return model(name, x, y, parts)


def crate_stack(name, x, y):
    return model(name, x, y, [
        part('palet', 0, 0, 0.06, box(0.8, 0.8, 0.12), KAYU),
        part('peti1', -0.18, -0.18, 0.37, box(0.38, 0.38, 0.5), ORANYE),
        part('peti2', 0.2, -0.18, 0.37, box(0.36, 0.38, 0.5), KAYU),
        part('peti3', 0.0, 0.2, 0.37, box(0.76, 0.36, 0.5), ORANYE),
        part('peti4', 0.0, 0.0, 0.8, box(0.4, 0.4, 0.36), MERAH),
    ])


def pillar(name, x, y):
    return model(name, x, y, [
        part('tiang', 0, 0, 0.75, cyl(0.15, 1.5), ABU),
        part('pelindung', 0, 0, 0.2, cyl(0.18, 0.4), KUNING, collide=False),
    ])


def desk(name, x, y):
    return model(name, x, y, [
        part('meja', 0, 0, 0.35, box(1.0, 0.5, 0.7), KAYU),
        part('monitor', 0, 0.1, 0.9, box(0.5, 0.05, 0.35), '0.05 0.05 0.08', emissive='0.1 0.3 0.6'),
    ])


def dock(name, x, y):
    """Stasiun charging di belakang titik spawn (robot menghadap +x)."""
    return model(name, x, y, [
        part('badan', 0, 0, 0.2, box(0.2, 0.6, 0.4), ABU_GELAP),
        part('lampu', 0.105, 0, 0.3, box(0.01, 0.3, 0.06), HIJAU, collide=False, emissive='0.1 0.9 0.3'),
    ])


world = ''.join([
    # Marka & zona lantai (visual saja)
    floor_mark('zona_home', 0, 0, 1.2, 1.2, '0.30 0.75 0.40', z=0.004),
    floor_mark('zona_rak', 1.9, 2.05, 3.6, 3.5, '0.70 0.78 0.92'),
    floor_mark('zona_produksi', 1.9, -2.7, 3.6, 2.4, '0.75 0.90 0.75'),
    floor_mark('zona_loading', -2.6, -2.6, 2.7, 2.7, '0.98 0.82 0.60'),
    floor_mark('zona_kantor', -2.8, 2.8, 2.3, 2.3, '0.85 0.80 0.72'),
    floor_mark('garis_tengah', 0.0, 0.0, 7.6, 0.06, KUNING, z=0.006),

    # Dinding luar 8 x 8 m
    wall('dinding_utara', 0, 4, 8.2, 0.2),
    wall('dinding_selatan', 0, -4, 8.2, 0.2),
    wall('dinding_timur', 4, 0, 0.2, 8.2),
    wall('dinding_barat', -4, 0, 0.2, 8.2),

    # Ruang kantor (barat laut), pintu ~1.0 m di x -2.7..-1.7
    wall('kantor_selatan', -3.35, 1.6, 1.3, 0.15),
    wall('kantor_timur', -1.6, 2.8, 0.15, 2.4),
    desk('meja_kantor', -3.2, 3.3),

    # Ruang loading (barat daya), pintu ~1.0 m di x -2.3..-1.3
    wall('loading_utara', -3.15, -1.2, 1.7, 0.15),
    wall('loading_timur', -1.2, -2.6, 0.15, 2.8),
    crate_stack('peti_loading', -3.2, -3.2),

    # Area rak (timur laut): lorong 1.1 m di antara rak A & B, 1.1 m di sisi timur
    shelf('rak_A', 1.7, 2.7, 2.2),
    shelf('rak_B', 1.7, 1.2, 2.2),

    # Area produksi (tenggara)
    conveyor('conveyor', 1.7, -2.2, 2.2),

    # Pilar penyangga & dock
    pillar('pilar_timur', 2.2, -0.2),
    pillar('pilar_barat', -2.6, 0.2),
    dock('dock_charging', -0.7, 0.0),
])

sdf = f"""<?xml version="1.0"?>
<!-- DIBUAT OTOMATIS oleh worlds/gen_gudang.py. Edit generatornya, bukan file ini. -->
<sdf version="1.8">
  <world name="gudang">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.70 0.80 0.90 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="matahari">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.95 0.95 0.95 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="lantai">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          {material('0.42 0.44 0.47')}
        </visual>
      </link>
    </model>

{world}  </world>
</sdf>
"""

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gudang.sdf')
with open(out, 'w', encoding='utf-8', newline='\n') as f:
    f.write(sdf)
print(f'Ditulis: {out}')
