"""Generator worlds/gudang.sdf. Ubah tata letak di sini, lalu jalankan:

    python3 worlds/gen_gudang.py

Aturan supaya tetap aman untuk LiDAR, SLAM, dan explorer:
- Semua halangan tingginya >= 0.3 m (LiDAR waffle ada di ketinggian ~0.17 m;
  benda lebih pendek tidak terlihat dan akan ditabrak).
- Lorong dan pintu minimal 1.1 m (safe_distance explorer 0.4 m, inflation Nav2 cukup besar).
- Benda di tepi ruangan menempel ke dinding, supaya tidak ada celah sempit.
- Area spawn (0, 0) dibiarkan kosong.
- Hanya bentuk primitif (box), tanpa mesh dan tanpa bayangan, supaya ringan di WSL.

Tata letak mengikuti alur barang: masuk -> disimpan -> dikemas -> dikirim.
Koordinat dunia = koordinat peta SLAM, karena robot di-spawn di (0, 0).

Denah 10 x 8 m (x ke timur -5..5, y ke utara -1..7):
    +-----------+---------------------------+
    | BARANG    |   |A|     |B|     |C|  meja|  utara
    | BERNILAI  |   |A| lo- |B| lo- |C| PENGE|
    |____    ___|   |A| rong|B| rong|C| MASAN|
    | peti          |A|  1  |B|  2  |C| conv.|
    | PENERIMAAN        koridor utama        |
    GERBANG MASUK     [DOCK]    GERBANG KELUAR  selatan
    +---------------------------------------+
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


def shelf(name, x, y, length, warna):
    """Rak gudang utara-selatan: badan padat (terlihat LiDAR), kardus, dan tingkat atas."""
    parts = [part('badan', 0, 0, 0.35, box(0.4, length, 0.7), BIRU)]
    n = 6
    for i in range(n):
        py = -length / 2 + (i + 0.5) * length / n
        h = 0.25 + 0.1 * (i % 3)
        parts.append(part(f'kardus{i}', 0, py, 0.7 + h / 2, box(0.34, length / n - 0.08, h), warna[i % len(warna)]))
    parts.append(part('papan_atas', 0, 0, 1.22, box(0.4, length, 0.04), BIRU, collide=False))
    for i, py in enumerate([-length / 2 + 0.03, length / 2 - 0.03]):
        parts.append(part(f'tiang{i}', 0, py, 0.95, box(0.4, 0.06, 0.5), ORANYE, collide=False))
    return model(name, x, y, parts)


def conveyor(name, x, y, length):
    """Conveyor utara-selatan: membawa paket dari meja pengemasan ke gerbang keluar."""
    parts = [
        part('rangka', 0, 0, 0.2, box(0.5, length, 0.4), ABU_GELAP),
        part('sabuk', 0, 0, 0.41, box(0.42, length, 0.02), '0.08 0.08 0.08', collide=False),
    ]
    for i in range(4):
        py = length * (-0.38 + 0.25 * i)
        parts.append(part(f'barang{i}', 0, py, 0.55, box(0.25, 0.25, 0.25), [ORANYE, KAYU, MERAH, KAYU][i]))
    return model(name, x, y, parts)


def gate(name, x, y, rgb):
    """Gerbang gulung yang tertutup, menempel di sisi dalam dinding barat/timur."""
    parts = [part('pintu', 0, 0, 0.5, box(0.03, 1.6, 1.0), PUTIH, collide=False)]
    for i, py in enumerate([-0.85, 0.85]):
        parts.append(part(f'kusen{i}', 0, py, 0.55, box(0.05, 0.1, 1.1), rgb, collide=False))
    return model(name, x, y, parts)


def cabinet(name, x, y):
    """Lemari besi barang bernilai."""
    return model(name, x, y, [
        part('lemari', 0, 0, 0.5, box(1.2, 0.5, 1.0), ABU_GELAP),
        part('layar', 0, -0.255, 0.75, box(0.3, 0.01, 0.15), MERAH, collide=False, emissive='0.7 0.1 0.1'),
    ])


def crate_stack(name, x, y):
    return model(name, x, y, [
        part('palet', 0, 0, 0.06, box(0.8, 0.8, 0.12), KAYU),
        part('peti1', -0.18, -0.18, 0.37, box(0.38, 0.38, 0.5), ORANYE),
        part('peti2', 0.2, -0.18, 0.37, box(0.36, 0.38, 0.5), KAYU),
        part('peti3', 0.0, 0.2, 0.37, box(0.76, 0.36, 0.5), ORANYE),
        part('peti4', 0.0, 0.0, 0.8, box(0.4, 0.4, 0.36), MERAH),
    ])


def desk(name, x, y):
    """Meja pengemasan dengan monitor."""
    return model(name, x, y, [
        part('meja', 0, 0, 0.35, box(1.0, 0.5, 0.7), KAYU),
        part('monitor', 0, 0.1, 0.9, box(0.5, 0.05, 0.35), '0.05 0.05 0.08', emissive='0.1 0.3 0.6'),
    ])


def dock(name, x, y):
    """Stasiun charging di belakang titik spawn (robot menghadap +x)."""
    return model(name, x, y, [
        part('badan', 0, -0.3, 0.2, box(0.2, 1.2, 0.4), ABU_GELAP),
        part('lampu', 0.105, 0, 0.3, box(0.01, 0.3, 0.06), HIJAU, collide=False, emissive='0.1 0.9 0.3'),
    ])


world = ''.join([
    # Marka & zona lantai (visual saja)
    floor_mark('zona_penerimaan', -3.65, 1.3, 2.5, 4.4, '0.98 0.82 0.60'),
    floor_mark('zona_bernilai', -3.65, 5.65, 2.4, 2.4, '0.95 0.72 0.72'),
    floor_mark('zona_penyimpanan', 0.7, 3.5, 4.4, 3.6, '0.70 0.78 0.92'),
    floor_mark('zona_pengemasan', 3.95, 4.5, 1.9, 4.7, '0.85 0.78 0.92'),
    floor_mark('zona_pengiriman', 3.95, 0.6, 1.9, 2.9, '0.75 0.90 0.75'),
    floor_mark('zona_dock', 0, -0.2, 1.2, 1.4, '0.30 0.75 0.40', z=0.004),
    floor_mark('garis_koridor', 0.25, 1.1, 5.2, 0.06, KUNING, z=0.006),

    # Dinding luar 10 x 8 m
    wall('dinding_utara', 0, 7, 10.2, 0.2),
    wall('dinding_selatan', 0, -1, 10.2, 0.2),
    wall('dinding_timur', 5, 3, 0.2, 8.2),
    wall('dinding_barat', -5, 3, 0.2, 8.2),

    # 1. Penerimaan: barang datang dari gerbang barat, ditumpuk dulu di palet
    gate('gerbang_masuk', -4.88, 0.4, ORANYE),
    crate_stack('peti_datang_1', -4.5, 1.9),
    crate_stack('peti_datang_2', -4.5, 2.7),

    # 2. Ruang barang bernilai: tertutup, satu pintu 1.1 m di x -3.6..-2.5
    wall('bernilai_selatan', -4.3, 4.4, 1.4, 0.15),
    wall('bernilai_timur', -2.4, 5.65, 0.15, 2.6),
    cabinet('lemari_besi', -4.3, 6.65),

    # 3. Penyimpanan: 3 rak sejajar, 2 lorong 1.2 m
    shelf('rak_A', -0.9, 3.5, 3.0, [ORANYE, KAYU]),
    shelf('rak_B', 0.7, 3.5, 3.0, [HIJAU, KAYU]),
    shelf('rak_C', 2.3, 3.5, 3.0, [MERAH, KAYU]),

    # 4. Pengemasan: dikemas di meja, lalu conveyor membawanya ke selatan
    desk('meja_kemas', 4.4, 6.65),
    conveyor('conveyor', 4.65, 3.7, 3.0),

    # 5. Pengiriman: keluar lewat gerbang timur
    gate('gerbang_keluar', 4.88, 0.4, HIJAU),

    # Dock charging di dinding selatan, dekat koridor utama
    dock('dock_charging', -0.7, 0.0),
])

sdf = f"""<?xml version="1.0"?>
<!-- DIBUAT OTOMATIS oleh worlds/gen_gudang.py. Edit generatornya, bukan file ini. -->
<sdf version="1.8">
  <world name="gudang">
    <physics name="3ms" type="ignored">
      <max_step_size>0.003</max_step_size>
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
