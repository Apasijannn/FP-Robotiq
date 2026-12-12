"""Validator geometri untuk worlds/gudang.sdf (Pemilik: #2 World Generator & QA).

Jalankan:
    python3 worlds/validate_world.py

Memastikan aturan dasar agar world aman bagi LiDAR TurtleBot3 Waffle, SLAM, dan Nav2:
- Semua collision box/cylinder non-lantai memiliki tinggi puncak >= 0.30 m (LiDAR di ~0.17 m).
- Titik spawn (0.0, 0.0) bebas dari tabrakan dengan margin aman >= 0.45 m.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

MIN_OBSTACLE_TOP_Z = 0.30
SPAWN_CLEARANCE = 0.45
SKIP_MODELS = {'lantai'}


def _parse_pose(elem):
    if elem is None or not elem.text:
        return 0.0, 0.0, 0.0
    vals = [float(v) for v in elem.text.strip().split()]
    return vals[0], vals[1], vals[2]


def validate_sdf(sdf_path):
    """Validasi file SDF dan kembalikan daftar error (kosong = lolos)."""
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    world = root.find('world')
    if world is None:
        return ['Tag <world> tidak ditemukan di SDF']

    errors = []
    obstacle_count = 0

    for mdl in world.findall('model'):
        name = mdl.attrib.get('name', '<tanpa-nama>')
        if name in SKIP_MODELS:
            continue
        mx, my, mz = _parse_pose(mdl.find('pose'))
        collisions = mdl.findall('.//collision')
        if not collisions:
            continue  # marka lantai (visual saja)

        obstacle_count += 1
        max_top_z = 0.0
        for col in collisions:
            cx, cy, cz = _parse_pose(col.find('pose'))
            wx, wy, wz = mx + cx, my + cy, mz + cz
            geom = col.find('geometry')
            if geom is None:
                continue

            box = geom.find('box/size')
            cyl = geom.find('cylinder')
            if box is not None and box.text:
                sx, sy, sz = [float(v) for v in box.text.strip().split()]
                max_top_z = max(max_top_z, wz + sz / 2.0)
                # Jarak terdekat dari (0, 0) ke kotak axis-aligned
                dx = max(0.0, abs(wx) - sx / 2.0)
                dy = max(0.0, abs(wy) - sy / 2.0)
                dist = math.hypot(dx, dy)
                if dist < SPAWN_CLEARANCE:
                    errors.append(
                        f'{name}: terlalu dekat titik spawn (0,0), jarak={dist:.2f} m '
                        f'(< {SPAWN_CLEARANCE} m)')
            elif cyl is not None:
                r = float(cyl.findtext('radius', '0'))
                h = float(cyl.findtext('length', '0'))
                max_top_z = max(max_top_z, wz + h / 2.0)
                dist = math.hypot(wx, wy) - r
                if dist < SPAWN_CLEARANCE:
                    errors.append(
                        f'{name}: terlalu dekat titik spawn (0,0), jarak={dist:.2f} m '
                        f'(< {SPAWN_CLEARANCE} m)')

        if max_top_z < MIN_OBSTACLE_TOP_Z:
            errors.append(
                f'{name}: tinggi puncak {max_top_z:.2f} m < {MIN_OBSTACLE_TOP_Z} m '
                '(berisiko tidak terlihat LiDAR)')

    if obstacle_count == 0:
        errors.append('Tidak ada model halangan dengan collision di world')

    return errors


def main():
    default_sdf = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gudang.sdf')
    sdf_path = sys.argv[1] if len(sys.argv) > 1 else default_sdf
    errors = validate_sdf(sdf_path)
    if errors:
        print(f'GAGAL validasi {sdf_path}:')
        for e in errors:
            print(f'  - {e}')
        sys.exit(1)
    print(f'OK: {sdf_path} lolos validasi geometri.')


if __name__ == '__main__':
    main()
