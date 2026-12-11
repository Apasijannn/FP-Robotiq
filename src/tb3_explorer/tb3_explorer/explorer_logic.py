"""Logika explorer murni (tanpa ROS), supaya bisa diuji tanpa Gazebo.

State machine:
  FORWARD     -> jalan lurus, belum ada dinding di kanan.
  WALL_FOLLOW -> menyusuri dinding kanan dengan kontrol P (jaga jarak wall_distance).
  TURN        -> ada halangan di depan, putar di tempat ke sisi yang lebih lega.
  RECOVERY    -> terlalu lama TURN (terjebak di pojok), mundur sebentar lalu TURN lagi.
"""
import math
from dataclasses import dataclass

FORWARD = 'FORWARD'
WALL_FOLLOW = 'WALL_FOLLOW'
TURN = 'TURN'
RECOVERY = 'RECOVERY'


@dataclass
class Params:
    forward_speed: float = 0.22   # m/s
    turn_speed: float = 0.6       # rad/s
    safe_distance: float = 0.5    # m, halangan depan lebih dekat dari ini -> TURN
    wall_distance: float = 0.5    # m, jarak ideal ke dinding kanan
    wall_detect: float = 0.9      # m, dinding kanan dianggap ada kalau lebih dekat dari ini
    kp: float = 1.5               # gain kontrol P wall following
    turn_timeout: float = 6.0     # s, TURN lebih lama dari ini -> RECOVERY
    recovery_time: float = 1.5    # s, lama mundur saat RECOVERY


@dataclass
class Memory:
    state: str = FORWARD
    since: float = 0.0     # waktu masuk state sekarang (detik)
    turn_dir: float = 1.0  # +1 = kiri (CCW), -1 = kanan


def sector_min(ranges, angle_min, angle_increment, start_deg, end_deg, range_max=math.inf):
    """Jarak terdekat yang valid di sektor [start_deg, end_deg] (0 = depan, + = kiri).

    Tidak mengasumsikan 360 sinar; pakai angle_min/angle_increment dari LaserScan.
    Nilai 0, inf, NaN, atau > range_max dibuang (noise / di luar jangkauan).
    Kalau sektor kosong, kembalikan inf (artinya: lega).
    """
    best = math.inf
    for i, r in enumerate(ranges):
        if not (0.0 < r < range_max) or math.isnan(r):
            continue
        deg = math.degrees(angle_min + i * angle_increment)
        deg = (deg + 180.0) % 360.0 - 180.0  # normalisasi ke [-180, 180)
        if start_deg <= deg <= end_deg and r < best:
            best = r
    return best


def _clamp(v, limit):
    return max(-limit, min(limit, v))


def step(mem, now, front, left, right, p):
    """Satu langkah keputusan. Mengubah mem, mengembalikan (linear_x, angular_z)."""

    def enter(state):
        mem.state = state
        mem.since = now

    elapsed = now - mem.since

    if mem.state == RECOVERY:
        if elapsed < p.recovery_time:
            return -0.5 * p.forward_speed, 0.0
        enter(TURN)
        elapsed = 0.0

    if mem.state == TURN:
        if elapsed > p.turn_timeout:
            enter(RECOVERY)
            return -0.5 * p.forward_speed, 0.0
        if front < 1.5 * p.safe_distance:  # histeresis: putar sampai benar-benar lega
            return 0.0, mem.turn_dir * p.turn_speed
        enter(FORWARD)

    if front < p.safe_distance:
        mem.turn_dir = 1.0 if left >= right else -1.0  # ke sisi yang lebih lega
        enter(TURN)
        return 0.0, mem.turn_dir * p.turn_speed

    if right < p.wall_detect:
        if mem.state != WALL_FOLLOW:
            enter(WALL_FOLLOW)
        # Terlalu dekat dinding kanan (error > 0) -> belok kiri (angular +).
        error = p.wall_distance - right
        return p.forward_speed, _clamp(p.kp * error, p.turn_speed)

    if mem.state != FORWARD:
        enter(FORWARD)
    return p.forward_speed, 0.0
