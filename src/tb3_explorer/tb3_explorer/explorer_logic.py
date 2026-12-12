"""Logika state machine explorer murni (Pemilik: #4 Exploration State Machine).

State machine:
  FORWARD     -> jalan lurus, belum ada dinding di kanan.
  WALL_FOLLOW -> menyusuri dinding kanan dengan kontrol P (jaga jarak wall_distance).
  TURN        -> ada halangan di depan, putar di tempat ke sisi yang lebih lega.
  RECOVERY    -> terlalu lama TURN (terjebak di pojok), mundur sebentar lalu TURN lagi.
"""
import math
from dataclasses import dataclass

from tb3_explorer.lidar_perception import sector_min  # noqa: F401 (re-export)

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
    recoveries: int = 0    # jumlah kejadian RECOVERY (untuk telemetri)


def _clamp(v, limit):
    return max(-limit, min(limit, v))


def step(mem, now, front, left, right, p, rear=math.inf):
    """Satu langkah keputusan. Mengubah mem, mengembalikan (linear_x, angular_z)."""

    def enter(state):
        mem.state = state
        mem.since = now

    elapsed = now - mem.since

    if mem.state == RECOVERY:
        if elapsed < p.recovery_time:
            # Jika belakang terhalang dekat, berhenti mundur lebih cepat dan langsung putar.
            if rear < 0.35:
                mem.turn_dir = -mem.turn_dir
                enter(TURN)
                elapsed = 0.0
            else:
                return -0.5 * p.forward_speed, 0.0
        else:
            # Balik arah putar setelah mundur supaya tidak terjebak di loop yang sama.
            mem.turn_dir = -mem.turn_dir
            enter(TURN)
            elapsed = 0.0

    if mem.state == TURN:
        if elapsed > p.turn_timeout:
            mem.recoveries += 1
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
        ang = _clamp(p.kp * error, p.turn_speed)
        # Perlambat laju maju saat koreksi belok cukup tajam agar lebih stabil.
        speed_scale = max(0.5, 1.0 - 0.5 * abs(ang) / max(p.turn_speed, 1e-6))
        return p.forward_speed * speed_scale, ang

    if mem.state != FORWARD:
        enter(FORWARD)
    return p.forward_speed, 0.0
