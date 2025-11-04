from dataclasses import dataclass
import struct


@dataclass
class Telemetry:
    odometry: tuple
    velocity: tuple
    angular_velocity: tuple
    lidar: list
    gps: tuple


def parse_telemetry(data: bytes):
    if not data or not data.startswith(b"WBTG"):
        return None

    # --- Одометрия, скорости, гироскоп ---
    header_size = 4 + 9 * 4
    odom_vals = struct.unpack("<9f", data[4:header_size])
    odom_x, odom_y, odom_th, vx, vy, vth, wx, wy, wz = odom_vals

    # --- Лидар ---
    n = struct.unpack("<I", data[header_size : header_size + 4])[0]
    ranges = []
    if n > 0:
        start = header_size + 4
        end = start + 4 * n
        ranges = list(struct.unpack(f"<{n}f", data[start:end]))

    # --- Ключевые лучи лидара ---
    if ranges:
        mid_idx = n // 2
        right_idx = int(n * 3 / 4)
        left_idx = int(n * 1 / 4)
        front_dist = ranges[mid_idx]
        right_dist = ranges[right_idx]
        left_dist = ranges[left_idx]
    else:
        front_dist = right_dist = left_dist = float("inf")

    # --- GPS (если есть) ---
    gps_x = gps_y = None
    if len(data) >= header_size + 4 + n * 4 + 8:
        try:
            gps_x, gps_y = struct.unpack(
                "<2f", data[header_size + 4 + n * 4 : header_size + 4 + n * 4 + 8]
            )
        except Exception:
            gps_x = gps_y = None

    # Вернуть все
    return Telemetry(
        odometry=(odom_x, odom_y, odom_th),
        velocity=(vx, vy, vth),
        angular_velocity=(wx, wy, wz),
        lidar=(front_dist, left_dist, right_dist),
        gps=(gps_x, gps_y),
    )
