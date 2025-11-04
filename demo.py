import asyncio
import math
import os
import sys

from telemetry.tcp import TCPTelemetryReceiver
from telemetry.udp import UDPTelemetryReceiver
from control import Controller


CMD_HOST = os.getenv("CMD_HOST", "127.0.0.1")
CMD_PORT = int(os.getenv("CMD_PORT", "5555"))
TEL_HOST = os.getenv("TEL_HOST", "0.0.0.0")
TEL_PORT = int(os.getenv("TEL_PORT", "5600"))
PROTO = os.getenv("PROTO", "tcp")

if sys.platform.startswith("win"):
    asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())


TRAJECTORY = [
    # before bridge
    {"action": "mov", "tar_dist": -2.5},
    {"action": "rot", "tar_ang": 60},
    {"action": "mov", "tar_dist": 7.5},
    {"action": "rot", "tar_ang": 80},
    {"action": "mov", "tar_dist": 4.25, "lidar_dist": 1},
    # bridge
    {"action": "rot", "tar_ang": -45},
    {"action": "mov", "tar_dist": 6.75, "max_speed_adj": 100},
    # after bridge
    {"action": "rot", "tar_ang": 80},
    {"action": "mov", "tar_dist": 4.5, "lidar_dist": 1},
    {"action": "rot", "tar_ang": -80},
    {"action": "mov", "tar_dist": 1.575},
    {"action": "rot", "tar_ang": -75},
    {"action": "mov", "tar_dist": 5, "max_speed_adj": 1000, "min_speed_adj": 1000},
]

MAX_INTEGRAL = 1.0
DT = 0.05

CONTROLLER_PARAMS = {
    "rot": {
        "max_vel": 10.0,
        "min_vel": 0.2,
        "kp": 1.25,
        "ki": 0.1,
        "kd": 0.5,
        "tolerance": 0.05,
    },
    "mov": {
        "max_vel": 15.0,
        "min_vel": 0.25,
        "kp": 0.4,
        "ki": 0.05,
        "kd": 0.2,
        "tolerance": 0.05,
    },
}


def get_vel(param_type, err, err_dot, err_int, trajectory):
    param = CONTROLLER_PARAMS[param_type]
    max_vel = trajectory.get("max_speed_adj", param["max_vel"])
    min_vel = trajectory.get("min_speed_adj", param["min_vel"])

    w = param["kp"] * err + param["ki"] * err_int + param["kd"] * err_dot
    w = max(-max_vel, min(max_vel, w))

    if abs(w) < min_vel:
        w = min_vel if w > 0 else -min_vel
    return w


def rot(controller, tar_ang, odom_th, prev_err=0.0, err_int=0.0):
    err = math.atan2(math.sin(tar_ang - odom_th), math.cos(tar_ang - odom_th))
    err_dot = (err - prev_err) / DT
    err_int += err * DT

    err_int = max(-MAX_INTEGRAL, min(MAX_INTEGRAL, err_int))

    if abs(err) < CONTROLLER_PARAMS["rot"]["tolerance"]:
        return True, err, err_int

    w = get_vel("rot", err, err_dot, err_int, {})
    controller.send(0.0, w)
    return False, err, err_int


def mov(controller, start_pos, telem, trajectory, prev_err=0.0, err_int=0.0):
    tar_dist = trajectory["tar_dist"]
    odom_x, odom_y, _ = telem.odometry

    dx = odom_x - start_pos[0]
    dy = odom_y - start_pos[1]
    traveled = math.sqrt(dx**2 + dy**2)
    remaining = tar_dist - (traveled if tar_dist >= 0 else -traveled)

    err_dot = (remaining - prev_err) / DT
    err_int += remaining * DT

    err_int = max(-MAX_INTEGRAL, min(MAX_INTEGRAL, err_int))

    if "lidar_dist" in trajectory:
        robot2wall_dist = trajectory["lidar_dist"]
        lidar_front_dist = telem.lidar[0]
        if lidar_front_dist <= robot2wall_dist:
            return True, lidar_front_dist, err_int
    else:
        if abs(remaining) < CONTROLLER_PARAMS["mov"]["tolerance"]:
            return True, remaining, err_int

    v = get_vel("mov", remaining, err_dot, err_int, trajectory)
    controller.send(v, 0.0)
    return False, remaining, err_int


def next_mov(cur_state, tar_pos, cur_pos=None, error=None):
    if cur_pos:
        error = tar_pos - cur_pos
    else:
        cur_pos = tar_pos - error
    print(
        f"[{cur_state}] executed with tar_pos({tar_pos:.3f}) cur_pos({cur_pos:.3f}) error({error:.3f})"
    )
    return "next_step", None


async def main(verbose=False):
    state = "next_step"
    controller = Controller(CMD_HOST, CMD_PORT)

    states = iter(TRAJECTORY)
    prev_rot_err = 0.0
    int_rot_err = 0.0
    prev_mov_err = 0.0
    int_mov_err = 0.0

    Receiver = UDPTelemetryReceiver if PROTO == "udp" else TCPTelemetryReceiver

    async with Receiver(TEL_HOST, TEL_PORT) as telemetry:
        async for telem in telemetry:
            if state == "next_step":
                try:
                    trajectory = next(states)
                    state = trajectory["action"]
                    tar_ang = None
                    start_pos = None
                except StopIteration:
                    print("[state] trajectory complete")
                    break

            odom_x, odom_y, odom_th = telem.odometry

            if trajectory["action"] == "rot" or trajectory["action"] == "mov":
                if tar_ang is None and "tar_ang" in trajectory:
                    tar_rad = math.radians(trajectory["tar_ang"])
                    tar_ang = odom_th + tar_rad
                    tar_ang = math.atan2(math.sin(tar_ang), math.cos(tar_ang))

            rot_done = True
            if tar_ang is not None:
                rot_done, prev_rot_err, int_rot_err = rot(
                    controller, tar_ang, odom_th, prev_rot_err, int_rot_err
                )

            mov_done = True
            if trajectory["action"] == "mov":
                if start_pos is None:
                    start_pos = (odom_x, odom_y)
                mov_done, prev_mov_err, int_mov_err = mov(
                    controller, start_pos, telem, trajectory, prev_mov_err, int_mov_err
                )

            if rot_done and (mov_done or trajectory["action"] == "rot"):
                state, start_pos = next_mov(
                    state,
                    trajectory.get("tar_dist", math.degrees(odom_th)),
                    error=prev_mov_err,
                )
                prev_rot_err = 0.0
                int_rot_err = 0.0
                prev_mov_err = 0.0
                int_mov_err = 0.0
                tar_ang = None
                start_pos = None

            if verbose:
                print(
                    f"[{state}] "
                    f"ODOM(x={odom_x:.3f},y={odom_y:.3f},θ={math.degrees(odom_th):.1f}°) "
                    f"LIDAR({', '.join(f'{part:.3f}' for part in telem.lidar)}) "
                    f"GYRO({', '.join(f'{part:.3f}' for part in telem.lidar)})"
                )

    await asyncio.sleep(0)
    print("[telemetry] done")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("[client] stop")
    except StopAsyncIteration:
        print("[telemetry] socket closed")
