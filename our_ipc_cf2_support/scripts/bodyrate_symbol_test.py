#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""模式二（bodyrate）无桨符号/单位标定 —— cflib 直发官方 legacy RPYT。

不依赖 ROS / crazyswarm server（radio 独占，先关掉 cfclient 与任何占 radio 的进程）。
用法：
    python3 bodyrate_symbol_test.py [--uri radio://0/80/2M/E7E7E7E702]
                                    [--thrust 0.12] [--rate 15] [--duration 2.5]

序列：thrust-only → ±roll → ±pitch → ±yaw（每段后 1 s 零角速度、保持推力），最后 stop setpoint。
拆桨时只能观察电机是否同步/差速响应和固件参数状态；没有螺旋桨气动力，不能用机体位移
判定实际滚转、俯仰或偏航方向。实际轴符号要在装桨后的固定或低高度受控试验中确认。

安全要求：**必须拆桨**、飞机固定或手持稳、周围清空、电池接好、可随时拔电。
thrust 上限强制 0.25（无桨空转保护）。

输入判据（IPC 实际使用 /mocap/odom 的 FLU 机体系，详见 docs/ipc_cf2_bodyrate_mode2.md）：
    +roll/+pitch/+yaw 会分别产生对应轴的差速请求；无桨时只检查通道和电机响应。
任一轴在装桨受控试验中反向 → 只在 crazyswarm_server.cpp::cmdBodyrateSetpoint 给对应轴乘 -1。
"""
import argparse
import math
import sys
import time

import cflib.crtp
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

SEND_RATE = 20.0      # Hz，低于固件 setpoint 超时频率
RAW_MAX = 60000

def normalized_to_raw(thrust):
    """Match the server's default F~raw^2 mapping for normalized thrust."""
    return int(round(RAW_MAX * math.sqrt(max(0.0, min(1.0, thrust)))))


def send_rate_setpoint(cf, rr, rp, ry, raw_thrust):
    """FLU deg/s -> legacy wire (+roll, -pitch, -yaw), like the C++ server.

    cflib.send_setpoint already negates pitch. Only yaw is negated here.
    """
    cf.commander.send_setpoint(float(rr), float(rp), -float(ry), raw_thrust)


def run_phase(cf, name, rr, rp, ry, thrust, duration):
    print("[phase] %-10s rate=(%+.1f,%+.1f,%+.1f) deg/s  thrust=%.2f  (%.1fs)"
          % (name, rr, rp, ry, thrust, duration))
    raw_thrust = normalized_to_raw(thrust)
    t0 = time.time()
    while time.time() - t0 < duration:
        send_rate_setpoint(cf, rr, rp, ry, raw_thrust)
        time.sleep(1.0 / SEND_RATE)


def main():
    ap = argparse.ArgumentParser(description="bodyrate no-prop symbol test")
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E702')
    ap.add_argument('--thrust', type=float, default=0.12, help='0..0.25')
    ap.add_argument('--rate', type=float, default=15.0, help='deg/s')
    ap.add_argument('--duration', type=float, default=2.5, help='s per phase')
    args = ap.parse_args()

    if not 0.0 < args.thrust <= 0.25:
        print("拒绝：无桨标定要求 0 < thrust <= 0.25（当前 %.2f）" % args.thrust)
        sys.exit(1)

    print(__doc__)
    print("3 秒后开始：确认已拆桨 / 飞机固定 / 周围清空 / 可随时断电 ...")
    time.sleep(3.0)

    cflib.crtp.init_drivers()
    scf = None
    for attempt in range(1, 4):
        try:
            scf = SyncCrazyflie(args.uri)
            scf.open_link()
            break
        except Exception as exc:  # noqa: BLE001
            print("连接尝试 %d/3 失败：%s" % (attempt, exc))
            time.sleep(3.0)
            scf = None
    if scf is None:
        print("无法连接 Crazyflie。排查顺序：")
        print("  ① CF 是否上电且 LED 正常（刚刷写完：先拔插电池重新上电）；")
        print("  ② 拔插 crazyradio 清除刷写后的残留状态；")
        print("  ③ 关闭 cfclient / CF server / cfloader 等占用 radio 的进程；")
        print("  ④ 仍失败 → 先用 cfclient 手动连一次验证链路。")
        sys.exit(2)
    try:
        cf = scf.cf
        for name, value in (
            ('flightmode.stabModeRoll', 0),
            ('flightmode.stabModePitch', 0),
            ('flightmode.stabModeYaw', 0),
            ('stabilizer.controller', 1),
        ):
            try:
                cf.param.set_value(name, value)
            except Exception as exc:                # noqa: BLE001
                print("参数设置失败 %s：%s" % (name, exc))
                raise
        try:
            cf.platform.send_arming_request(True)
        except Exception as exc:                    # noqa: BLE001
            print("arming request 忽略：%s" % exc)
        time.sleep(0.5)

        run_phase(cf, "zero-unlock", 0.0, 0.0, 0.0, 0.0, 0.5)
        u, r, d = args.thrust, args.rate, args.duration
        seq = [
            ("thrust-only", 0.0, 0.0, 0.0),
            ("+roll", +r, 0.0, 0.0), ("-roll", -r, 0.0, 0.0),
            ("+pitch", 0.0, +r, 0.0), ("-pitch", 0.0, -r, 0.0),
            ("+yaw", 0.0, 0.0, +r), ("-yaw", 0.0, 0.0, -r),
        ]
        for name, rr, rp, ry in seq:
            run_phase(cf, name, rr, rp, ry, u, d)
            run_phase(cf, "neutral", 0.0, 0.0, 0.0, u, min(1.0, d))

        run_phase(cf, "zero", 0.0, 0.0, 0.0, 0.0, 0.5)
        cf.commander.send_stop_setpoint()
        print("已发 stop setpoint，电机应停。")
        print("→ 无桨结果只记录通道/电机响应；装桨受控试验后再把各轴实际方向填入 docs/ipc_cf2_bodyrate_mode2.md；")
        print("  任一轴反向则改 crazyswarm_server.cpp::cmdBodyrateSetpoint（单点）。")
    finally:
        try:
            scf.cf.commander.send_stop_setpoint()
        except Exception:  # noqa: BLE001
            pass
        try:
            scf.close_link()
        except Exception:  # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
