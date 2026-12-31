#!/usr/bin/env python3
"""In-flight disturbance impulse test (hover + torque pulse + recovery stats).

Usage:
    rosrun our_ipc_cf2_support disturbance_test.py <outdir> [torque_Nm] [dur_s] [axis]
    axis: x | y | z (default x)
"""
import csv
import math
import os
import sys

import numpy as np
import rospy
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry

OUTDIR = sys.argv[1]
TORQUE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2
DUR    = float(sys.argv[3]) if len(sys.argv) > 3 else 0.15
AXIS   = sys.argv[4] if len(sys.argv) > 4 else "x"
AXIS_I = {"x": 0, "y": 1, "z": 2}[AXIS]
ANG_COL = 10 + AXIS_I
ANG_NAME = {"x": "roll", "y": "pitch", "z": "yaw"}[AXIS]
W_COL = 7 + AXIS_I

T_DIST = 3.0
T_END  = 8.0
RECOVER_THRESH = 0.5 * math.pi / 180.0

records = []
dist_log = []


def quat_to_euler(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def odom_cb(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    v = msg.twist.twist.linear
    w = msg.twist.twist.angular
    roll, pitch, yaw = quat_to_euler(q)
    records.append((msg.header.stamp.to_sec(), p.x, p.y, p.z,
                    v.x, v.y, v.z, w.x, w.y, w.z, roll, pitch, yaw))


def main():
    os.makedirs(OUTDIR, exist_ok=True)
    rospy.init_node("disturbance_test", anonymous=True)
    pub = rospy.Publisher(os.environ.get("OUR_IPC_WRENCH_TOPIC", "/so3_quadrotor/disturbance"), Wrench, queue_size=10)
    rospy.Subscriber(os.environ.get("OUR_IPC_ODOM_TOPIC", "/lidar_slam/odom"), Odometry, odom_cb)

    print(f"== Disturbance test: {TORQUE} N*m x {DUR} s (body {AXIS}, observe {ANG_NAME}) ==")

    t0 = rospy.Time.now()
    while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < T_DIST:
        rospy.sleep(0.02)

    m = Wrench()
    m.torque.x = TORQUE if AXIS == "x" else 0.0
    m.torque.y = TORQUE if AXIS == "y" else 0.0
    m.torque.z = TORQUE if AXIS == "z" else 0.0
    pub.publish(m)
    dist_log.append((rospy.Time.now().to_sec(), TORQUE))
    t_pulse = (rospy.Time.now() - t0).to_sec()

    rospy.sleep(DUR)
    pub.publish(Wrench())
    dist_log.append((rospy.Time.now().to_sec(), 0.0))
    t_pulse_end = (rospy.Time.now() - t0).to_sec()

    while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < T_END:
        rospy.sleep(0.02)

    arr = np.array(records)
    t = arr[:, 0] - arr[0, 0]

    pre = (t > t_pulse - 0.5) & (t < t_pulse - 0.05)
    x0 = np.mean(arr[pre, 1])
    y0 = np.mean(arr[pre, 2])
    print(f"Pre-disturbance hover baseline: ({x0:+.4f}, {y0:+.4f}) m")

    ang = arr[:, ANG_COL]
    i_pk = int(np.argmax(np.abs(ang)))
    t_pk = t[i_pk]
    peak = ang[i_pk]
    w_pk = np.max(np.abs(arr[:, W_COL]))
    print(f"Peak {ANG_NAME} = {peak:+.4f} rad ({math.degrees(abs(peak)):.2f} deg, t={t_pk:.2f} s)")
    print(f"Peak omega_{AXIS} = {w_pk:.4f} rad/s")

    post = t > t_pulse_end
    t_rec = float("nan")
    for i in np.where(post)[0]:
        if abs(ang[i]) < RECOVER_THRESH:
            win = (t > t[i]) & (t < t[i] + 0.5)
            if np.all(np.abs(ang[win]) < RECOVER_THRESH) and np.sum(win) > 3:
                t_rec = t[i] - t_pulse_end
                break
    if math.isnan(t_rec):
        print("Recovery time: did not recover within 0.5 deg (>%.1f s)" % (T_END - t_pulse_end))
    else:
        print(f"Recovery time (|{ANG_NAME}|<0.5 deg sustained): {t_rec:.2f} s")

    drift = np.sqrt((arr[:, 1] - x0) ** 2 + (arr[:, 2] - y0) ** 2)
    print(f"Max position drift = {np.max(drift):.4f} m (end = {drift[-1]:.4f} m)")

    with open(f"{OUTDIR}/odom_log.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "vx", "vy", "vz", "wx", "wy", "wz", "roll", "pitch", "yaw"])
        w.writerows(records)
    with open(f"{OUTDIR}/dist_log.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "torque"])
        w.writerows(dist_log)

    print("[result] peak_deg=%.2f t_rec_s=%s drift_m=%.4f"
          % (math.degrees(abs(peak)),
             ("%.2f" % t_rec) if not math.isnan(t_rec) else ">%.1f" % (T_END - t_pulse_end),
             float(np.max(drift))))


if __name__ == "__main__":
    main()
