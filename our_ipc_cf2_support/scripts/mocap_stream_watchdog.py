#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""盯住动捕话题是否"静默停发"，停发立刻响铃报警。

为什么需要
----------
`mocap_node` 只在"有新帧 **且** 刚体被跟踪"时才发布：

* `mocap_node.cpp` 主循环里比较 `frame.frameNumber`，不变就不发；
* `rigid_body_publisher.cpp` 在 `!body.hasValidData()`（即 `isTrackingValid == false`）
  时直接 `return`。

所以动捕一旦丢跟踪、或 Nokov SDK 不再推帧，**节点不退出、rosout 也不打任何错误**，
表现得和"一切正常"完全一样，只有话题彻底安静。10-22 两次 7 姿态采集就是这样白摆
了几分钟姿态（291.3 s / 355.9 s 静默，操作者以为还在录）。这个脚本就是把这个
"看不见的故障"变成响铃 + 明确提示。

用法
----
    rosrun our_ipc_cf2_support mocap_stream_watchdog.py                  # 默认 /mocap/odom
    rosrun our_ipc_cf2_support mocap_stream_watchdog.py /cf2/imu_diag \
        --type crazyswarm/GenericLogData --rate-warn 8

输出
----
    [ OK ] /mocap/odom 100.1 Hz  last=0.01s  t=30.0 s     ← 周期心跳
    [!!] 静默 1.2 s @ t=356.1 s —— 立刻停手，先救动捕！   ← 响铃
    [ OK ] 恢复：断流 8.4 s（t=356.1–364.5 s）

退出码：0 = 全程无 ≥timeout 的静默；1 = 出现静默。
"""

from __future__ import print_function

import argparse
import collections
import sys
import time

import rospy


def _msg_class(type_str):
    """把 'nav_msgs/Odometry' 解析成消息类。"""
    try:
        pkg, cls = type_str.split('/')
    except ValueError:
        raise SystemExit('[ BAD ] --type 需要写成 pkg/Msg，例如 nav_msgs/Odometry')
    try:
        mod = __import__(pkg + '.msg', fromlist=[cls])
        return getattr(mod, cls)
    except Exception as exc:  # noqa: BLE001 - 报错信息比栈更有用
        raise SystemExit('[ BAD ] 无法解析消息类型 %s：%s' % (type_str, exc))


def main():
    ap = argparse.ArgumentParser(
        description='监控话题是否静默停发（动捕丢跟踪/断流时不会报错）')
    ap.add_argument('topic', nargs='?', default='/mocap/odom',
                    help='要监控的话题（默认 /mocap/odom）')
    ap.add_argument('--type', default='nav_msgs/Odometry',
                    help='话题类型（默认 nav_msgs/Odometry）')
    ap.add_argument('--timeout', type=float, default=1.0,
                    help='超过这么多秒没有消息就报警（默认 1.0）')
    ap.add_argument('--rate-warn', type=float, default=80.0,
                    help='低于这个频率在心跳行打 WARN（默认 80 Hz）')
    ap.add_argument('--rate-window', type=float, default=5.0,
                    help='测速滑动窗口秒数（默认 5.0）')
    ap.add_argument('--heartbeat', type=float, default=10.0,
                    help='心跳打印间隔秒数（默认 10.0）')
    args = ap.parse_args()

    msg_cls = _msg_class(args.type)
    rospy.init_node('mocap_stream_watchdog', anonymous=True)

    state = {'last': None, 'count': 0}

    def _on_msg(_msg):
        state['last'] = time.time()
        state['count'] += 1

    rospy.Subscriber(args.topic, msg_cls, _on_msg, queue_size=1)

    t_begin = time.time()
    next_hb = t_begin + args.heartbeat
    window = collections.deque()
    stalls = []
    stall_start = None
    last_alert = 0.0
    warned_empty = False

    print('[ .. ] 开始监控 %s（%s），静默门限 %.1f s'
          % (args.topic, args.type, args.timeout))

    try:
        while not rospy.is_shutdown():
            now = time.time()
            last = state['last']

            if last is None:
                if not warned_empty and now - t_begin > 2.0:
                    print('[ .. ] 还没收到消息：确认 master / 话题名 / 动捕是否在跑')
                    warned_empty = True
                time.sleep(0.1)
                continue

            age = now - last
            if age > args.timeout:
                if stall_start is None:
                    stall_start = last
                    last_alert = now
                    print('\a[!!] 静默 %.1f s @ t=%.1f s —— 立刻停手，先救动捕！'
                          % (age, last - t_begin))
                elif now - last_alert > 5.0:
                    last_alert = now
                    print('\a[!!] 仍在静默 %.1f s' % age)
            elif stall_start is not None:
                stalls.append((stall_start - t_begin, last - t_begin,
                               last - stall_start))
                print('[ OK ] 恢复：断流 %.1f s（t=%.1f–%.1f s）'
                      % (last - stall_start, stall_start - t_begin,
                         last - t_begin))
                stall_start = None

            window.append((now, state['count']))
            while len(window) > 2 and now - window[0][0] > args.rate_window:
                window.popleft()
            if now >= next_hb:
                next_hb = now + args.heartbeat
                span = window[-1][0] - window[0][0]
                rate = ((window[-1][1] - window[0][1]) / span) if span > 0.5 else float('nan')
                tag = ' OK ' if rate >= args.rate_warn else 'WARN'
                print('[%s] %s %.1f Hz  last=%.2fs  t=%.1f s'
                      % (tag, args.topic, rate, age, now - t_begin))

            time.sleep(0.1)
    except KeyboardInterrupt:
        pass

    total = time.time() - t_begin
    if stall_start is not None:
        stalls.append((stall_start - t_begin, total, total + t_begin - stall_start))

    print()
    if not stalls:
        print('[ OK ] 全程无 >= %.1f s 静默（总时长 %.0f s）' % (args.timeout, total))
        return 0

    print('[!!] 共 %d 次静默，最长 %.1f s：'
          % (len(stalls), max(s[2] for s in stalls)))
    for i, (a, b, d) in enumerate(stalls, 1):
        print('     #%d  t=%.1f–%.1f s  时长 %.1f s' % (i, a, b, d))
    print('     → 这份包不能直接用于 7 姿态拟合；先查动捕（刚体是否仍被跟踪）再重录。')
    return 1


if __name__ == '__main__':
    sys.exit(main())
