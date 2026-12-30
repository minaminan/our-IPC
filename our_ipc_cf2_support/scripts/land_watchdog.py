#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实飞“自动降落原因”看门狗：持续记录会导致 bridge 保护性降落的所有信号。

用法（起飞前就在**独立终端**启动，一直开着）：
    rosrun our_ipc_cf2_support land_watchdog.py

它监视并实时打印：
  * /ego_crazyswarm_bridge/state   状态机迁移（任何进入 LANDING 的路径都会标出）
  * /ego_crazyswarm_bridge/status  JSON 状态（解析出 reason / *_valid / *_age 字段）
  * /planning/pos_cmd              IPC 指令流：id 变化、**断流**（>0.5 s 无消息）
  * /ego_crazyswarm_bridge/deadman deadman 心跳：**断流**是最常见的自动降落原因

输出示例：
    [  12.3s] STATE IDLE -> WAITING_FOR_TRAJECTORY
    [  14.0s] STATE WAITING_FOR_TRAJECTORY -> TRACKING
    [  15.2s] CMD   id 1 -> 2
    [  19.8s] !! DEADMAN 断流 0.31 s（bridge deadman_timeout=0.30 s）
    [  20.1s] !! STATE TRACKING -> HOLDING
    [  21.1s] !! STATE HOLDING -> LAND_REQUESTED   <== 自动降落触发
    [  21.1s] STATUS reason=deadman heartbeat timeout

**注意**（2026-09-17 更新）：现在 deadman 由 `cf2_flight_stack.launch` 作为常驻节点
（`deadman_pub`）一并拉起，本脚本也随之并入全栈。飞行中 Ctrl-C 该 launch 终端 =
同时停掉 deadman 与 bridge → ~1.3 s 内 HOLD 并自动降落 —— 这是实飞中最常见的
“莫名其妙自动降落”原因，**起飞后不要碰全栈终端**。

（2026-09-18）地面 IDLE 阶段不再把“低于围栏下限”标成告警（只打印数值）；
STATUS 只在字段变化时打印、ALT 在地面降到 5 s 一次，避免刷屏。
"""
import json
import math
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from quadrotor_msgs.msg import PositionCommand

T0 = time.time()
_lock = threading.Lock()

_state = None
_state_t = 0.0
_cmd_id = None
_cmd_t = 0.0
_cmd_count = 0
_cmd_xyz = None       # /planning/pos_cmd 指令位置
_odom_xyz = None      # /mocap/odom 实测位置
_odom_t = 0.0
_deadman_t = 0.0
_deadman_count = 0
_status = None
_events = []          # 最近事件，用于降落时回溯

# 高度门槛（与 cf2_bridge_live.yaml / param 一致）
MIN_TRACKING_ALT = 0.30   # bridge minimum_tracking_altitude
GEOFENCE_MIN_Z = 0.20     # bridge geofence_min[2]
JUMP_LIMIT = 0.35         # bridge maximum_command_jump（超了会 HOLD 并且不会回 TRACKING）
_low_alt_warned = False
_cmd_prev_xyz = None
_max_jump = 0.0
_jump_warned = False

LANDING_STATES = ('LAND_REQUESTED', 'LANDING', 'TOUCHDOWN', 'TOUCHDOWN_UNVERIFIED')
DANGER_STATES = ('HOLDING',) + LANDING_STATES

# bridge 只在“已接管 / 准备接管”阶段检查“实际位置必须在围栏内”；
# IDLE（地面待命）时 z < 0.20 是正常的（指南 §5.3）——不要标成“会强制降落”。
ENFORCED_STATES = ('WAITING_FOR_TRAJECTORY', 'TRACKING', 'HOLDING')


def _log(msg):
    line = '[%6.1fs] %s' % (time.time() - T0, msg)
    print(line)
    _events.append(line)
    if len(_events) > 200:
        del _events[:100]


def state_cb(msg):
    global _state, _state_t
    val = msg.data.strip()
    with _lock:
        old, _state, _state_t = _state, val, time.time()
    if old is None:
        _log('STATE 初始 = %s' % val)
        return
    if old != val:
        tag = ''
        if val in DANGER_STATES:
            tag = '   <== 危险状态'
        if val in LANDING_STATES:
            tag = '   <== 自动降落触发'
        _log('STATE %s -> %s%s' % (old, val, tag))


_last_status_brief = None


def status_cb(msg):
    global _status, _last_status_brief
    raw = msg.data
    try:
        data = json.loads(raw)
    except ValueError:
        data = None
    with _lock:
        _status = data
    if data is None:
        return
    # 只打印可能解释“为什么降落”的字段变化（内容没变就不刷屏；心跳看 5 s 摘要行）
    keys = ('state', 'reason', 'detail', 'holding', 'command_valid', 'deadman_valid',
            'odom_valid', 'crazyswarm_log_valid', 'crazyswarm_tf_valid',
            'active_flight_envelope_valid')
    brief = {k: data[k] for k in keys if k in data}
    if not brief:
        return
    text = json.dumps(brief, ensure_ascii=False)
    with _lock:
        changed = text != _last_status_brief
        _last_status_brief = text
    if changed:
        _log('STATUS %s' % text)


def cmd_cb(msg):
    global _cmd_id, _cmd_t, _cmd_count, _cmd_xyz, _cmd_prev_xyz, _max_jump, _jump_warned
    now = time.time()
    new = (msg.position.x, msg.position.y, msg.position.z)
    with _lock:
        old = _cmd_id
        prev = _cmd_prev_xyz
        _cmd_id, _cmd_t = msg.trajectory_id, now
        _cmd_count += 1
        _cmd_xyz = new
        _cmd_prev_xyz = new
    # 逐 tick 跳变：bridge 的 maximum_command_jump 就是拿这个量判定，
    # 它是“换目标/重规划时前视向量突变”的唯一可观测指标。
    if prev is not None:
        jump = math.sqrt(sum((new[i] - prev[i]) ** 2 for i in range(3)))
        with _lock:
            if jump > _max_jump:
                _max_jump = jump
        if jump > JUMP_LIMIT * 0.6 and not _jump_warned:
            _jump_warned = True
            _log('!! 指令位置逐 tick 跳变 %.3f m（bridge 上限 %.2f，超了会 HOLD 且不会回 TRACKING，1 s 后自动降落）'
                 % (jump, JUMP_LIMIT))
        elif jump < 0.05 and _jump_warned:
            _jump_warned = False
    if old is None:
        _log('CMD  首帧 id=%d' % msg.trajectory_id)
    elif old != msg.trajectory_id:
        _log('CMD  id %d -> %d' % (old, msg.trajectory_id))


def odom_cb(msg):
    global _odom_xyz, _odom_t
    p = msg.pose.pose.position
    with _lock:
        _odom_xyz = (p.x, p.y, p.z)
        _odom_t = time.time()


def _alt_line():
    """打印 实测高度 / 指令高度 —— 定位“掉高度导致围栏降落”的关键证据。

    只有 bridge 真正执行包线检查的状态（ENFORCED_STATES）才标注“会强制降落”；
    IDLE（地面待命）时 z < 0.20 是正常的，只打印数值、不报警。
    """
    with _lock:
        od = _odom_xyz
        cm = _cmd_xyz
        state = _state
    if od is None:
        return 'ALT  等待 /mocap/odom ...'
    line = 'ALT  odom z=%+7.3f' % od[2]
    if cm is not None:
        line += '   pos_cmd z=%+7.3f   Δ=%+6.3f' % (cm[2], cm[2] - od[2])
    line += '   odom=(%+6.2f, %+6.2f)' % (od[0], od[1])
    if state in ENFORCED_STATES:
        if od[2] < GEOFENCE_MIN_Z:
            line += '   !! 低于围栏下限 %.2f -> bridge 会强制降落' % GEOFENCE_MIN_Z
        elif od[2] < MIN_TRACKING_ALT:
            line += '   !! 低于 minimum_tracking_altitude %.2f（接管会被拒 / 已在下沉）' % MIN_TRACKING_ALT
    return line


def deadman_cb(_msg):
    global _deadman_t, _deadman_count
    with _lock:
        _deadman_t = time.time()
        _deadman_count += 1


def main():
    rospy.init_node('our_ipc_land_watchdog', anonymous=True)

    subs = [
        rospy.Subscriber('/ego_crazyswarm_bridge/state', String, state_cb, queue_size=50),
        rospy.Subscriber('/ego_crazyswarm_bridge/status', String, status_cb, queue_size=50),
        rospy.Subscriber('/planning/pos_cmd', PositionCommand, cmd_cb, queue_size=50),
        rospy.Subscriber('/mocap/odom', Odometry, odom_cb, queue_size=50),
        rospy.Subscriber('/ego_crazyswarm_bridge/deadman', Bool, deadman_cb, queue_size=50),
    ]
    print(__doc__)
    rospy.sleep(2.0)

    # 连接自检：哪个话题没订阅上，直接提示类型不匹配
    for s in subs:
        if s.get_num_connections() == 0:
            _log('!! 话题 %s 无发布者或类型不匹配（%s）' % (s.resolved_name, s.data_class.__name__))

    deadman_warned = False
    cmd_warned = False
    last_summary = 0.0
    last_alt = 0.0

    while not rospy.is_shutdown():
        now = time.time()
        with _lock:
            state, cmd_t, deadman_t, n_cmd, n_dm = _state, _cmd_t, _deadman_t, _cmd_count, _deadman_count

        # 高度行：飞行/降落期 1 Hz；地面 IDLE 降到 5 s 一次，避免刷屏
        alt_period = 5.0 if state in (None, 'IDLE') else 1.0
        if now - last_alt >= alt_period:
            last_alt = now
            _log(_alt_line())

        # deadman 断流（bridge deadman_timeout = 0.30 s）
        if deadman_t > 0:
            gap = now - deadman_t
            if gap > 0.30 and not deadman_warned:
                _log('!! DEADMAN 断流 %.2f s（bridge deadman_timeout=0.30 s）' % gap)
                deadman_warned = True
            elif gap < 0.10 and deadman_warned:
                _log('   DEADMAN 恢复')
                deadman_warned = False

        # 指令断流（bridge command_timeout = 0.25 s）
        if cmd_t > 0:
            gap = now - cmd_t
            if gap > 0.25 and not cmd_warned:
                _log('!! pos_cmd 断流 %.2f s（bridge command_timeout=0.25 s）' % gap)
                cmd_warned = True
            elif gap < 0.10 and cmd_warned:
                _log('   pos_cmd 恢复')
                cmd_warned = False

        # 每 5 s 一行心跳摘要
        if now - last_summary >= 5.0:
            last_summary = now
            dm_hz = n_dm / (now - T0) if now > T0 else 0.0
            cmd_hz = n_cmd / (now - T0) if now > T0 else 0.0
            with _lock:
                mx = _max_jump
            _log('摘要 state=%-24s cmd_id=%-4s cmd≈%4.1f Hz  deadman≈%4.1f Hz  max_jump=%.3f m'
                 % (state, cmd_id_str(), cmd_hz, dm_hz, mx))

        # 进入危险状态就回溯最近事件
        if state in DANGER_STATES:
            _log('===== 进入 %s，最近事件回溯 =====' % state)
            for e in _events[-12:]:
                print(e)
            time.sleep(1.0)
        rospy.sleep(0.1)


def cmd_id_str():
    with _lock:
        return str(_cmd_id)


if __name__ == '__main__':
    main()
