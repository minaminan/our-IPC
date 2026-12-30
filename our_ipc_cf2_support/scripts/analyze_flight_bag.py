#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""飞行事后取证：从 rosbag 还原“到目标后不悬停 / 飞走 / 撞墙”的因果链。

用法：
    rosrun our_ipc_cf2_support analyze_flight_bag.py ~/flight_0912_1830.bag
    rosrun our_ipc_cf2_support analyze_flight_bag.py bag1.bag bag2.bag     # 多个也行

读的话题（就是 flight_guide §7.0 终端 F2 记的那套，缺哪个就跳过哪项）：
    /goal /planning/pos_cmd /mocap/odom /ego_crazyswarm_bridge/state /rosout
    /astar/path（可选，只看有无） /tf（可选，只看有无）

打印 5 段：
  [1] /goal 与 trajectory_id 时间线
  [2] odom 位置跳变（动捕丢/误匹配、或 /mocap/odom 上有别的发布者的特征）
  [3] 指令 vs 实测：|cmd-odom|、指令速度、实测速度、到目标距离（最后 20 s 逐秒）
  [4] bridge 状态迁移
  [5] /rosout 里的 IPC/MPC 关键日志
最后给出“最可能原因”的判读表（命中哪一条由你来对照）。

判读速查（详见 flight_guide §9）：
  * [1] 到点之后又出现新 /goal        -> 新目标/误触 3D Goal（RViz 左键即发 /goal）
  * [1] 到点后 trajectory_id 不变，
    [3] 却仍有 |cmd_v| > 0.1          -> 到点未转悬停（补丁十的 goal_reach_dis 未生效/需重编）
  * [2] 有 >0.05 m 单帧跳变            -> 动捕丢刚体 / /mocap/odom 有多个发布者（台架残留）
  * [5] 有 Primal Infeasible 刷屏      -> MPC 无解，旧二进制会回放开环旧解 → 飞走（补丁九）
  * [3] |cmd-odom| 长期 >0.3 m         -> 指令与实测脱节（低层/bridge 或坐标系不一致）
"""
import bisect
import math
import sys

try:
    import rosbag
except ImportError:
    print('!! 需要 rosbag python 包（属于 ROS 自带）：先 source /opt/ros/noetic/setup.bash')
    sys.exit(1)

JUMP_TH = 0.05          # 单帧位置跳变阈值 (m)：100 Hz 下正常 ≤5 mm
CMD_V_TH = 0.10         # “还在发运动指令”的判据 (m/s)
ARRIVE_TH = 0.20        # 到点判定半径 (m)，与 param_cf2.yaml 的 goal_reach_dis 一致
TAIL_SEC = 20.0

KEY_LOGS = ('goal reached', 'No path', 'in point in obstacle', 'UAV is out sfc',
            'cleared stale path', 'switch to HOLD', 'Primal Infeasible', 'Change start goal',
            'Change end goal', 'is outside the A* map')


def _t(header_stamp, bag_time):
    secs = header_stamp.secs + header_stamp.nsecs * 1e-9
    return secs if secs > 0 else bag_time.to_sec()


def read(path):
    d = {'goal': [], 'cmd': [], 'odom': [], 'state': [], 'rosout': [], 'has': {}}
    try:
        bag = rosbag.Bag(path)
    except Exception as e:                                   # noqa: BLE001
        print('!! 打不开 %s: %s' % (path, e))
        return None
    info = bag.get_type_and_topic_info().topics
    for k in ('goal', 'cmd', 'odom', 'state', 'rosout'):
        d['has'][k] = False
    for topic, msg, t in bag.read_messages():
        ts = t.to_sec()
        if topic == '/goal':
            p = msg.pose.position
            d['goal'].append((ts, p.x, p.y, p.z, msg.header.frame_id))
            d['has']['goal'] = True
        elif topic == '/planning/pos_cmd':
            p, v = msg.position, msg.velocity
            d['cmd'].append((ts, p.x, p.y, p.z, v.x, v.y, v.z,
                             msg.trajectory_id, msg.trajectory_flag))
            d['has']['cmd'] = True
        elif topic == '/mocap/odom':
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            d['odom'].append((ts, p.x, p.y, p.z, v.x, v.y, v.z))
            d['has']['odom'] = True
        elif topic == '/ego_crazyswarm_bridge/state':
            d['state'].append((ts, msg.data))
            d['has']['state'] = True
        elif topic == '/rosout':
            if 'ipc' in msg.name or 'MPC' in msg.msg or 'Goal' in msg.msg or '[SFC]' in msg.msg \
                    or '[ODOM]' in msg.msg or '[Goal]' in msg.msg:
                d['rosout'].append((ts, msg.name, msg.level, msg.msg))
                d['has']['rosout'] = True
        d['has']['astar_path'] = d['has'].get('astar_path', False) or topic == '/astar/path'
    d['dur'] = (bag.get_end_time() - bag.get_start_time())
    bag.close()
    return d


def sec1_template(d):
    print('\n[1] /goal 与 trajectory_id 时间线')
    if not d['has']['goal']:
        print('    × 没有 /goal（这次没走目标流程？或 bag 没记 /goal）')
    for i, (ts, x, y, z, fr) in enumerate(d['goal']):
        print('    goal #%d  t=%.3f  frame=%s  (%.2f, %.2f, %.2f)' % (i + 1, ts, fr or '-', x, y, z))
    ids = []
    for ts, _x, _y, _z, _vx, _vy, _vz, tid, flag in d['cmd']:
        if not ids or ids[-1][1] != tid:
            ids.append((ts, tid, flag))
    if not d['has']['cmd']:
        print('    × 没有 /planning/pos_cmd')
    for ts, tid, flag in ids:
        print('    id %-4d t=%.3f  flag=%d' % (tid, ts, flag))
    return ids


def sec2_odom_jumps(d):
    print('\n[2] odom 位置跳变（阈值 %.2f m/帧）' % JUMP_TH)
    if not d['has']['odom']:
        print('    × 没有 /mocap/odom')
        return []
    od = d['odom']
    jumps, dp_max, v_spd = [], 0.0, 0.0
    for i in range(1, len(od)):
        dt = od[i][0] - od[i - 1][0]
        if dt <= 0:
            continue
        dp = math.dist(od[i][1:4], od[i - 1][1:4])
        dp_max = max(dp_max, dp)
        v_spd = max(v_spd, dp / dt)
        if dp > JUMP_TH:
            jumps.append((od[i][0], dp, dp / dt, od[i - 1][1:4], od[i][1:4]))
    print('    样本 %d 帧、%.1f s；最大单帧位移 %.4f m、最大等效速度 %.2f m/s'
          % (len(od), od[-1][0] - od[0][0], dp_max, v_spd))
    if not jumps:
        print('    ✔ 无 >%.2f m 的跳变 → 动捕/odom 链路这次是干净的' % JUMP_TH)
    for ts, dp, sp, a, b in jumps[:10]:
        print('    !! t=%.3f 跳 %.3f m（等效 %.2f m/s） (%.2f %.2f %.2f) -> (%.2f %.2f %.2f)'
              % (ts, dp, sp, a[0], a[1], a[2], b[0], b[1], b[2]))
    if len(jumps) > 10:
        print('    ... 共 %d 次跳变' % len(jumps))
    return jumps


def sec3_tail(d, jumps):
    print('\n[3] 指令 vs 实测（最后 %.0f s 逐秒，t 为相对 bag 起点的秒）' % TAIL_SEC)
    if not (d['has']['cmd'] and d['has']['odom']):
        print('    × 缺 /planning/pos_cmd 或 /mocap/odom')
        return
    od = d['odom']
    ot = [o[0] for o in od]
    t_end = od[-1][0]
    print('    t      |cmd-odom|  cmd|v|  odom|v|  dist2goal  goal')
    last_goal = None
    anomalies = {'cmd_away': 0, 'far': 0}
    t = t_end - TAIL_SEC
    while t < t_end:
        i = bisect.bisect_left(ot, t)
        if i >= len(od):
            break
        o = od[i]
        c = None
        for cc in reversed(d['cmd']):
            if cc[0] <= t:
                c = cc
                break
        if c is None:
            t += 1.0
            continue
        for g in d['goal']:
            if g[0] <= t:
                last_goal = g
        dg = math.dist(o[1:4], last_goal[1:4]) if last_goal else float('nan')
        err = math.dist(c[1:4], o[1:4])
        cv = math.dist(c[4:7], (0, 0, 0))
        ov = math.dist(o[4:7], (0, 0, 0))
        print('    %6.1f  %8.3f  %6.3f  %7.3f  %9.3f  %s'
              % (t - od[0][0], err, cv, ov, dg,
                 '(%.2f %.2f %.2f)' % last_goal[1:4] if last_goal else '-'))
        if last_goal and dg < ARRIVE_TH and cv > CMD_V_TH:
            anomalies['cmd_away'] += 1
        if err > 0.30:
            anomalies['far'] += 1
        t += 1.0
    print('    逐秒异常计数：到点附近仍在发运动指令 %d 次；|cmd-odom|>0.3 m %d 次'
          % (anomalies['cmd_away'], anomalies['far']))
    if anomalies['cmd_away'] > 2:
        print('    !! 到点后指令仍在动 → 到点未转悬停（见 [1]/[5]，需要含 goal_reach_dis 的版本）')
    if jumps:
        print('    !! 出现 odom 跳变 → 指令/实测脱节可能由动捕引起，先看 [2] 的时间点')


def sec4_state(d):
    print('\n[4] bridge 状态迁移')
    if not d['has']['state']:
        print('    × 没有 /ego_crazyswarm_bridge/state')
        return
    prev = None
    for ts, s in d['state']:
        if s != prev:
            print('    t=%.3f  %s' % (ts, s))
            prev = s


def sec5_rosout(d):
    print('\n[5] /rosout 关键日志（IPC/MPC/到点/走廊/odom）')
    if not d['has']['rosout']:
        print('    × 没有 /rosout（或没有匹配的关键字）')
        return
    n = 0
    for ts, name, lvl, m in d['rosout']:
        n += 1
        print('    t=%.3f [%s] %s' % (ts, name, m[:160].replace('\n', ' ')))
    print('    共 %d 条' % n)


def main():
    bags = [a for a in sys.argv[1:] if not a.startswith('-')]
    if not bags:
        print(__doc__)
        return 1
    for path in bags:
        print('=' * 78)
        print('bag: %s' % path)
        d = read(path)
        if d is None:
            continue
        topics = ', '.join(k for k in ('goal', 'cmd', 'odom', 'state', 'rosout', 'astar_path')
                          if d['has'].get(k))
        print('时长 %.1f s；bag 内相关话题：%s' % (d['dur'], topics if topics else '无'))
        sec1_template(d)
        jumps = sec2_odom_jumps(d)
        sec3_tail(d, jumps)
        sec4_state(d)
        sec5_rosout(d)
    print('\n' + '=' * 78)
    print('判读表见文件头注释；需要更细的逐跳分析用 flight_guide 的 L0~L5 流程。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
