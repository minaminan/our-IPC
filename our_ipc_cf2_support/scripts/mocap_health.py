#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""动捕刚体健康度检查：直接盯**原始** Nokov 位姿话题，量化"跳变/丢跟踪/断流"。

为什么要单独有这个脚本：`/mocap/odom` 有数据 ≠ 数据是对的。Nokov 刚体丢/误匹配标记时，
位置会成米级跳变（实测 0.3 s 内跳 0.8 m、odom_v 报 2.27 m/s），下游 IPC 会照抄这个
幻影状态去纠偏 → 表现为"悬停有点飘 / 点目标后飞机不受控制"，bridge 随后报
`Crazyswarm TF and odometry position disagree` 并降落。本脚本在**原始话题**上量化它。

用法：
    rosrun our_ipc_cf2_support mocap_health.py                       # 默认 /mocap_node/cf2/pose，10 s
    rosrun our_ipc_cf2_support mocap_health.py _duration:=30
    rosrun our_ipc_cf2_support mocap_health.py _topic:=/mocap/odom   # 也支持 Odometry
    # 建议两种跑法：① 手拿飞机在场地里慢走/慢转（看静态跟踪质量）
    #               ② 飞行中另开终端跑（看真实飞行包线下的跟踪质量）

判读：
    * 单帧位移 > 0.02 m 且隐含速度 > 1 m/s  → 动捕解算在跳（标记被遮挡/误匹配/镜像解）
    * 出现 9999.999 m 或四元数≈1e7         → 刚体没被跟踪（见 flight_guide 0.2 的 ID 核对）
    * 帧率 < 90 Hz 或最大空窗 > 50 ms      → 动捕/网络卡（bridge odom_timeout=0.20 s）
    * Odometry 还会统计 twist.linear：|v| 在悬停/静置时应该是 **10⁻⁴~10⁻³ m/s 量级的噪声本底**；
      只有 |v| 上到 1 m/s 量级才是真异常（position 模式飞机到不了），
      实测曾出现 `odom_v(-0.58 2.27 -0.88)` → IPC 拿这个速度去推算加速度 → 飞机“不听使唤”。
      若“位置完全干净、只有 twist 尖尖”，原因通常是**速度是差分算出来的**（时间窗/时间戳抖动）。
"""
import math
import sys

import rosgraph
import rospy
from roslib.message import get_message_class

SENTINEL_ABS = 1000.0     # |x| > 1000 m 视为哨兵值（mocap_node 用 9999.999）
JUMP_MIN = 0.02           # 单帧位移阈值 (m)
SPEED_MAX = 1.0           # 隐含速度阈值 (m/s)：position 模式下飞机到不了
VEL_SPIKE = 1.0           # twist.linear 标志为“尖峰”的阈值 (m/s)：同上，正飞也只有 0.45
# 本项目里动捕位姿的三种可能类型（原生 pose / odom / 带协方差的 pose）
CANDIDATE_TYPES = ['geometry_msgs/PoseStamped',
                   'nav_msgs/Odometry',
                   'geometry_msgs/PoseWithCovarianceStamped']


def list_mocap_topics():
    """列出 master 上“名字里带 mocap/cf2/nokov 的话题 + 类型”，用于报错时给候选。"""
    out = []
    try:
        m = rosgraph.Master('/mocap_health')
        for t, ty in m.getTopicTypes():
            if any(k in t.lower() for k in ('mocap', 'cf2', 'nokov', 'pose', 'odom')):
                out.append('    %-42s %s' % (t, ty))
    except Exception as e:                                    # noqa: BLE001
        out.append('    (取话题列表也失败：%s → master 没起？先确认 ROS_MASTER_URI 与 roscore)' % e)
    return out


def resolve_type(topic):
    """确定话题的类型名。

    注意：`rosgraph.Master` 上只有 `getTopicTypes()`（复数，返回 [name,type] 列表），
    **没有** `getTopicType()`；直接调后者会 AttributeError。
    这里优先用 master API；若拿不到（master 抖动 / 话题刚起）再“试订阅探测”：用候选类型
    各等一小会儿，哪种能收到消息就是哪种。
    """
    try:
        types = dict(rosgraph.Master('/mocap_health').getTopicTypes())
        if types.get(topic):
            return types[topic]
    except Exception as e:                                    # noqa: BLE001
        print('  (master getTopicTypes 不可用：%s，改用试订阅探测)' % e)
    for tname in CANDIDATE_TYPES:
        try:
            cls = get_message_class(tname)
        except Exception:                                     # noqa: BLE001
            continue
        try:
            rospy.wait_for_message(topic, cls, timeout=1.0)
            print('  (试订阅探测：%s 能收到 %s)' % (topic, tname))
            return tname
        except rospy.ROSException:
            pass                                              # 类型不匹配或没数据 → 换下一个
    return None


def xyz_of(msg):
    """PoseStamped / Odometry / PoseWithCovarianceStamped 通用取 xyz + frame。"""
    if hasattr(msg, 'pose') and hasattr(msg.pose, 'pose'):
        p, frame = msg.pose.pose.position, msg.header.frame_id
    elif hasattr(msg, 'pose'):
        p, frame = msg.pose.position, msg.header.frame_id
    else:
        p, frame = msg.position, getattr(msg.header, 'frame_id', '')
    return (p.x, p.y, p.z), frame


def vel_of(msg):
    """只有 Odometry 有 twist；其余类型返回 None（没有就跳过速度统计）。"""
    if hasattr(msg, 'twist') and hasattr(msg.twist, 'twist'):
        l = msg.twist.twist.linear
        return (l.x, l.y, l.z)
    return None


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def main():
    rospy.init_node('mocap_health', anonymous=True)
    topic = rospy.get_param('~topic', '/mocap_node/cf2/pose')
    dur = float(rospy.get_param('~duration', 10.0))
    jump_min = float(rospy.get_param('~jump_min', JUMP_MIN))
    speed_max = float(rospy.get_param('~speed_max', SPEED_MAX))
    vel_spike = float(rospy.get_param('~vel_spike', VEL_SPIKE))

    # 自动识别话题类型（PoseStamped / Odometry 都支持）
    typ = rospy.get_param('~type', None) or resolve_type(topic)
    if not typ:
        print('!! 拿不到 %s 的类型（master 没起 / 话题没有发布者 / 名字不对）' % topic)
        print('   当前 master 上的相关话题：')
        for line in list_mocap_topics():
            print(line)
        print('   若名字不同：rosrun our_ipc_cf2_support mocap_health.py _topic:=<正确话题>')
        print('   若类型报错但话题确实在：加 _type:=geometry_msgs/PoseStamped 显式指定')
        return 1
    cls = get_message_class(typ)
    print('盯 %s  [%s]  %.0f s ... （手拿飞机慢走/慢转，或飞行中跑）' % (topic, typ, dur))

    data = []

    def cb(msg):
        data.append((rospy.Time.now().to_sec(), xyz_of(msg), vel_of(msg)))

    sub = rospy.Subscriber(topic, cls, cb, queue_size=200)
    t0 = rospy.Time.now().to_sec()
    rate = rospy.Rate(20)
    while not rospy.is_shutdown() and rospy.Time.now().to_sec() - t0 < dur:
        rate.sleep()
    sub.unregister()

    n = len(data)
    if n < 10:
        print('\n%d 帧：几乎没有数据 → 看 flight_guide §7.0 阶段 1①（Nokov/odom 链路自检）：' % n)
        print('   rostopic hz %s        # 有没有发布者在发' % topic)
        print('   rostopic info %s      # Publisher 是不是 /mocap_node' % topic)
        for line in list_mocap_topics():
            print(line)
        return 1
    span = data[-1][0] - data[0][0]
    print('\n样本 %d 帧 / %.1f s（平均 %.1f Hz）；frame_id=%s' % (n, span, n / max(span, 1e-6), data[0][1][1]))

    def is_sent(d):
        return max(abs(v) for v in d[1][0]) > SENTINEL_ABS

    sent = [d for d in data if is_sent(d)]
    good = [d for d in data if not is_sent(d)]          # 哨兵帧不参与跳变/帧率统计
    ng = len(good)
    jumps, gaps = [], []
    for i in range(1, ng):
        dt = good[i][0] - good[i - 1][0]
        if dt <= 0:
            continue
        dp = math.dist(good[i][1][0], good[i - 1][1][0])
        spd = dp / dt
        if dp > jump_min and spd > speed_max:
            jumps.append((good[i][0] - t0, dp, spd, good[i - 1][1][0], good[i][1][0]))
        if dt > 0.05:
            gaps.append((good[i][0] - t0, dt))
    dp_max = (max(math.dist(good[i][1][0], good[i - 1][1][0])
                  for i in range(1, ng)) if ng > 1 else 0.0)

    print('最大单帧位移 %.4f m；哨兵帧 %d；断流(>50ms) %d 次；跳变 %d 次'
          % (dp_max, len(sent), len(gaps), len(jumps)))
    if sent:
        print('!! 哨兵帧（刚体没被跟踪）→ 检查 Nokov 里 cf2 刚体是否被跟踪 + 资产 ID'
              '（bash $(rospack find our_ipc_cf2_support)/scripts/nokov_id_probe.sh 10.1.1.198）')
    for t, dt in gaps[:5]:
        print('   gap  t=+%.2f s  %.3f s' % (t, dt))
    for t, dp, spd, a, b in sorted(jumps, key=lambda x: -x[1])[:8]:
        print('   JUMP t=+%.2f s  %.3f m(%.2f m/s) (%.2f %.2f %.2f) -> (%.2f %.2f %.2f)'
              % (t, dp, spd, a[0], a[1], a[2], b[0], b[1], b[2]))

    # ---- 位置幅值范围：一眼看出飞机当时在哪儿（z≈0.04 = 还在地上，不是悬停）----
    if good:
        rng = [(min(g[1][0][k] for g in good), max(g[1][0][k] for g in good)) for k in range(3)]
        print('   位置范围  x %.3f~%.3f  y %.3f~%.3f  z %.3f~%.3f  m'
              % (rng[0][0], rng[0][1], rng[1][0], rng[1][1], rng[2][0], rng[2][1]))

    # ---- twist.linear（速度）统计：只有 Odometry 有 ----
    vels = [(d[0] - t0, d[2]) for d in good if d[2] is not None]
    spikes, dv_max = [], (0.0, 0.0)
    if vels:
        mags = sorted(norm3(v) for _, v in vels)
        noise = mags[len(mags) // 2]                        # 中位数 = 噪声本底
        top_i = max(range(len(vels)), key=lambda i: norm3(vels[i][1]))
        for i in range(1, len(vels)):
            dv = abs(norm3(vels[i][1]) - norm3(vels[i - 1][1]))
            if dv > dv_max[0]:
                dv_max = (dv, vels[i][0])
        spikes = [(t, v) for t, v in vels if norm3(v) > vel_spike]
        print('twist.linear  |v| 中位数 %.5f m/s（噪声本底）；最大 %.5f m/s @ t=+%.2f s；'
              '|v|>%.2f 的帧 %d；单帧 Δ|v| 最大 %.5f m/s'
              % (noise, norm3(vels[top_i][1]), vels[top_i][0], vel_spike, len(spikes), dv_max[0]))
        for t, v in sorted(spikes, key=lambda x: -norm3(x[1]))[:6]:
            print('   V-SPIKE t=+%.2f s  |v|=%.3f m/s  (%.3f %.3f %.3f)'
                  % (t, norm3(v), v[0], v[1], v[2]))

    print('\n--- 结论 ---')
    if sent or jumps:
        print('✗ 动捕在丢/跳：这是"飞机不受控制/自己飘"的**上游**根因（IPC 会照抄幻影状态）。')
        print('  排查方向（按可能性）：')
        print('   1) 刚体标记被遮挡：桨/机臂/电池遮挡、飞行姿态大时下板标记被挡 → 加高/重排标记，')
        print('      或换用 ≥4 个非共面标记（3 点标记存在镜像解，遮挡时位姿会"翻"一下）；')
        print('   2) 误匹配：场地里 cf1 等其它刚体标记靠近/相同布局 → 在 Nokov 里确认每个刚体的')
        print('      标记组互不相同，且只给 cf2 的标记开跟踪；')
        print('   3) 光照/反光：地面/墙面/金属反射 → 调阈值、遮光；')
        print('   4) 网络/软件：看 Nokov 软件里的残差、丢帧计数与相机采样率。')
        print('  取证：飞行中另开终端跑本脚本 + `viz_check.py`；事后用 analyze_flight_bag.py。')
    elif spikes:
        print('△ 位置干净、只有 twist.linear 尖尖 → 多半是**速度的算法**问题，不是刚体丢跟踪：')
        print('   odom_bridge 的 twist 是用位置差分算的，时间戳抖动/帧成批到达会把毫米位移放大成'
              '假速度。')
        print('   先核对 nokov_odom_bridge 启动日志须含 `velocity: 0.050 s window, 0.500 s reset gap,')
        print('   0.200 m max step`（旧版用回调到达间隔差分，会报 `actual velocity exceeds the')
        print('   configured limit`）；没有就重建：cd /home/nan/planning/nokov_mocap_ws &&'
              ' catkin_make --pkg nokov_odom_bridge -j2')
        print('   若 window 版本仍尖，看 IPC 日志是否也报 `odom_v(...)` 大值（补丁十五的闸门会丢弃这种帧）。')
    elif gaps:
        print('△ 数值连续但有断流：查动捕采样率/网络（/mocap_node/cf2/pose 的 hz 与 max 间隔）。')
    else:
        print('✔ 这 %.0f s 内跟踪干净：帧率稳、无哨兵帧、无跳变、无速度尖峰。'
              '（若飞行中仍出问题，说明是"特定姿态/位置下"才丢，请在飞行中再跑一次本脚本）' % dur)
    return 0


if __name__ == '__main__':
    sys.exit(main())
