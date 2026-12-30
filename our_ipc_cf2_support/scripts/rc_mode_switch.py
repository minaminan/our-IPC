#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""模拟 mavros RC 遥控器，驱动 IPC 的 Manual / Command / Hover FSM。

用法一（一次性模式，持续发布 20 Hz，Ctrl-C 退出）：
    rosrun our_ipc_cf2_support rc_mode_switch.py manual      # 通道 5 = 1000
    rosrun our_ipc_cf2_support rc_mode_switch.py command     # 通道 5 = 1700，进入 Command（原位悬停）
    rosrun our_ipc_cf2_support rc_mode_switch.py hover       # 通道 5 = 1900，进入 Hover（原地悬停）

用法二（交互模式，**实飞推荐**：一个终端常驻，敲一行回车即切，20 Hz 全程不断流）：
    rosrun our_ipc_cf2_support rc_mode_switch.py interactive
    ipc-rc> command        # 接管窗口内切 Command
    ipc-rc> hover          # 飞行中暂停
    ipc-rc> command        # 恢复飞行（trajectory_id 再 +1）
    ipc-rc> status         # 打印当前发布的通道值
    ipc-rc> help
    ipc-rc> quit           # 退出；IPC 保持最后模式

IPC FSM 的真实迁移（planner.cpp RCInCallback，只看通道 5）：
    Manual --(1700)--> Command --(1900)--> Hover --(1700)--> Command --(1900)--> ...
    即 Command 只能从 Manual/Hover 进入，Hover 只能从 Command 进入，而
    **没有任何回到 Manual 的路径**：一旦进过 Command，通道 5=1000 就是空操作，
    要真正回到 Manual 只能重启 ipc_node。Command 之后唯一的“暂停”手段是 hover。
    交互模式会拒绝非法切换并说明原因。

注意：
- 用“Ctrl-C + 重跑脚本”切换时 20 Hz 会中断约 1 s；IPC 只在收到消息时才动 FSM，
  断流期间模式保持不变，但实飞仍请用交互模式以免手忙脚乱。
- 通道 11（channels[10]）恒为 1000：IPC 的 RC 降落通道**禁止在 CF 链路使用**
  （那只是把目标 z 置 0 让 MPC 持续输出下地指令，机桨不会停）。正常降落一律走
  /ego_crazyswarm_bridge/land 服务，见 docs/REAL_FLIGHT_GUIDE.md 第 8 节。
"""
import sys
import threading

import rospy
from mavros_msgs.msg import RCIn

MODE_CHANNEL_VALUE = {
    'manual':  1000,
    'command': 1700,
    'hover':   1900,
}

_HELP = """可用命令（在提示符后**输入命令词**再回车；只按回车不会切换）：
  manual    通道 5 = 1000（进过 Command 后是空操作，见文件头说明）
  command   通道 5 = 1700  Manual/Hover -> Command，IPC 原位悬停，trajectory_id +1
  hover     通道 5 = 1900  Command -> Hover，IPC 原地悬停，trajectory_id +1
  status    打印当前发布的通道值（等同只按回车）
  help      打印本帮助
  quit      退出（停止发布；IPC 保持最后模式）
"""


class RcModePublisher(object):
    """以固定频率发布 /our_ipc/rc_in，模式可在线切换。"""

    def __init__(self, initial_mode):
        self._lock = threading.Lock()
        self._mode = initial_mode
        # Manual 只能作为开机态出现；进过 Command 就不可能再回去
        self._ever_command = (initial_mode != 'manual')
        rospy.init_node('our_ipc_rc_mode_switch')
        self._pub = rospy.Publisher('/our_ipc/rc_in', RCIn, queue_size=1)
        self._msg = RCIn()
        self._msg.rssi = 254
        self._msg.channels = [1000] * 16
        self._msg.channels[4] = MODE_CHANNEL_VALUE[initial_mode]
        self._msg.channels[10] = 1000          # 降落通道恒低位，CF 链路禁止使用

    def current_mode(self):
        with self._lock:
            return self._mode

    def set_mode(self, mode):
        """切换模式，返回 (是否生效, 说明)。"""
        with self._lock:
            if mode not in MODE_CHANNEL_VALUE:
                return False, '未知模式 %r，可用：manual / command / hover' % mode
            prev = self._mode
            if mode == prev:
                return True, '已经是 %s（通道 5 = %d），无变化' % (
                    mode, MODE_CHANNEL_VALUE[mode])
            if mode == 'manual':
                if self._ever_command:
                    return False, ('IPC 的 FSM 没有回到 Manual 的路径：进过 Command 之后'
                                   '通道 5 = 1000 是空操作。要真回 Manual 需重启 ipc_node；'
                                   '实飞中请用 hover 暂停。')
                return True, 'manual（通道 5 = 1000）：IPC 不输出指令'
            if mode == 'command':
                self._ever_command = True
                self._mode = mode
                return True, ('command（通道 5 = 1700）：IPC 应打印 '
                              '"Manual or Hover --> Command."，trajectory_id 递增一次')
            # hover
            if prev == 'manual':
                return False, ('非法切换 manual -> hover：IPC 的 Hover 分支要求 '
                               'mode_ == Command。请先 command 再 hover。')
            self._mode = mode
            return True, ('hover（通道 5 = 1900）：IPC 应打印 '
                          '"Command --> Hover."，trajectory_id 递增一次')

    def spin(self, rate_hz=20.0):
        rate = rospy.Rate(rate_hz)
        while not rospy.is_shutdown():
            with self._lock:
                self._msg.channels[4] = MODE_CHANNEL_VALUE[self._mode]
            self._msg.header.stamp = rospy.Time.now()
            self._pub.publish(self._msg)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break


def _interactive_loop(pub):
    """在后台线程读 stdin，实时切换模式。"""
    sys.stdout.write(_HELP)
    sys.stdout.write('ipc-rc> ')
    sys.stdout.flush()
    while not rospy.is_shutdown():
        line = sys.stdin.readline()
        if line == '':                     # stdin 关闭（非 tty / EOF）
            sys.stdout.write('\nstdin 已关闭，保持当前模式继续发布（Ctrl-C 退出）。\n')
            sys.stdout.flush()
            return
        cmd = line.strip().lower()
        if cmd in ('quit', 'q', 'exit'):
            sys.stdout.write('退出交互，停止发布。\n')
            sys.stdout.flush()
            rospy.signal_shutdown('user quit')
            return
        if cmd == '':
            cur = pub.current_mode()
            sys.stdout.write(
                '当前发布：%s（通道 5 = %d）\n'
                '  ↑ 你只按了回车 —— 空行只查看状态，**不会切换**。\n'
                '    要切换请在提示符后输入命令词，例如：command\n'
                % (cur, MODE_CHANNEL_VALUE[cur]))
        elif cmd == 'status':
            cur = pub.current_mode()
            sys.stdout.write('当前发布：%s（通道 5 = %d）\n' % (
                cur, MODE_CHANNEL_VALUE[cur]))
        elif cmd == 'help':
            sys.stdout.write(_HELP)
        else:
            ok, info = pub.set_mode(cmd)
            sys.stdout.write(('  %s\n' if ok else '  [拒绝] %s\n') % info)
        sys.stdout.write('ipc-rc> ')
        sys.stdout.flush()


def main():
    args = sys.argv[1:]
    if not args or args[0] in ('-h', '--help', 'help'):
        print(__doc__)
        sys.exit(0)
    mode = args[0]
    if mode == 'interactive':
        pub = RcModePublisher('manual')
        t = threading.Thread(target=_interactive_loop, args=(pub,))
        t.daemon = True
        t.start()
        pub.spin()
        return
    if mode not in MODE_CHANNEL_VALUE:
        print(__doc__)
        sys.exit(1)
    RcModePublisher(mode).spin()


if __name__ == '__main__':
    main()
