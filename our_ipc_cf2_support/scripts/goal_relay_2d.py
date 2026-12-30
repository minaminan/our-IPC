#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 RViz 2D Nav Goal (/move_base_simple/goal) 转成 IPC 的 /goal，z 取参数 ~goal_z。

正常流程用 rviz_plugins/Goal3DTool 直接发 /goal，本脚本只是兜底：
    rosrun our_ipc_cf2_support goal_relay_2d.py _goal_z:=1.0
"""
import rospy
from geometry_msgs.msg import PoseStamped


def cb(msg, pub, z):
    out = PoseStamped()
    out.header = msg.header
    out.header.frame_id = 'world'
    out.pose = msg.pose
    out.pose.position.z = z
    pub.publish(out)


def main():
    rospy.init_node('our_ipc_goal_relay_2d')
    z = float(rospy.get_param('~goal_z', 1.0))
    pub = rospy.Publisher('/goal', PoseStamped, queue_size=1)
    rospy.Subscriber('/move_base_simple/goal', PoseStamped, cb, pub, z, queue_size=1)
    rospy.spin()


if __name__ == '__main__':
    main()
