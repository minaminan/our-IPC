#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把飞行边界画进 RViz（只读节点，不发布 TF，不参与控制）。

画两样东西，发布到 /our_ipc/geofence_marker (visualization_msgs/MarkerArray)：
1. bridge 电子围栏框（来自本仓库副本 cf2_bridge_live.yaml 的 geofence_min/max），
   geofence_configured=true 画绿色，否则画红色——红色时 bridge 会拒绝 enable。
2. IPC 的 A* 感知范围框（跟随飞机，中心取 /mocap/odom 的 x/y，
   范围 ±(map_x_size/2 - 0.5)，z 从 0.2 到 map_z_size）：
   只有落在这个橙色框内的障碍物才会进 IPC 的 A* 地图。

用法（IPC_ws 环境）：
    rosrun our_ipc_cf2_support geofence_marker.py \
        _config:=$(rospack find our_ipc_cf2_support)/config/cf1_bridge_live.yaml
"""
import math

import rospy
import yaml
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray


def box_edges(mins, maxs):
    """长方体 12 条边的端点列表。"""
    corners = []
    for x in (mins[0], maxs[0]):
        for y in (mins[1], maxs[1]):
            for z in (mins[2], maxs[2]):
                corners.append((x, y, z))
    # 角点编号: 0(x0y0z0) 1(x0y0z1) 2(x0y1z0) 3(x0y1z1)
    #            4(x1y0z0) 5(x1y0z1) 6(x1y1z0) 7(x1y1z1)
    pairs = [(0, 1), (2, 3), (4, 5), (6, 7),   # z 向
             (0, 2), (1, 3), (4, 6), (5, 7),   # y 向
             (0, 4), (1, 5), (2, 6), (3, 7)]   # x 向
    return [corners[i] for pair in pairs for i in pair]


def line_marker(ns, fid, edges, r, g, b, width, text_id, text):
    m = Marker()
    m.header.frame_id = fid
    m.ns = ns
    m.id = 0
    m.type = Marker.LINE_LIST
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x = width
    m.color.a = 0.9
    m.color.r = r
    m.color.g = g
    m.color.b = b
    for p in edges:
        pt = Point()
        pt.x, pt.y, pt.z = p
        m.points.append(pt)
    markers = [m]
    if text:
        t = Marker()
        t.header.frame_id = fid
        t.ns = ns + '_text'
        t.id = text_id
        t.type = Marker.TEXT_VIEW_FACING
        t.action = Marker.ADD
        t.pose.orientation.w = 1.0
        # 文本放在框顶部的一个角上
        t.pose.position.x = max(pt[0] for pt in edges)
        t.pose.position.y = max(pt[1] for pt in edges)
        t.pose.position.z = max(pt[2] for pt in edges) + 0.1
        t.scale.z = 0.15
        t.color.a = 1.0
        t.color.r = r
        t.color.g = g
        t.color.b = b
        t.text = text
        markers.append(t)
    return markers


def main():
    rospy.init_node('our_ipc_geofence_marker')
    config_path = rospy.get_param(
        '~config',
        __import__('os').path.join(__import__('rospkg').RosPack().get_path('our_ipc_cf2_support'), 'config', 'cf2_bridge_live.yaml'))
    frame_id = rospy.get_param('~frame_id', 'world')
    topic = rospy.get_param('~marker_topic', '/our_ipc/geofence_marker')
    odom_topic = rospy.get_param('~odom_topic', '/mocap/odom')
    rate_hz = float(rospy.get_param('~rate', 2.0))

    with open(config_path) as f:
        cfg = yaml.safe_load(f)
    gmin = [float(v) for v in cfg['geofence_min']]
    gmax = [float(v) for v in cfg['geofence_max']]
    configured = bool(cfg.get('geofence_configured', False))

    # IPC A* 感知范围参数（ipc_node 启动后才有；读不到就用 param_cf2.yaml 的默认值）
    map_x = float(rospy.get_param('/our_ipc_node/astar/map_x_size', 8.0))
    map_y = float(rospy.get_param('/our_ipc_node/astar/map_y_size', 8.0))
    map_z = float(rospy.get_param('/our_ipc_node/astar/map_z_size', 1.5))
    range_half_x = map_x / 2.0 - 0.5
    range_half_y = map_y / 2.0 - 0.5

    pub = rospy.Publisher(topic, MarkerArray, queue_size=2, latch=True)
    odom_pos = [0.0, 0.0]

    def odom_cb(msg):
        odom_pos[0] = msg.pose.pose.position.x
        odom_pos[1] = msg.pose.pose.position.y

    rospy.Subscriber(odom_topic, Odometry, odom_cb, queue_size=1)

    gf_color = (0.1, 0.9, 0.2) if configured else (1.0, 0.1, 0.1)
    gf_text = ('geofence {}  min [{:.1f} {:.1f} {:.1f}]  max [{:.1f} {:.1f} {:.1f}]'
               .format('OK' if configured else 'NOT CONFIGURED',
                       gmin[0], gmin[1], gmin[2], gmax[0], gmax[1], gmax[2]))
    gf_edges = box_edges(gmin, gmax)

    rospy.loginfo('geofence from %s: configured=%s min=%s max=%s',
                  config_path, configured, gmin, gmax)
    rospy.loginfo('A* perception range: +/-(%.1f, %.1f) m around odom, z 0.2~%.1f',
                  range_half_x, range_half_y, map_z)

    rate = rospy.Rate(rate_hz)
    while not rospy.is_shutdown():
        arr = MarkerArray()
        arr.markers += line_marker('geofence', frame_id, gf_edges, *gf_color,
                                   0.03, 1, gf_text)
        if math.isfinite(odom_pos[0]) and math.isfinite(odom_pos[1]):
            cx, cy = odom_pos[0], odom_pos[1]
            rmin = [cx - range_half_x, cy - range_half_y, 0.2]
            rmax = [cx + range_half_x, cy + range_half_y, map_z]
            arr.markers += line_marker('ipc_map_range', frame_id,
                                       box_edges(rmin, rmax), 1.0, 0.5, 0.0,
                                       0.02, 2, 'IPC A* map range')
        # 复用 id，避免旧 marker 残留
        for i, m in enumerate(arr.markers):
            m.id = i
        pub.publish(arr)
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            break


if __name__ == '__main__':
    main()
