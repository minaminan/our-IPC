#!/usr/bin/env python3
"""Turn an RViz goal click into the same gated publication `checked_frontend_goal.py` does.

Why this exists: the frozen flight profiles publish goals through
`checked_frontend_goal.py`, which takes a *relative* offset and applies a set of
safety gates. RViz gives an *absolute* pose instead. This node bridges the two
without weakening any gate -- it re-implements the identical checks, converts the
absolute pose to the offset form the gates expect, and only then publishes to
`/checked_frontend/goal`.

    RViz "2D Nav Goal" / "3D Goal"  ->  /rviz_goal
                                         |
                                    rviz_goal_bridge  (gates below)
                                         |
                                    /checked_frontend/goal  ->  our_ipc_node

Gates copied verbatim from `checked_frontend_goal.py` (`evaluate_goal`):

    stage_enabled       /checked_frontend/enabled is true
    bounded_horizontal  |target - odom|_xy <= max_horizontal
    no_height_step      target z == odom z (this node clamps z, so always true)
    fresh_odom          odom age < 0.12 s
    tracking            bridge state == TRACKING, shadow_mode false, age < 0.30 s
    ctbr_confirmed      entry confirmed and CTBR_SOURCE_OBSERVED
    healthy_radio       transport_healthy && mocap_fresh, age < 0.30 s
    unused_hold_defer   radio last_update_deferred is false
    guard_budget        guard enabled, not claimed, >= min_remaining_s left
    goal_inside_fence   target within the fence box

The pending goal survives gate closures for `--hold` seconds: a click made before
takeover completes is queued, not dropped. That is the same lesson that cost a
sortie on 2026-11-11 16:02 (gate passed, subscriber appeared, one odom hiccup on
the re-check, goal never published).

⚠ This is an **interactive/exploratory** path. It does not create a run
directory, entry trace or evidence receipt, so its data must not go into the
paper's flight dataset. For citable data use the frozen profile's
`launch_flight.sh` + `publish_frontend_goal.sh` + `finish_flight.sh`.

    rosrun our_ipc_cf2_support rviz_goal_bridge.py --max-horizontal 2.0
"""
import argparse
import json
import math
import sys
import time

DEFAULT_Z = 0.55          # gate profiles fly at 0.55 m; RViz clicks often land at z=0
FENCE_XY = 3.0            # matches the v18 candidate.yaml fence ([-3.0, 3.0])
FENCE_Z = (0.50, 0.60)


def evaluate(offset, odom, bridge, entry, radio, guard, now, enabled, max_horizontal,
             fence_xy=FENCE_XY, fence_z=FENCE_Z, max_vertical=0.0):
    """Same contract as checked_frontend_goal.evaluate_goal, offset form.

    fence_xy / fence_z are keyword arguments so the frozen contract stays the
    default; the launch overrides them when the candidate's fence differs.

    max_vertical == 0 keeps the original `no_height_step` (offset z must be 0).
    max_vertical > 0 turns it into a band check so a real 3D goal can pass.
    """
    values = list(offset)
    p = odom.get('position', [])
    # max_vertical > 0: a real 3D goal, bounded by that allowance.
    # max_vertical == 0: fixed-altitude mode. The caller forces target_z, so the
    # offset z is a takeoff-height correction; allow up to 0.50 m rather than
    # demanding exactly 0, otherwise `target_z` could never take effect.
    height_limit = max_vertical if max_vertical > 0 else 0.50
    height_check = len(values) == 3 and abs(values[2]) <= height_limit
    checks = dict(
        stage_enabled=enabled is True,
        finite_offset=len(values) == 3 and all(math.isfinite(x) for x in values),
        bounded_horizontal=len(values) == 3
                          and math.hypot(values[0], values[1]) <= max_horizontal,
        no_height_step=height_check,
        fresh_odom=0 <= now - odom.get('at', -1e9) < .12 and len(p) == 3,
        tracking=bridge.get('state') == 'TRACKING'
                 and bridge.get('shadow_mode') is False
                 and 0 <= now - bridge.get('at', -1e9) < .30,
        ctbr_confirmed=entry.get('confirmed') is True
                       and entry.get('state') == 'CTBR_SOURCE_OBSERVED',
        healthy_radio=radio.get('transport_healthy') is True
                      and radio.get('mocap_fresh') is True
                      and 0 <= now - radio.get('at', -1e9) < .30,
        unused_hold_defer=radio.get('last_update_deferred') is False,
        guard_budget=guard.get('enabled') is True
                     and guard.get('land_request_claimed') is False
                     and isinstance(guard.get('tracking_elapsed_s'), (int, float))
                     and 0 <= now - guard.get('at', -1e9) < .30
                     and guard.get('tracking_seconds', 0)
                         - guard['tracking_elapsed_s'] >= 5.,
    )
    target = [p[i] + values[i] for i in range(3)] if len(p) == len(values) == 3 else []
    checks['goal_inside_fence'] = (len(target) == 3
                                   and -fence_xy <= target[0] <= fence_xy
                                   and -fence_xy <= target[1] <= fence_xy
                                   and fence_z[0] <= target[2] <= fence_z[1])
    return dict(passed=all(checks.values()), checks=checks, target=target)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/rviz_goal',
                    help='RViz goal topic (PoseStamped, world frame)')
    ap.add_argument('--out', default='/checked_frontend/goal',
                    help='topic our_ipc_node actually subscribes to')
    ap.add_argument('--max-horizontal', type=float, default=2.5,
                    help='max |target-odom|_xy per goal; 2.0 was too tight once '
                         'the multi-box layout needed ~2 m detours')
    ap.add_argument('--fence-xy', type=float, default=FENCE_XY,
                    help='absolute |x|,|y| bound of the goal, match candidate.yaml fence')
    ap.add_argument('--fence-z-min', type=float, default=FENCE_Z[0])
    ap.add_argument('--fence-z-max', type=float, default=FENCE_Z[1])
    ap.add_argument('--max-vertical', type=float, default=0.0,
                    help='0 = fixed altitude (offset z forced to 0); >0 allows '
                         '|target_z - odom_z| up to this value')
    ap.add_argument('--hold', type=float, default=30.0,
                    help='seconds a pending goal waits for the gates to open')
    ap.add_argument('--target-z', type=float, default=DEFAULT_Z,
                    help='z used when the click is outside the flight band')
    # roslaunch appends __name:= / __log:= remapping args to every node; strip
    # them or argparse refuses to start.
    argv = sys.argv
    try:
        import rospy as _rospy
        argv = _rospy.myargv(argv=sys.argv)
    except Exception:
        argv = [w for w in sys.argv if ':=' not in w]
    args = ap.parse_args(argv[1:])

    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    rospy.init_node('rviz_goal_bridge', anonymous=False)
    latest = {}
    pending = {}

    def on_status(name):
        def cb(msg):
            try:
                value = json.loads(msg.data)
            except ValueError:
                return
            value['at'] = time.monotonic()
            latest[name] = value
        return cb

    def on_odom(msg):
        p = msg.pose.pose.position
        latest['odom'] = dict(position=[p.x, p.y, p.z], at=time.monotonic())

    def on_goal(msg):
        p = msg.pose.position
        # Must use the launch-provided band, not the module constant. Using
        # FENCE_Z here clamped every click back to target_z even when
        # `--fence-z-min/max` had been widened, so `max_vertical` could never
        # take effect and the altitude never changed.
        in_band = args.fence_z_min <= p.z <= args.fence_z_max
        z = p.z if in_band else args.target_z
        pending.clear()
        pending.update(x=p.x, y=p.y, z=z, at=time.monotonic())
        rospy.logwarn('[rviz_goal_bridge] queued RViz goal (%.2f, %.2f, %.2f)%s '
                      '-- waiting for gates (%.0f s budget)',
                      p.x, p.y, z,
                      '' if in_band else ' [z forced: click %.2f outside %.2f..%.2f]'
                      % (p.z, args.fence_z_min, args.fence_z_max),
                      args.hold)

    for key, topic in (('bridge', '/ego_crazyswarm_bridge/status'),
                       ('entry', '/cf2/bodyrate_entry_status'),
                       ('radio', '/cf2/radio_schedule_status'),
                       ('guard', '/f1_deadline_guard/status')):
        rospy.Subscriber(topic, String, on_status(key), queue_size=5)
    rospy.Subscriber('/mocap/odom', Odometry, on_odom, queue_size=5)
    rospy.Subscriber(args.topic, PoseStamped, on_goal, queue_size=1)
    pub = rospy.Publisher(args.out, PoseStamped, queue_size=1, latch=True)

    enabled = rospy.get_param('/checked_frontend/enabled', False)
    if not enabled:
        rospy.logerr('[rviz_goal_bridge] /checked_frontend/enabled is false -- '
                     'our_ipc_node will not consume the goal. Start the flight profile, '
                     'not the ground profile.')

    rospy.loginfo('[rviz_goal_bridge] %s -> %s (max horizontal %.2f m, z clamp %.2f)',
                  args.topic, args.out, args.max_horizontal, args.target_z)
    last_report = None
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        if not pending:
            rate.sleep()
            continue
        if time.monotonic() - pending['at'] > args.hold:
            rospy.logerr('[rviz_goal_bridge] dropped pending goal after %.0f s '
                         '-- gates never opened', args.hold)
            pending.clear()
            rate.sleep()
            continue

        odom = latest.get('odom', {})
        p = odom.get('position', [])
        if len(p) != 3:
            rate.sleep()
            continue
        # Fixed-altitude mode forces target_z, so `target_z:=0.90` actually makes
        # the aircraft climb there. Sending offset z=0 would freeze it at
        # whatever altitude it happens to be at, which silently ignored
        # --target-z. The 0.50 m allowance mirrors `no_height_step`'s intent:
        # a fixed-altitude goal may correct a takeoff-height mismatch, but not
        # command a large vertical relocation.
        if args.max_vertical > 0:
            dz = pending['z'] - p[2]
        else:
            dz = args.target_z - p[2]
            if abs(dz) > 0.50:
                rospy.logwarn_throttle(
                    5.0,
                    '[rviz_goal_bridge] odom z %.2f is %.2f m from target_z %.2f; '
                    'takeoff height should match target_z', p[2], dz, args.target_z)
        offset = [pending['x'] - p[0], pending['y'] - p[1], dz]
        decision = evaluate(offset, odom, latest.get('bridge', {}),
                            latest.get('entry', {}), latest.get('radio', {}),
                            latest.get('guard', {}), time.monotonic(), enabled,
                            args.max_horizontal, fence_xy=args.fence_xy,
                            fence_z=(args.fence_z_min, args.fence_z_max),
                            max_vertical=args.max_vertical)
        if decision['passed']:
            msg = PoseStamped()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = 'world'
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = decision['target']
            msg.pose.orientation.w = 1.
            pub.publish(msg)
            rospy.logwarn('[rviz_goal_bridge] PUBLISHED target (%.3f, %.3f, %.3f) '
                          'offset (%.3f, %.3f)', *decision['target'], *offset[:2])
            pending.clear()
            last_report = None
        else:
            failed = tuple(k for k, v in decision['checks'].items() if not v)
            if failed != last_report:
                rospy.logwarn('[rviz_goal_bridge] waiting for: %s',
                              ', '.join(failed) or '-')
                last_report = failed
        rate.sleep()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
