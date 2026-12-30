#!/usr/bin/env python3
"""Read-only landing evidence check; never connects to a ROS master or radio."""
import argparse
import bisect
import json
from pathlib import Path

import rosbag


def analyze(path, airborne_height=.20):
    states, stages, odom, motor, locked = [], [], [], [], []
    with rosbag.Bag(str(path)) as bag:
        for topic, msg, stamp in bag.read_messages(topics=[
                '/ego_crazyswarm_bridge/state', '/cf2/landing_status', '/mocap/odom',
                '/cf2/hover', '/cf2/landing_diag', '/rosout']):
            t = stamp.to_sec()
            if topic == '/ego_crazyswarm_bridge/state':
                states.append((t, msg.data))
            elif topic == '/cf2/landing_status':
                stages.append((t, msg.data))
            elif topic == '/mocap/odom':
                p, v = msg.pose.pose.position, msg.twist.twist.linear
                odom.append((t, p.z, (v.x*v.x + v.y*v.y + v.z*v.z)**.5))
            elif topic == '/cf2/hover' and len(msg.values) >= 5:
                motor.append((t, all(v == 0 for v in msg.values[:5])))
            elif topic == '/cf2/landing_diag' and len(msg.values) == 7:
                if int(msg.values[5]) & 0x40:
                    locked.append(t)
            elif topic == '/rosout' and 'Locked, reboot required' in msg.msg:
                locked.append(t)
        end = bag.get_end_time()
    requests = [t for t, state in states if state == 'LAND_REQUESTED']
    if not requests:
        return {'bag': str(path), 'result': 'INCOMPLETE', 'reason': 'no bridge LAND_REQUESTED recorded'}
    t0 = requests[0]
    odom_times = [r[0] for r in odom]
    zeros = []
    unknown_zeros = []
    for t, zero in motor:
        if t < t0 or not zero:
            continue
        i = bisect.bisect_left(odom_times, t)
        candidates = odom[max(0, i-1):min(len(odom), i+1)]
        nearest = min(candidates, key=lambda r: abs(r[0]-t)) if candidates else None
        if nearest is None or abs(nearest[0]-t) > .10:
            unknown_zeros.append(t-t0)
        elif nearest[1] > airborne_height:
            zeros.append({'after_land_s': t-t0, 'height_m': nearest[1], 'speed_m_s': nearest[2]})
    state_names = [s for t, s in states if t >= t0]
    stage_names = [s for t, s in stages if t >= t0]
    session = any(s == 'BODYRATE_READY' for _, s in stages) or any(
        s == 'TRACKING' for t, s in states if t < t0)
    failures = []
    if zeros:
        failures.append('zero thrust/motor requests while above %.2f m' % airborne_height)
    if any(t >= t0 for t in locked):
        failures.append('supervisor locked during/after landing')
    if any(s in state_names for s in ['LAND_FAILED', 'LANDING_UNCONFIRMED', 'EMERGENCY']):
        failures.append('landing failed, unconfirmed or ended in emergency')
    if 'FALLBACK_POSITION_HOLD' in stage_names:
        failures.append('server fell back to position hold')
    missing = []
    if 'TOUCHDOWN_UNVERIFIED' not in state_names:
        missing.append('sustained touchdown observation')
    if 'MOTOR_STOP_SENT_UNVERIFIED' not in state_names:
        missing.append('explicit post-touchdown stop')
    if session and 'HIGH_LEVEL_CONFIRMED' not in stage_names:
        missing.append('onboard descending-target confirmation')
    if not motor:
        missing.append('motor/thrust logging')
    if not odom:
        missing.append('motion-capture odometry')
    if unknown_zeros:
        missing.append('fresh odometry at some zero-thrust samples')
    return {
        'bag': str(path),
        'result': 'FAIL' if failures else ('INCOMPLETE' if missing else 'EVIDENCE_COMPLETE'),
        'land_unix_s': t0, 'recorded_after_land_s': end-t0,
        'bodyrate_session': session,
        'states_after_land': [{'t_s': t-t0, 'state': s} for t, s in states if t >= t0],
        'server_stages_after_land': [{'t_s': t-t0, 'stage': s} for t, s in stages if t >= t0],
        'first_airborne_zero': zeros[0] if zeros else None,
        'failures': failures, 'missing_evidence': missing,
        'note': 'EVIDENCE_COMPLETE is a log check, not confirmation of physical motor stop, DISARM or flight safety.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = analyze(args.bag)
    text = json.dumps(result, ensure_ascii=False, indent=2)
    print(text)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text+'\n')


if __name__ == '__main__':
    main()
