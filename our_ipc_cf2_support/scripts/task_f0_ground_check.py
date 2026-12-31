#!/usr/bin/env python3
"""Read-only F0 telemetry/graph capture; no setpoints or service calls.

Run on the real, prop-off, freshly rebooted DISARMED shadow stack in Manual.
A passed data check is not physical sign/assembly validation or flight approval.
"""
import argparse
import json
import math
from pathlib import Path
import threading
import time

import yaml


QUIET_TOPICS=['/planning/pos_cmd','/planning/attitude_cmd','/cf2/cmd_bodyrate',
              '/cf2/cmd_position','/cf2/cmd_full_state','/cf2/cmd_stop',
              '/our_ipc/task_hover_feedback','/our_ipc/bodyrate_safety',
              '/task_hover_observer/instantaneous','/task_hover_observer/equilibrium',
              '/checked_frontend/goal']
PERIODS_MS=[200,50,100]  # v20 server config stores milliseconds: log1=5Hz, hover=20Hz, landing_diag=10Hz.


def stream_stats(rows,duration):
    offsets=[r['elapsed_s'] for r in rows]
    gaps=[b-a for a,b in zip(offsets,offsets[1:])]
    boundary=[offsets[0],max(0.,duration-offsets[-1])] if offsets else [duration]
    return dict(samples=len(rows),observed_hz=len(rows)/duration,
        maximum_silence_s=max(gaps+boundary),maximum_internal_gap_s=max(gaps or [0.]),
        gaps_over_60ms=sum(gap>.06 for gap in gaps))


def increasing_firmware_time(rows):
    # GenericLogData.header is firmware uptime, not the ROS epoch.
    stamps=[r['stamp_s'] for r in rows]
    # The firmware timestamp has millisecond resolution; two adjacent log
    # blocks can legitimately carry the same tick while ROS receipt time
    # remains ordered. Reject backwards time, not a repeated tick.
    return bool(stamps) and all(math.isfinite(s) and s>0 for s in stamps) and all(b>=a for a,b in zip(stamps,stamps[1:]))


def disarmed_landing_samples(rows):
    for row in rows:
        values=row['values']
        if len(values)!=7 or not all(math.isfinite(v) for v in values):return False
        info=values[5]
        if info!=int(info) or int(info)&(0x02|0x08|0x10|0x20|0x40|0x80) or values[4]!=0:return False
    return bool(rows)


def subset(expected,actual):
    if isinstance(expected,dict):
        return isinstance(actual,dict) and all(k in actual and subset(v,actual[k]) for k,v in expected.items())
    return expected==actual


def split_wiring_checks(graph):
    publishers=dict(graph['publishers']);subscribers=dict(graph['subscribers'])
    checks={}
    for topic,owner in [('/task_hover_observer/instantaneous','/task_hover_observer'),
            ('/task_hover_observer/equilibrium','/task_hover_observer'),
            ('/our_ipc/task_preflight_status','/our_ipc_node'),('/our_ipc/bodyrate_safety','/our_ipc_node')]:
        checks['split_publisher:'+topic]=publishers.get(topic)==[owner]
    for topic in ['/task_hover_observer/instantaneous','/task_hover_observer/equilibrium',
            '/cf2/bodyrate_sent','/our_ipc/rc_in','/checked_frontend/goal']:
        checks['split_ipc_subscriber:'+topic]='/our_ipc_node' in subscribers.get(topic,[])
    checks['split_legacy_not_model_input']='/our_ipc_node' not in subscribers.get('/our_ipc/task_hover_feedback',[])
    checks['split_safety_to_bridge']='/ego_crazyswarm_bridge' in subscribers.get('/our_ipc/bodyrate_safety',[])
    return checks


def evaluate(records,duration,params,graph,candidate):
    stats={topic:stream_stats(rows,duration) for topic,rows in records.items()}
    ipc=params['ipc'];bridge=params['bridge'];server=params['server']
    cand_cache=candidate.get('sfc_cache',{}).get('enabled',False)
    cand_tube=candidate.get('tube',{}).get('enabled',False)
    cand_mon=candidate.get('tube',{}).get('monitor',0)
    checks=dict(candidate_parameters=subset(candidate,ipc),
        wall_clock=params.get('use_sim_time',False) is False,
        ground_phase=params.get('phase')=='F0_PROP_OFF_SHADOW',
        ordinary_mpc=ipc.get('simulation') is False and ipc.get('perfect_simu') is False and
            ipc.get('bodyrate',{}).get('reference_outer_loop') is False,
        shadow_bodyrate=bridge.get('mode')=='bodyrate' and bridge.get('shadow_mode') is True and bridge.get('require_deadman') is True,
        handoff=bridge.get('bodyrate_handoff_enabled') is True,
        fixed_heading=ipc.get('task_state',{}).get('fixed_heading') is True,
        hard_gates=ipc.get('task_safety',{}).get('enabled') is True and ipc.get('task_recovery',{}).get('enabled') is True,
        cache_tube_monitor_match=ipc.get('sfc_cache',{}).get('enabled') is cand_cache and
            ipc.get('tube',{}).get('enabled') is cand_tube and ipc.get('tube',{}).get('monitor')==cand_mon,
        common_hover=ipc.get('hover_perc')==bridge.get('hold_thrust'),
        server_mapping=server.get('bodyrate_raw_max')==60000 and server.get('bodyrate_thrust_exponent')==2. and
            server.get('bodyrate_max_thrust')==1. and server.get('bodyrate_pitch_sign')==-1. and
            server.get('bodyrate_yaw_sign')==-1. and server.get('bodyrate_roll_sign')==1.,
        server_log_schema=server.get('genericLogTopics')==['log1','hover','landing_diag'] and
            server.get('genericLogTopicFrequencies')==PERIODS_MS and server.get('genericLogTopic_log1_Variables')==
            ['stateEstimate.x','stateEstimate.y','stateEstimate.z'] and server.get('genericLogTopic_hover_Variables')==
            ['stabilizer.thrust','motor.m1req','motor.m2req','motor.m3req','motor.m4req','pm.vbatMV','stateEstimate.vz'] and
            server.get('genericLogTopic_landing_diag_Variables')==
            ['ctrltarget.z','ctrltarget.vz','stateEstimate.z','stateEstimate.vz','stabilizer.thrust','supervisor.info','stateEstimate.yaw'])
    firmware=server.get('firmwareParams',{})
    checks['firmware_rate_configuration']=firmware.get('stabilizer',{}).get('controller')==1 and all(
        firmware.get('flightmode',{}).get(k)==0 for k in ['stabModeRoll','stabModePitch','stabModeYaw'])
    for topic,min_hz,max_gap in [('/mocap/odom',90.,.05),('/cf2/log1',3.5,.80),
            ('/cf2/hover',16.,.15),('/cf2/landing_diag',7.5,.35),
            ('/ego_crazyswarm_bridge/status',4.,.60),('/ego_crazyswarm_bridge/deadman',16.,.30),
            ('/our_ipc/rc_in',16.,.15),('/task_hover_observer/status',8.,.30)]:
        checks['stream:'+topic]=stats[topic]['observed_hz']>=min_hz and stats[topic]['maximum_silence_s']<=max_gap
    for topic in QUIET_TOPICS:checks['quiet:'+topic]=not records[topic]
    odom=records['/mocap/odom']
    checks['finite_fresh_static_odom']=bool(odom) and all(r['valid'] and 0<=r['age_s']<=.12 and r['speed_m_s']<=.10 for r in odom)
    checks['increasing_odom_time']=increasing_firmware_time(odom)
    if odom:
        spans=[max(r['position'][k] for r in odom)-min(r['position'][k] for r in odom) for k in range(3)]
        checks['static_position_span']=math.sqrt(sum(v*v for v in spans))<=.10
    for topic,length in [('/cf2/log1',3),('/cf2/hover',7),('/cf2/landing_diag',7)]:
        rows=records[topic]
        checks['log_values:'+topic]=bool(rows) and all(len(r['values'])==length and all(math.isfinite(v) for v in r['values']) for r in rows)
        checks['firmware_time:'+topic]=increasing_firmware_time(rows)
    checks['disarmed_unlocked_upright_zero_thrust']=disarmed_landing_samples(records['/cf2/landing_diag'])
    checks['hover_motors_zero']=bool(records['/cf2/hover']) and all(all(v==0 for v in r['values'][:5]) and
        len(r['values'])==7 and 2500<=r['values'][5]<=5000 for r in records['/cf2/hover'])
    statuses=records['/ego_crazyswarm_bridge/status']
    checks['shadow_stays_inactive']=bool(statuses) and all(r.get('state')=='SHADOW' and r.get('shadow_mode') is True and
        r.get('mode')=='bodyrate' and r.get('tracking_enabled') is False and r.get('bodyrate_control_started') is False for r in statuses)
    # Ground altitude/flight-envelope and command_valid can be false in Manual.
    for key in ['odom_valid','deadman_valid','crazyswarm_tf_valid','crazyswarm_log_valid','crazyswarm_graph_valid']:
        checks['bridge:'+key]=bool(statuses) and all(r.get(key) is True for r in statuses)
    checks['deadman_asserted']=bool(records['/ego_crazyswarm_bridge/deadman']) and all(r['data'] is True for r in records['/ego_crazyswarm_bridge/deadman'])
    checks['rc_manual']=bool(records['/our_ipc/rc_in']) and all(r['manual'] for r in records['/our_ipc/rc_in'])
    observers=records['/task_hover_observer/status']
    checks['observer_ground_gate']=bool(observers) and all(r.get('ready') is False and r.get('bodyrate_seen') is False for r in observers)
    publishers=dict(graph['publishers']);services=dict(graph['services']);subscribers=dict(graph['subscribers'])
    for topic,owner in [('/mocap/odom','/odom_bridge'),('/planning/pos_cmd','/our_ipc_node'),
            ('/planning/attitude_cmd','/our_ipc_node'),('/cf2/cmd_bodyrate','/ego_crazyswarm_bridge'),
            ('/cf2/cmd_position','/ego_crazyswarm_bridge'),('/cf2/cmd_full_state','/ego_crazyswarm_bridge'),
            ('/our_ipc/rc_in','/our_ipc_rc_mode_switch'),('/cf2/log1','/crazyswarm_server'),
            ('/cf2/hover','/crazyswarm_server'),('/cf2/landing_diag','/crazyswarm_server')]:
        checks['publisher:'+topic]=publishers.get(topic)==[owner]
    checks['bodyrate_server_subscriber']='/crazyswarm_server' in subscribers.get('/cf2/cmd_bodyrate',[])
    checks['land_server_identity']=all(services.get(s)==['/crazyswarm_server'] for s in
        ['/cf2/begin_bodyrate','/cf2/land','/cf2/notify_setpoints_stop','/emergency'])
    if ipc.get('task_state',{}).get('split_equilibrium') is True:
        checks.update(split_wiring_checks(graph))
        checks['split_observer_configured']=params.get('observer',{}).get('split_equilibrium') is True
        checks['split_observer_status']=bool(observers) and all(r.get('split_equilibrium') is True for r in observers)
        diagnostics=records.get('/our_ipc/task_preflight_status',[])
        diagnostic_stats=stats.get('/our_ipc/task_preflight_status',{})
        checks['split_ground_diagnostics']=bool(diagnostics) and all(r.get('mode')==0 and
            r.get('split_equilibrium') is True and r.get('initialization_updates')==0 and
            r.get('candidate_published_total')==0 and r.get('equilibrium_accepted')==0 for r in diagnostics)
        checks['split_diagnostics_continuous']=diagnostic_stats.get('observed_hz',0)>=8 and diagnostic_stats.get('maximum_silence_s',duration)<=.30
    return dict(ground_data_checks_passed=all(checks.values()),checks=checks,streams=stats,
        physical_prop_off_verified=False,physical_axes_verified=False,flight_approved=False,
        remaining=['physical assembly, marker/body axes and operator prop-off confirmation',
                   'airborne high-level hover observation/working point',
                   'real guarded handoff/Land, physical touchdown/motor stop/DISARM'])


def main():
    default_candidate=Path(__file__).resolve().parent.parent/'config'/'param_cf2_flight.yaml'
    default_output=Path.home()/'.ros'/'our_ipc_logs'/'ground_checks'/('f0_'+time.strftime('%Y%m%d_%H%M%S'))
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=default_output)
    parser.add_argument('--candidate',type=Path,default=default_candidate)
    parser.add_argument('--duration',type=float,default=30.)
    args=parser.parse_args()
    if not 10<=args.duration<=60:parser.error('duration must be 10..60 seconds')
    candidate=yaml.safe_load(args.candidate.read_text())
    # Launch overrides log_dir/run_tag; do not fail subset check on empty YAML placeholder.
    candidate.pop('log_dir',None);candidate.pop('run_tag',None)
    import rosgraph
    import rospy
    from crazyswarm.msg import GenericLogData
    from mavros_msgs.msg import RCIn
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, String
    rospy.init_node('task_f0_ground_check',anonymous=True)
    bridge=rospy.get_param('/ego_crazyswarm_bridge',{})
    if bridge.get('shadow_mode') is not True or bridge.get('mode')!='bodyrate':
        raise SystemExit('Requires the F0 shadow bodyrate stack; capture refused')
    args.output.mkdir(parents=True,exist_ok=False)
    params=dict(ipc=rospy.get_param('/our_ipc_node',{}),bridge=bridge,server=rospy.get_param('/crazyswarm_server',{}),
        observer=rospy.get_param('/task_hover_observer',{}),
        use_sim_time=rospy.get_param('/use_sim_time',False),phase=rospy.get_param('/our_ipc/task_phase',''))
    (args.output/'parameters.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
    lock=threading.RLock();records={topic:[] for topic in QUIET_TOPICS}
    records.update({topic:[] for topic in ['/mocap/odom','/cf2/log1','/cf2/hover','/cf2/landing_diag',
        '/ego_crazyswarm_bridge/status','/ego_crazyswarm_bridge/deadman','/our_ipc/rc_in','/task_hover_observer/status']})
    if params['ipc'].get('task_state',{}).get('split_equilibrium') is True:records['/our_ipc/task_preflight_status']=[]
    active=False;started=0.
    def receive(topic,msg):
        with lock:
            if not active:return
            row=dict(elapsed_s=time.monotonic()-started,receipt_ros_s=rospy.Time.now().to_sec())
            if topic=='/mocap/odom':
                p=msg.pose.pose.position;v=msg.twist.twist.linear;q=msg.pose.pose.orientation
                values=[p.x,p.y,p.z,v.x,v.y,v.z,q.x,q.y,q.z,q.w]
                row.update(position=values[:3],stamp_s=msg.header.stamp.to_sec(),speed_m_s=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z),
                    age_s=row['receipt_ros_s']-msg.header.stamp.to_sec(),
                    valid=all(math.isfinite(x) for x in values) and max(abs(x) for x in values[:3])<1000 and
                        abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.1 and msg.header.frame_id in ['world','/world'])
            elif topic in ['/cf2/log1','/cf2/hover','/cf2/landing_diag']:
                row.update(stamp_s=msg.header.stamp.to_sec(),values=list(msg.values))
            elif topic in ['/ego_crazyswarm_bridge/status','/task_hover_observer/status','/our_ipc/task_preflight_status']:
                try:row.update(json.loads(msg.data))
                except (ValueError,TypeError):row['invalid_json']=msg.data
            elif topic=='/ego_crazyswarm_bridge/deadman':row['data']=msg.data
            elif topic=='/our_ipc/rc_in':row['manual']=len(msg.channels)>10 and msg.channels[4]==1000 and msg.channels[10]==1000
            records[topic].append(row)
    types={'/mocap/odom':Odometry,'/cf2/log1':GenericLogData,'/cf2/hover':GenericLogData,'/cf2/landing_diag':GenericLogData,
        '/ego_crazyswarm_bridge/status':String,'/task_hover_observer/status':String,
        '/our_ipc/task_preflight_status':String,
        '/ego_crazyswarm_bridge/deadman':Bool,'/our_ipc/rc_in':RCIn}
    subscribers=[rospy.Subscriber(topic,types.get(topic,rospy.AnyMsg),lambda m,t=topic:receive(t,m),queue_size=200) for topic in records]
    print('Read-only F0 capture: 2 s connection warmup, then %.0f s; keep vehicle stationary and RC Manual.'%args.duration,flush=True)
    warmup=time.monotonic()
    while not rospy.is_shutdown() and time.monotonic()-warmup<2:time.sleep(.02)
    with lock:started=time.monotonic();active=True
    while not rospy.is_shutdown() and time.monotonic()-started<args.duration:time.sleep(.05)
    with lock:active=False;duration=time.monotonic()-started
    master=rosgraph.Master(rospy.get_name());publishers,subs,services=master.getSystemState()
    graph=dict(publishers=publishers,subscribers=subs,services=services)
    for sub in subscribers:sub.unregister()
    result=evaluate(records,duration,params,graph,candidate)
    result['complete_duration']=duration>=args.duration
    result['ground_data_checks_passed'] &= result['complete_duration']
    for name,data in [('streams.json',records),('graph.json',graph),('report.json',result)]:
        (args.output/name).write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=True)+'\n')
    failed=[key for key,passed in result['checks'].items() if not passed]
    (args.output/'REPORT.md').write_text('# F0 ground data capture\n\nData checks: '+str(result['ground_data_checks_passed'])+
        '\n\nFlight approved: false. Physical prop-off/axes, airborne hover and guarded Land remain unverified.\n\n'+
        ('Failed checks:\n\n'+'\n'.join('- '+key for key in failed) if failed else 'All listed ground data checks passed.')+'\n')
    print(json.dumps(dict(ground_data_checks_passed=result['ground_data_checks_passed'],failed=failed,
        report=str(args.output/'report.json'),flight_approved=False),ensure_ascii=False),flush=True)
    return 0 if result['ground_data_checks_passed'] else 2


if __name__=='__main__':raise SystemExit(main())
