#!/usr/bin/env python3
"""Independent monotonic F1 deadline -> existing Land RPC; never sends setpoints."""
import argparse
import json
import math
from pathlib import Path
import threading
import time
import uuid


LAND_STATES={'LAND_REQUESTED','LANDING','TOUCHDOWN_UNVERIFIED','MOTOR_STOP_REQUESTED',
    'MOTOR_STOP_SENT_UNVERIFIED','LANDING_UNCONFIRMED','LAND_FAILED','EMERGENCY'}


class DeadlinePolicy:
    def __init__(self,tracking_s=2.,airborne_s=45.):
        if not all(math.isfinite(v) and v>0 for v in [tracking_s,airborne_s]):
            raise ValueError('deadlines must be finite and positive')
        self.tracking_s,self.airborne_s=tracking_s,airborne_s
        self.airborne_at=self.tracking_at=None
        self.claimed=False;self.exit_seen=False

    def odom(self,z,now):
        if math.isfinite(z) and z>=.4 and self.airborne_at is None:self.airborne_at=now

    def state(self,state,now):
        if state in LAND_STATES:self.exit_seen=True
        if state=='TRACKING' and self.tracking_at is None:self.tracking_at=now

    def claim(self,now):
        if self.claimed or self.exit_seen:return None
        deadlines=[]
        if self.airborne_at is not None:deadlines.append((self.airborne_at+self.airborne_s,'airborne_deadline'))
        if self.tracking_at is not None:deadlines.append((self.tracking_at+self.tracking_s,'tracking_deadline'))
        if not deadlines:return None
        deadline,reason=min(deadlines)
        if now<deadline:return None
        self.claimed=True
        return dict(reason=reason,deadline_steady_s=deadline,claimed_steady_s=now)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true',help='Call existing Land once at the deadline; default is dry-run')
    parser.add_argument('--tracking-seconds',type=float,default=2.)
    parser.add_argument('--airborne-seconds',type=float,default=45.)
    parser.add_argument('--log-dir',type=Path,required=True)
    args,_=parser.parse_known_args()
    policy=DeadlinePolicy(args.tracking_seconds,args.airborne_seconds)
    import rospy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    rospy.init_node('f1_deadline_guard',disable_signals=True)
    lock=threading.RLock();log_lock=threading.Lock()
    args.log_dir.mkdir(parents=True,exist_ok=True)
    log=(args.log_dir/('guard_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]+'.jsonl')).open('x',buffering=1)
    ready=False;state='';state_at=None;ground=None;rpc=None;rpc_started=None;timed_out=False;bridge_live=False
    odom_topic=rospy.get_param('~odom_topic','/mocap/odom')
    state_topic=rospy.get_param('~state_topic','/ego_crazyswarm_bridge/state')
    bridge_status_topic=rospy.get_param('~bridge_status_topic','/ego_crazyswarm_bridge/status')
    service=rospy.get_param('~land_service','/ego_crazyswarm_bridge/land')
    status_pub=rospy.Publisher('~status',String,queue_size=1,latch=True)

    def event(kind,**values):
        with log_lock:log.write(json.dumps(dict(kind=kind,steady_s=time.monotonic(),ros_s=rospy.Time.now().to_sec(),**values))+'\n')

    def on_odom(msg):
        nonlocal ground,ready
        now=time.monotonic();age=(rospy.Time.now()-msg.header.stamp).to_sec()
        z=msg.pose.pose.position.z
        if not math.isfinite(z) or not 0<=age<=.12:return
        with lock:
            if -.1<=z<=.25:ground=now
            if not ready and bridge_live and ground is not None and now-ground<.12 and state=='IDLE' and state_at is not None and now-state_at<=.6:
                ready=True;event('ready_on_ground');print('F1计时守护就绪：TRACKING后%g秒／首次z≥0.40 m后%g秒，先到即请求Land。'%(args.tracking_seconds,args.airborne_seconds),flush=True)
            if ready:policy.odom(z,now)

    def on_state(msg):
        nonlocal state,state_at
        with lock:
            state=msg.data;state_at=time.monotonic()
            if ready:policy.state(state,state_at)

    def on_bridge_status(msg):
        nonlocal bridge_live
        try:data=json.loads(msg.data)
        except (TypeError,ValueError):return
        with lock:
            bridge_live=data.get('mode')=='bodyrate' and data.get('shadow_mode') is False
            # State is latched; the 5 Hz status supplies the live heartbeat.
            if isinstance(data.get('state'),str):on_state(String(data=data['state']))

    def request_land():
        nonlocal rpc
        try:
            rospy.wait_for_service(service,timeout=1.)
            response=rospy.ServiceProxy(service,Trigger)()
            with lock:rpc=dict(success=response.success,message=response.message)
            event('land_rpc_response',**rpc)
            print('Land返回：'+json.dumps(rpc,ensure_ascii=False)+'；仍须确认实际下降／触地。',flush=True)
        except Exception as exc:
            with lock:rpc=dict(success=False,error=str(exc))
            event('land_rpc_error',**rpc)
            print('计时守护Land请求异常，请立即检查状态并使用人工备用Land：'+str(exc),flush=True)

    subscribers=[rospy.Subscriber(odom_topic,Odometry,on_odom,queue_size=1),
        rospy.Subscriber(state_topic,String,on_state,queue_size=1),
        rospy.Subscriber(bridge_status_topic,String,on_bridge_status,queue_size=1)]
    event('started',execute=args.execute,tracking_seconds=args.tracking_seconds,airborne_seconds=args.airborne_seconds)
    next_status=0.
    try:
        while not rospy.is_shutdown():
            now=time.monotonic()
            with lock:
                due=policy.claim(now) if ready else None
                if due:
                    event('land_deadline',execute=args.execute,**due)
                    print('\aF1计时到期：'+due['reason']+'，'+('请求已有Land。' if args.execute else 'dry-run，不调用服务。'),flush=True)
                    if args.execute:
                        rpc_started=now;threading.Thread(target=request_land,daemon=True).start()
                if rpc_started is not None and rpc is None and now-rpc_started>1.2 and not timed_out:
                    timed_out=True;event('land_response_not_yet_observed')
                    print('\aLand尚未返回：检查bridge／server状态，人工备用Land；本脚本不会恢复任务。',flush=True)
                if now>=next_status:
                    status=dict(enabled=args.execute,ready=ready,state=state,
                        state_age_s=now-state_at if state_at is not None else None,
                        tracking_seconds=args.tracking_seconds,airborne_seconds=args.airborne_seconds,
                        airborne_elapsed_s=now-policy.airborne_at if policy.airborne_at is not None else None,
                        tracking_elapsed_s=now-policy.tracking_at if policy.tracking_at is not None else None,
                        land_request_claimed=policy.claimed,exit_seen=policy.exit_seen,rpc=rpc,
                        rpc_pending_timeout=timed_out,log=str(Path(log.name)))
                    status_pub.publish(String(data=json.dumps(status)));next_status=now+.1
            time.sleep(.01)
    except KeyboardInterrupt:pass
    finally:
        event('stopped')
        for sub in subscribers:sub.unregister()
        log.close()


if __name__=='__main__':main()
