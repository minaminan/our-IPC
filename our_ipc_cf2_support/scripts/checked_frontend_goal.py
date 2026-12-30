#!/usr/bin/env python3
"""One bounded relative goal for the existing IPC A*/SFC frontend, when enabled."""
import argparse
import json
import math
import time


def evaluate_goal(offset,odom,bridge,entry,radio,guard,now,enabled,max_horizontal=2.00):
    values=list(offset);p=odom.get('position',[])
    checks=dict(stage_enabled=enabled is True,finite_offset=len(values)==3 and all(math.isfinite(x)for x in values),
        bounded_horizontal=len(values)==3 and math.hypot(values[0],values[1])<=max_horizontal,
        no_height_step=len(values)==3 and values[2]==0,
        fresh_odom=0<=now-odom.get('at',-1e9)<.12 and len(p)==3,
        tracking=bridge.get('state')=='TRACKING'and bridge.get('shadow_mode')is False and 0<=now-bridge.get('at',-1e9)<.30,
        ctbr_confirmed=entry.get('confirmed')is True and entry.get('state')=='CTBR_SOURCE_OBSERVED',
        healthy_radio=radio.get('transport_healthy')is True and radio.get('mocap_fresh')is True and 0<=now-radio.get('at',-1e9)<.30,
        unused_hold_defer=radio.get('last_update_deferred')is False,
        guard_budget=guard.get('enabled')is True and guard.get('land_request_claimed')is False and isinstance(guard.get('tracking_elapsed_s'),(int,float))
            and 0<=now-guard.get('at',-1e9)<.30 and guard.get('tracking_seconds',0)-guard['tracking_elapsed_s']>=5.)
    target=[p[i]+values[i]for i in range(3)]if len(p)==len(values)==3 else []
    checks['goal_inside_fence']=len(target)==3 and -2.8<=target[0]<=2.8 and -2.8<=target[1]<=2.8 and .50<=target[2]<=.60
    # The 2026-11-11 16:02 attempt failed the second `healthy_radio` re-check while
    # every recorded radio message was still healthy. Print the raw ages so the
    # next failure names the sub-condition instead of only the boolean.
    detail=dict(radio_age_s=round(now-radio.get('at',-1e9),3),
        radio_transport_healthy=radio.get('transport_healthy'),
        radio_mocap_fresh=radio.get('mocap_fresh'),
        guard_age_s=round(now-guard.get('at',-1e9),3),
        bridge_age_s=round(now-bridge.get('at',-1e9),3))
    return dict(passed=all(checks.values()),checks=checks,target=target,detail=detail)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--dx',type=float,default=.15);p.add_argument('--dy',type=float,default=0.);p.add_argument('--execute',action='store_true')
    # 2026-11-11 21:20: the operator typed `command` and then had ~5 s to start this
    # script; by then guard_budget had already fallen below 5 s and the goal was
    # dropped. --wait polls the same gate and publishes on the first tick where it
    # is open, so the publish landing inside the budget stops being a race.
    p.add_argument('--max-horizontal',type=float,default=4.6,help='max horizontal goal offset in meters')
    p.add_argument('--wait',type=float,default=0.,help='seconds to poll until every gate passes')
    a=p.parse_args();import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rospy.init_node('checked_frontend_goal',anonymous=True);latest={};subs=[]
    def status(name,m):
        try:value=json.loads(m.data)
        except ValueError:return
        value['at']=time.monotonic();latest[name]=value
    def odom(m):p=m.pose.pose.position;latest['odom']=dict(position=[p.x,p.y,p.z],at=time.monotonic())
    for key,topic in [('bridge','/ego_crazyswarm_bridge/status'),('entry','/cf2/bodyrate_entry_status'),('radio','/cf2/radio_schedule_status'),('guard','/f1_deadline_guard/status')]:subs.append(rospy.Subscriber(topic,String,lambda msg,key=key:status(key,msg),queue_size=5))
    subs.append(rospy.Subscriber('/mocap/odom',Odometry,odom,queue_size=5))
    def decide():return evaluate_goal([a.dx,a.dy,0.],*(latest.get(k,{})for k in ['odom','bridge','entry','radio','guard']),time.monotonic(),rospy.get_param('/checked_frontend/enabled',False),max_horizontal=a.max_horizontal)
    time.sleep(.5);decision=decide()
    print(json.dumps(decision,ensure_ascii=False),flush=True)
    if not decision['passed'] and a.wait>0:
        deadline=time.monotonic()+a.wait;last=None
        while not decision['passed'] and time.monotonic()<deadline:
            failed=tuple(k for k,v in decision['checks'].items() if not v)
            if failed!=last:
                print('waiting for: '+(', '.join(failed) if failed else '-'),flush=True);last=failed
            time.sleep(.1);decision=decide()
        print(json.dumps(decision,ensure_ascii=False),flush=True)
    if not decision['passed']:return 2
    if a.execute:
        # A stage-specific remap supplies this topic; the current ground and
        # first stationary profile leave frontend enabled=false.
        topic=rospy.get_param('/checked_frontend/goal_topic','/checked_frontend/goal')
        pub=rospy.Publisher(topic,PoseStamped,queue_size=1,latch=True);deadline=time.monotonic()+.5
        while pub.get_num_connections()==0 and time.monotonic()<deadline:time.sleep(.01)
        if pub.get_num_connections()==0:return 2
        # 2026-11-12 16:16: the gate passed, the subscriber appeared, and then a
        # single fresh_odom hiccup on the re-check below returned 2 without
        # publishing anything. IPC never saw a goal (dist_goal stayed 0.000 for
        # the whole sortie) and the aircraft hovered until the session ended.
        # A gate that closes for one tick is not a reason to drop the goal, so
        # keep re-checking inside the window the caller already asked to wait.
        retry_deadline=time.monotonic()+max(a.wait,5.0)
        while True:
            decision=decide()
            if decision['passed'] or time.monotonic()>=retry_deadline:break
            failed=tuple(k for k,v in decision['checks'].items() if not v)
            print('republish waiting for: '+(', '.join(failed) if failed else '-'),flush=True)
            time.sleep(.1)
        if not decision['passed']:print(json.dumps(decision,ensure_ascii=False));return 2
        msg=PoseStamped();msg.header.stamp=rospy.Time.now();msg.header.frame_id='world'
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=decision['target'];msg.pose.orientation.w=1
        pub.publish(msg);time.sleep(.2)
        print('published target %s'%(decision['target'],),flush=True)
    return 0


if __name__=='__main__':raise SystemExit(main())
