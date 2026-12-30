#!/usr/bin/env python3
"""Read-only pre-takeover hover telemetry -> normalized thrust observation.

Publishes observations only; it never sends a setpoint or calls a flight service.
Firmware log header is not assumed to be ROS epoch; receipt time is explicit.
"""
from collections import deque
import json
import math
import threading
import time

import rospy
from crazyswarm.msg import GenericLogData
from mavros_msgs.msg import AttitudeTarget
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class HoverObserver:
    def __init__(self):
        self.lock=threading.RLock();self.odom=None;self.state='';self.state_received=0
        self.bodyrate_seen=False;self.samples=deque();self.last_hover=0.;self.reason='waiting for telemetry';self.ready=False
        self.last_firmware_stamp=None
        self.window_diagnostics=None
        self.window=rospy.get_param('~window',2.0)
        self.raw_max=rospy.get_param('~raw_max',60000.)
        self.exponent=rospy.get_param('~exponent',2.)
        self.split_equilibrium=rospy.get_param('~split_equilibrium',False)
        if self.window<2 or self.raw_max<=0 or self.exponent<=0:raise ValueError('invalid hover observation settings')
        self.feedback=rospy.Publisher('~feedback',AttitudeTarget,queue_size=1)
        if self.split_equilibrium:
            self.instantaneous=rospy.Publisher('~instantaneous',AttitudeTarget,queue_size=1)
            self.equilibrium=rospy.Publisher('~equilibrium',AttitudeTarget,queue_size=1)
        self.status=rospy.Publisher('~status',String,queue_size=1,latch=True)
        self.subs=[rospy.Subscriber(rospy.get_param('~odom_topic','/mocap/odom'),Odometry,self.on_odom,queue_size=1),
                   rospy.Subscriber(rospy.get_param('~state_topic','/ego_crazyswarm_bridge/state'),String,self.on_state,queue_size=1),
                   rospy.Subscriber(rospy.get_param('~bodyrate_topic','/cf2/cmd_bodyrate'),AttitudeTarget,self.on_bodyrate,queue_size=1),
                   rospy.Subscriber(rospy.get_param('~hover_topic','/cf2/hover'),GenericLogData,self.on_hover,queue_size=1)]
        self.timer=rospy.Timer(rospy.Duration(.1),self.tick)

    def on_odom(self,msg):
        with self.lock:self.odom=msg
    def on_state(self,msg):
        with self.lock:self.state=msg.data;self.state_received=time.monotonic()
    def on_bodyrate(self,msg):
        with self.lock:
            self.bodyrate_seen=True;self.ready=False;self.reason='bodyrate execution observed; prehover output stopped'
            self.window_diagnostics=None
    def on_hover(self,msg):
        with self.lock:
            self.window_diagnostics=None
            now=time.monotonic();stamp=rospy.Time.now()
            if self.bodyrate_seen or self.state not in ('IDLE','WAITING_FOR_TRAJECTORY'):
                self.samples.clear();self.ready=False;self.reason='not pre-takeover high-level hover';return
            values=list(msg.values)
            firmware_stamp=msg.header.stamp.to_sec()
            if not math.isfinite(firmware_stamp) or firmware_stamp<=0 or (self.last_firmware_stamp is not None and firmware_stamp<=self.last_firmware_stamp):
                self.samples.clear();self.ready=False;self.reason='non-increasing firmware timestamp';return
            if self.last_firmware_stamp is not None and firmware_stamp-self.last_firmware_stamp>.35:self.samples.clear()
            self.last_firmware_stamp=firmware_stamp
            if len(values)!=7 or not all(math.isfinite(v) for v in values) or not 0<values[0]<=self.raw_max:
                self.samples.clear();self.ready=False;self.reason='invalid seven-field hover telemetry';return
            odom=self.odom
            if odom is None or not 0<=(stamp-odom.header.stamp).to_sec()<.12:
                self.samples.clear();self.ready=False;self.reason='stale odometry';return
            p=odom.pose.pose.position;v=odom.twist.twist.linear;q=odom.pose.pose.orientation
            state_values=[p.x,p.y,p.z,v.x,v.y,v.z,q.x,q.y,q.z,q.w]
            if not all(math.isfinite(x) for x in state_values) or p.z<.4 or math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)>.10 or abs(v.z)>.05:
                self.samples.clear();self.ready=False;self.reason='not a stable airborne hover';return
            if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.1 or 1-2*(q.x*q.x+q.y*q.y)<math.cos(math.radians(10)):
                self.samples.clear();self.ready=False;self.reason='invalid or tilted hover attitude';return
            if self.last_hover and now-self.last_hover>.15:self.samples.clear()
            self.last_hover=now
            u=(values[0]/self.raw_max)**self.exponent
            if getattr(self,'split_equilibrium',False):
                # Receipt-stamped raw input: never a held/filtered window mean.
                current=AttitudeTarget();current.header.stamp=stamp
                current.header.frame_id='normalized_hover_input_receipt_time'
                current.type_mask=AttitudeTarget.IGNORE_ATTITUDE;current.thrust=u
                self.instantaneous.publish(current)
            self.samples.append((now,u,values[5],p.x,p.y,p.z))
            while self.samples and now-self.samples[0][0]>self.window+.1:self.samples.popleft()
            enough=len(self.samples)>=30 and now-self.samples[0][0]>=self.window
            spans=[max(s[k] for s in self.samples)-min(s[k] for s in self.samples) for k in range(1,6)]
            self.ready=enough and spans[0]<.01 and spans[1]<50 and math.sqrt(sum(x*x for x in spans[2:]))<.10
            # Read-only explanation of the existing predicate. No new gate.
            self.window_diagnostics=dict(sample_count=len(self.samples),covered_s=now-self.samples[0][0],
                input_span=spans[0],voltage_span_mv=spans[1],position_span_norm_m=math.sqrt(sum(x*x for x in spans[2:])),
                checks=dict(at_least_30_samples=len(self.samples)>=30,covered_at_least_2s=now-self.samples[0][0]>=self.window,
                    input_span_below_0p01=spans[0]<.01,voltage_span_below_50mv=spans[1]<50,
                    position_span_below_0p10m=math.sqrt(sum(x*x for x in spans[2:]))<.10))
            self.reason='ready' if self.ready else 'collecting consistent hover window'
            if self.ready:
                if getattr(self,'split_equilibrium',False):
                    # Same complete consistency window and motion guards; this
                    # mean is an equilibrium estimate, not a dynamic input.
                    estimate=AttitudeTarget();estimate.header.stamp=stamp
                    estimate.header.frame_id='normalized_hover_equilibrium_window_mean_receipt_time'
                    estimate.type_mask=AttitudeTarget.IGNORE_ATTITUDE
                    estimate.thrust=sum(s[1] for s in self.samples)/len(self.samples)
                    self.equilibrium.publish(estimate)
                observation=AttitudeTarget();observation.header.stamp=stamp
                observation.header.frame_id='normalized_hover_observation_receipt_time'
                observation.type_mask=AttitudeTarget.IGNORE_ATTITUDE;observation.thrust=u
                self.feedback.publish(observation)
    def tick(self,_):
        with self.lock:
            if self.ready and time.monotonic()-self.last_hover>.15:
                self.ready=False;self.reason='hover telemetry stopped'
            self.status.publish(String(data=json.dumps(dict(ready=self.ready,reason=self.reason,samples=len(self.samples),
                bodyrate_seen=self.bodyrate_seen,bridge_state=self.state,
                header_semantics='ROS receipt time; not firmware execution timestamp',
                raw_max=self.raw_max,exponent=self.exponent,
                split_equilibrium=getattr(self,'split_equilibrium',False),
                last_eligible_hover_age_s=time.monotonic()-self.last_hover if self.last_hover else None,
                window_diagnostics_current=getattr(self,'window_diagnostics',None) is not None
                    and bool(self.last_hover) and time.monotonic()-self.last_hover<=.15,
                window_diagnostics=getattr(self,'window_diagnostics',None)))))


if __name__=='__main__':
    rospy.init_node('task_hover_observer');observer=HoverObserver();rospy.spin()
