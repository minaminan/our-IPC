#!/usr/bin/env python3
"""Simulation-only legacy G01 goal entry, physical truth recording and RViz status."""
import csv
import hashlib
import json
from pathlib import Path
import threading
import time

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import AttitudeTarget
from nav_msgs.msg import Odometry, Path as PathMsg
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from scipy.spatial import cKDTree
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class Session:
    def __init__(self):
        self.lock=threading.RLock();self.odom=self.command=self.prediction=None
        self.tree=None;self.dynamic_tree=None;self.map_hash=None;
        self.body_radius=rospy.get_param("/our_ipc_node/body_radius_m",.07);self.local_map_at=0.;self.goal=self.goal_at=None
        self.origin=self.direction=None;self.reached_at=self.reached_since=None
        self.minimum_clearance=float('inf');self.peak_speed=0.;self.overshoot=0.;self.reason=''
        self.command_stamps=[];self.config_saved=False;self.actual_path=PathMsg()
        self.actual_path.header.frame_id='world'
        self.terminal_at=None;self.exit_after_reached=rospy.get_param("~exit_after_reached",False)
        self.auto_goal=rospy.get_param('~auto_goal',True)
        self.initial_goal=np.array([rospy.get_param('~goal_'+k,v) for k,v in zip('xyz',[0.,9.,1.])],float)
        output=rospy.get_param('~output_dir','')
        self.folder=Path(output).expanduser() if output else Path.home()/'.ros/cf2_g01'/str(time.time_ns())
        self.folder.mkdir(parents=True,exist_ok=True)
        if (self.folder/'trace.csv').exists():raise ValueError('output already contains trace.csv; use a new directory')
        self.start=rospy.Time.now().to_sec();self.stream=(self.folder/'trace.csv').open('w')
        self.writer=csv.writer(self.stream)
        self.writer.writerow(['t','x','y','z','vx','vy','vz','pred_x','pred_y','pred_z',
            'pred_vx','pred_vy','pred_vz','goal_x','goal_y','goal_z','thrust','wx','wy','wz',
            'clearance_m','odom_age_s','command_age_s'])
        self.goal_pub=rospy.Publisher('/cf2_g01/planner_goal',PoseStamped,queue_size=1)
        self.path_pub=rospy.Publisher('/cf2_g01/actual_path',PathMsg,queue_size=1)
        self.status_pub=rospy.Publisher('/cf2_g01/status',String,queue_size=1,latch=True)
        self.marker_pub=rospy.Publisher('/cf2_g01/markers',MarkerArray,queue_size=1)
        self.subs=[rospy.Subscriber('/cf2_g01/truth_odom',Odometry,self.on_odom,queue_size=1),
            rospy.Subscriber('/cf2_g01/cmd_bodyrate',AttitudeTarget,self.on_command,queue_size=100),
            rospy.Subscriber('/cf2_g01/predicted_state',PositionCommand,self.on_prediction,queue_size=1),
            rospy.Subscriber('/cf2_g01/local_map',PointCloud2,self.on_local_map,queue_size=1),
            rospy.Subscriber('/map_generator/global_cloud',PointCloud2,self.on_map,queue_size=1),
            rospy.Subscriber('/cf2_g01/goal',PoseStamped,self.on_goal,queue_size=1),
            rospy.Subscriber('/obs/cloud',PointCloud2,self.on_dynamic_map,queue_size=1)]
        self.timer=rospy.Timer(rospy.Duration(.02),self.tick);rospy.on_shutdown(self.close)
        rospy.loginfo('CF2 G01: closed-loop MPC + flatness; no Mode2 PID; output %s',self.folder)

    def on_odom(self,msg):
        with self.lock:self.odom=msg
    def on_command(self,msg):
        with self.lock:self.command=msg;self.command_stamps.append(msg.header.stamp.to_sec())
    def on_prediction(self,msg):
        with self.lock:self.prediction=msg
    def on_local_map(self,msg):
        with self.lock:self.local_map_at=rospy.Time.now().to_sec()
    def on_map(self,msg):
        with self.lock:
            if self.tree is not None:return
        points=np.array(list(point_cloud2.read_points(msg,field_names=('x','y','z'),skip_nans=True)),float)
        tree=cKDTree(points)
        with self.lock:self.tree=tree;self.map_hash=hashlib.sha256(msg.data).hexdigest()
    def on_dynamic_map(self,msg):
        points=np.array(list(point_cloud2.read_points(msg,field_names=('x','y','z'),skip_nans=True)),float)
        tree=cKDTree(points) if len(points) else None
        with self.lock:self.dynamic_tree=tree
    def on_goal(self,msg):
        if msg.header.frame_id not in ('world','/world'):return
        goal=np.array([msg.pose.position.x,msg.pose.position.y,msg.pose.position.z])
        if goal[2]==0.:goal[2]=self.initial_goal[2]
        if rospy.get_param('/our_ipc_node/astar/planar',False) and abs(goal[2]-self.initial_goal[2])>1e-6:
            rospy.logwarn('CF2 G01 fixed-height navigation rejects altitude changes');return
        if not np.isfinite(goal).all() or (goal<[-9.5,-9.5,.4]).any() or (goal>[9.5,9.5,2.4]).any():
            rospy.logwarn('CF2 G01 goal rejected: outside simulation envelope');return
        with self.lock:
            if self.odom is not None and self.config_saved:self.send_goal(goal)
    def send_goal(self,goal):
        self.goal=goal.copy();self.goal_at=rospy.Time.now().to_sec();self.reached_at=self.reached_since=None
        p=self.odom.pose.pose.position;self.origin=np.array([p.x,p.y,p.z]);d=goal-self.origin
        self.direction=d/max(np.linalg.norm(d),1e-9);self.overshoot=0.;self.reason=''
        msg=PoseStamped();msg.header.frame_id='world';msg.header.stamp=rospy.Time.now()
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=goal;msg.pose.orientation.w=1.
        self.goal_pub.publish(msg)
        with (self.folder/'goals.jsonl').open('a') as out:
            out.write(json.dumps(dict(time_s=self.goal_at-self.start,stamp_s=self.goal_at,goal=goal.tolist(),origin=self.origin.tolist()))+'\n')
        rospy.loginfo('CF2 G01 target: %.3f %.3f %.3f',*goal)
    def tick(self,_):
        with self.lock:
            if self.odom is None:return
            now=rospy.Time.now().to_sec();p=self.odom.pose.pose.position;v=self.odom.twist.twist.linear
            pos=np.array([p.x,p.y,p.z]);vel=np.array([v.x,v.y,v.z]);speed=float(np.linalg.norm(vel))
            clearance=float(self.tree.query(pos)[0]-self.body_radius) if self.tree is not None else None
            if self.dynamic_tree is not None:
                dynamic=float(self.dynamic_tree.query(pos)[0]-self.body_radius)
                clearance=dynamic if clearance is None else min(clearance,dynamic)
            ready=(self.tree is not None and self.command is not None and self.prediction is not None and
                   now-self.local_map_at<.5 and now-self.command.header.stamp.to_sec()<.15 and self.goal_pub.get_num_connections()>0)
            if ready and not self.config_saved:
                planner=rospy.get_param('/our_ipc_node');plant=rospy.get_param('/cf2_g01_plant')
                if not planner.get('simulation') or planner.get('bodyrate',{}).get('reference_outer_loop',False):
                    raise RuntimeError('G01 entry must use simulation and disable Mode2Controller')
                if abs(planner['hover_perc']-plant['hover_thrust'])>1e-8:raise RuntimeError('thrust calibration mismatch')
                (self.folder/'effective.yaml').write_text(yaml.safe_dump(dict(planner=planner,plant=plant),sort_keys=False))
                self.config_saved=True
            if ready and self.config_saved and self.auto_goal and self.goal is None and now-self.start>1.:
                self.send_goal(self.initial_goal)
            self.peak_speed=max(self.peak_speed,speed)
            if clearance is not None:self.minimum_clearance=min(self.minimum_clearance,clearance)
            if clearance is not None and clearance<=0:self.reason='sampled body collision'
            if not np.isfinite(pos).all() or pos[2]<.3 or pos[2]>2.5:self.reason='physical state outside vertical envelope'
            if self.goal is not None and now-self.odom.header.stamp.to_sec()>.3:self.reason='physical state stale or plant paused'
            if self.goal is not None and self.command is not None and now-self.command.header.stamp.to_sec()>.3:self.reason='controller command stale'
            if self.goal is not None:
                self.overshoot=max(self.overshoot,float(np.dot(pos-self.goal,self.direction)))
                distance=float(np.linalg.norm(pos-self.goal))
                if distance<.02 and speed<.03:
                    if self.reached_since is None:self.reached_since=now
                    if now-self.reached_since>=1. and self.reached_at is None:self.reached_at=now
                else:self.reached_since=None
            else:distance=None
            state='INTERRUPTED' if self.reason else ('REACHED' if self.reached_at else ('TRACKING' if self.goal is not None else 'WAITING_FOR_MAP_AND_GOAL'))
            if self.prediction is not None and self.command is not None:
                pred=self.prediction;cmd=self.command;goal=self.goal if self.goal is not None else pos
                self.writer.writerow([now-self.start,*pos,*vel,pred.position.x,pred.position.y,pred.position.z,
                    pred.velocity.x,pred.velocity.y,pred.velocity.z,*goal,cmd.thrust,
                    cmd.body_rate.x,cmd.body_rate.y,cmd.body_rate.z,clearance,
                    now-self.odom.header.stamp.to_sec(),now-cmd.header.stamp.to_sec()])
            pose=PoseStamped();pose.header=self.odom.header;pose.pose=self.odom.pose.pose
            if not self.actual_path.poses or now-self.actual_path.poses[-1].header.stamp.to_sec()>.095:
                self.actual_path.poses.append(pose);self.actual_path.header.stamp=pose.header.stamp;self.path_pub.publish(self.actual_path)
            stamps=self.command_stamps
            status=dict(state=state,reason=self.reason,time_s=now-self.start,start_unix_s=self.start,goal_distance_m=distance,
                reached_after_goal_s=self.reached_at-self.goal_at if self.reached_at else None,
                maximum_goal_overshoot_m=self.overshoot,maximum_speed_m_s=self.peak_speed,
                minimum_sampled_body_clearance_m=self.minimum_clearance if np.isfinite(self.minimum_clearance) else None,
                command_hz=(len(stamps)-1)/(stamps[-1]-stamps[0]) if len(stamps)>1 and stamps[-1]>stamps[0] else None,
                map_sha256=self.map_hash,output_dir=str(self.folder))
            self.status_pub.publish(String(data=json.dumps(status,allow_nan=False)))
            (self.folder/'summary.json').write_text(json.dumps(status,indent=2,allow_nan=False)+'\n');self.stream.flush()
            if self.goal is not None:
                marker=Marker();marker.header.frame_id='world';marker.header.stamp=rospy.Time.now()
                marker.ns='goal';marker.id=0;marker.type=Marker.TEXT_VIEW_FACING;marker.action=Marker.ADD
                marker.pose.position.x,marker.pose.position.y,marker.pose.position.z=pos+[0,0,.5]
                marker.pose.orientation.w=1.;marker.scale.z=.07;marker.color.a=1.;marker.color.r=.1;marker.color.g=.1;marker.color.b=.1
                marker.text='%s  %.2f m/s'%(state,speed);self.marker_pub.publish(MarkerArray(markers=[marker]))
            if self.exit_after_reached and state in ('REACHED','INTERRUPTED'):
                if self.terminal_at is None:self.terminal_at=now
                if now-self.terminal_at>.5:rospy.signal_shutdown('CF2 experiment terminal state: '+state)
    def close(self):
        self.timer.shutdown()
        with self.lock:self.stream.close()


if __name__=='__main__':
    rospy.init_node('cf2_g01_session');session=Session();rospy.spin()
