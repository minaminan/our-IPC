#!/usr/bin/env python3
"""Timestamp, dropout and takeover gates of the read-only hover observer."""
from collections import deque
import json
import math
import importlib.util
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from nav_msgs.msg import Odometry

path=Path(__file__).resolve().parents[1]/'scripts/task_hover_observer.py'
spec=importlib.util.spec_from_file_location('hover_observer',path)
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class HoverObserverTest(unittest.TestCase):
    def make(self):
        observer=module.HoverObserver.__new__(module.HoverObserver)
        observer.lock=threading.RLock();observer.state='IDLE';observer.bodyrate_seen=False
        observer.samples=deque();observer.last_hover=0.;observer.ready=False;observer.reason=''
        observer.last_firmware_stamp=None;observer.window=2.;observer.raw_max=60000.;observer.exponent=2.
        observer.feedback=Mock();observer.status=Mock();observer.odom=Odometry()
        observer.split_equilibrium=False;observer.instantaneous=Mock();observer.equilibrium=Mock()
        observer.odom.pose.pose.position.z=1.;observer.odom.pose.pose.orientation.w=1.
        return observer
    def feed(self,observer,count=45,offset=0.,start=0,thrust=None):
        for index in range(start,start+count):
            now=100.+offset+.05*index
            observer.odom.header.stamp=rospy.Time.from_sec(now-.01)
            message=SimpleNamespace(header=SimpleNamespace(stamp=rospy.Time.from_sec(1.+.05*index)),
                values=[39000.]*5+[3825.,0.])
            if thrust is not None:message.values[0]=60000.*math.sqrt(thrust(index))
            with patch.object(module.time,'monotonic',return_value=now),patch.object(module.rospy.Time,'now',return_value=rospy.Time.from_sec(now)):
                observer.on_hover(message)
    def test_firmware_uptime_is_not_ros_epoch(self):
        observer=self.make();self.feed(observer)
        self.assertTrue(observer.ready)
        output=observer.feedback.publish.call_args[0][0]
        self.assertAlmostEqual(output.thrust,.65**2)
        self.assertGreater(output.header.stamp.to_sec(),100.)
        self.assertEqual(output.header.frame_id,'normalized_hover_observation_receipt_time')
    def test_telemetry_gap_requires_new_complete_window(self):
        observer=self.make();self.feed(observer)
        self.feed(observer,count=1,offset=1.,start=45)
        self.assertFalse(observer.ready);self.assertEqual(len(observer.samples),1)
    def test_duplicate_firmware_time_does_not_refresh_observation(self):
        observer=self.make();self.feed(observer)
        count=observer.feedback.publish.call_count
        self.feed(observer,count=1,start=44)
        self.assertFalse(observer.ready);self.assertEqual(observer.feedback.publish.call_count,count)
    def test_takeover_latches_prehover_output_off(self):
        observer=self.make();self.feed(observer)
        observer.on_bodyrate(None);count=observer.feedback.publish.call_count
        observer.state='WAITING_FOR_TRAJECTORY';self.feed(observer,start=45)
        self.assertFalse(observer.ready);self.assertEqual(observer.feedback.publish.call_count,count)
    def test_moving_vehicle_cannot_supply_equilibrium_seed(self):
        observer=self.make();observer.odom.twist.twist.linear.x=.2;self.feed(observer)
        self.assertFalse(observer.ready);observer.feedback.publish.assert_not_called()
    def test_tick_revokes_stale_readiness(self):
        observer=self.make();self.feed(observer)
        with patch.object(module.time,'monotonic',return_value=103.):observer.tick(None)
        self.assertFalse(observer.ready)
        report=json.loads(observer.status.publish.call_args[0][0].data)
        self.assertFalse(report['window_diagnostics_current'])
    def test_diagnostics_explain_the_existing_ready_window(self):
        observer=self.make();self.feed(observer)
        with patch.object(module.time,'monotonic',return_value=102.21):observer.tick(None)
        report=json.loads(observer.status.publish.call_args[0][0].data)
        self.assertTrue(report['ready']);self.assertTrue(report['window_diagnostics_current'])
        self.assertTrue(all(report['window_diagnostics']['checks'].values()))
        self.assertAlmostEqual(report['window_diagnostics']['input_span'],0.)
    def test_bad_hover_cannot_advertise_a_current_good_diagnostic_window(self):
        observer=self.make();self.feed(observer)
        observer.odom.pose.pose.position.z=.1;self.feed(observer,count=1,start=45)
        with patch.object(module.time,'monotonic',return_value=102.26):observer.tick(None)
        report=json.loads(observer.status.publish.call_args[0][0].data)
        self.assertFalse(report['ready']);self.assertIsNone(report['window_diagnostics'])
        self.assertFalse(report['window_diagnostics_current'])

    def test_split_stream_keeps_raw_values_while_equilibrium_uses_window_mean(self):
        observer=self.make();observer.split_equilibrium=True
        self.feed(observer,thrust=lambda i:.42+(.003 if i%2 else -.003))
        self.assertTrue(observer.ready)
        self.assertEqual(observer.instantaneous.publish.call_count,45)
        raw=observer.instantaneous.publish.call_args[0][0]
        mean=observer.equilibrium.publish.call_args[0][0]
        self.assertEqual(raw.header.frame_id,'normalized_hover_input_receipt_time')
        self.assertEqual(mean.header.frame_id,'normalized_hover_equilibrium_window_mean_receipt_time')
        self.assertAlmostEqual(raw.thrust,.417)
        self.assertAlmostEqual(mean.thrust,sum(s[1] for s in observer.samples)/len(observer.samples))
        self.assertGreater(abs(raw.thrust-mean.thrust),.002)

    def test_split_does_not_fill_a_gap_and_mean_waits_for_original_full_window(self):
        observer=self.make();observer.split_equilibrium=True;self.feed(observer)
        previous=observer.equilibrium.publish.call_count
        with patch.object(module.time,'monotonic',return_value=103.):observer.tick(None)
        self.assertFalse(observer.ready)
        self.assertEqual(observer.equilibrium.publish.call_count,previous)
        self.feed(observer,count=1,offset=1.,start=45)
        self.assertEqual(observer.instantaneous.publish.call_count,46)
        self.assertEqual(observer.equilibrium.publish.call_count,previous)
        self.feed(observer,count=44,offset=1.,start=46)
        self.assertTrue(observer.ready)
        self.assertGreater(observer.equilibrium.publish.call_count,previous)

    def test_split_still_rejects_unstable_window_without_holding_a_mean(self):
        observer=self.make();observer.split_equilibrium=True
        self.feed(observer,thrust=lambda i:.42+(.01 if i%2 else -.01))
        self.assertFalse(observer.ready)
        self.assertEqual(observer.instantaneous.publish.call_count,45)
        observer.equilibrium.publish.assert_not_called()

    def test_split_ground_motion_and_takeover_cannot_create_fresh_input(self):
        for blocked in ['ground','moving','bodyrate']:
            observer=self.make();observer.split_equilibrium=True
            if blocked=='ground':observer.odom.pose.pose.position.z=.1
            elif blocked=='moving':observer.odom.twist.twist.linear.x=.2
            else:observer.on_bodyrate(None)
            self.feed(observer)
            observer.instantaneous.publish.assert_not_called()
            observer.equilibrium.publish.assert_not_called()


if __name__=='__main__':unittest.main()
