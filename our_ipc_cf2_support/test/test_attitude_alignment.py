#!/usr/bin/env python3
"""Synthetic log checks for detecting a reversed sensor axis and zero offset."""
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
import rosbag
import rospy
from crazyswarm.msg import GenericLogData
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation


spec = importlib.util.spec_from_file_location(
    "alignment", Path(__file__).resolve().parents[1] / "scripts/analyze_cf2_attitude_alignment.py")
alignment = importlib.util.module_from_spec(spec)
spec.loader.exec_module(alignment)


def create_bag(path, invert_pitch=False, offset_roll=0.0, attitude_dropout=False,
               mocap_pitch_step=False, common_static_tilt=False, gyro_dropout=False,
               marker_body_rpy_deg=None):
    epoch = 1000.0
    with rosbag.Bag(str(path), "w") as bag:
        for i in range(4200):
            t = i*.01
            angles, gyro = np.zeros(3), np.zeros(3)
            if common_static_tilt and t < 8:
                angles = np.array([5., -3., 0.])
            if 10 <= t < 40:
                axis = min(2, int((t-10)//10))
                phase = t - (10+axis*10)
                angles[axis] = 15*math.sin(2*math.pi*phase/10)
                gyro[axis] = 15*2*math.pi/10*math.cos(2*math.pi*phase/10)
            mocap = Rotation.from_euler("xyz", [offset_roll, 0, 0], degrees=True) * Rotation.from_euler("xyz", angles, degrees=True)
            if mocap_pitch_step and 2 <= t < 8:
                mocap = Rotation.from_euler("xyz", [0, 1.5, 0], degrees=True) * mocap
            if marker_body_rpy_deg is not None:
                mocap=mocap*Rotation.from_euler('xyz',marker_body_rpy_deg,degrees=True).inv()
            q = mocap.as_quat()
            msg = Odometry()
            msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q
            stamp = rospy.Time.from_sec(epoch+t)
            bag.write("/mocap/odom", msg, stamp)
            if i % 10 == 0:
                onboard = GenericLogData()
                onboard.values = [angles[0], -angles[1], angles[2], 0, 0, 0]
                rate = GenericLogData()
                rate.values = [0, 0, 0, gyro[0], -gyro[1] if invert_pitch else gyro[1], gyro[2]]
                stamp = rospy.Time.from_sec(epoch+t+.03)
                if not (attitude_dropout and 1 <= t < 1.6):
                    bag.write("/cf2/attitude_diag", onboard, stamp)
                if not (gyro_dropout and 1 <= t < 1.8):
                    bag.write("/cf2/rate_diag", rate, stamp)
                acceleration = GenericLogData()
                acceleration.values = Rotation.from_euler("xyz", angles, degrees=True).inv().apply([0,0,1]).tolist()
                bag.write("/cf2/imu_diag", acceleration, stamp)
                supervisor = GenericLogData()
                supervisor.values = [0]
                bag.write("/cf2/supervisor", supervisor, stamp)


class AlignmentTest(unittest.TestCase):
    def test_existing_mounting_correction_is_applied_on_the_right(self):
        correction=[.8804160853730318,.20653672898846842,-2.2967054964692597]
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'mounted_marker.bag'
            create_bag(path,common_static_tilt=True,marker_body_rpy_deg=correction)
            raw=alignment.analyze(str(path))
            self.assertGreater(raw['baseline']['relative_rotation_magnitude_deg'],2.)
            result=alignment.analyze(str(path),marker_body_rpy_deg=correction)
            self.assertLess(result['baseline']['relative_rotation_magnitude_deg'],1e-6)
            self.assertTrue(result['ground_check_valid'],result)
            self.assertEqual(result['marker_body_correction_rpy_deg'],correction)

    def test_pairing_gap_does_not_claim_missing_attitude_messages(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"gyro_gap.bag"
            create_bag(path, gyro_dropout=True)
            result = alignment.analyze(str(path))
            baseline = result['baseline']
            self.assertGreater(baseline['max_valid_sample_gap_s'], .35)
            self.assertGreater(baseline['rejected_samples']['unmatched_odom_or_gyro'], 0)
            attitude = result['baseline_telemetry']['/cf2/attitude_diag']
            self.assertLess(attitude['max_receive_gap_s'], .101)
            self.assertTrue(any('配对空窗' in x for x in baseline['failure_reasons']))
            self.assertFalse(result['ground_check_valid'])

    def test_mocap_only_step_is_distinguished_from_stable_imu(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"mocap_step.bag"
            create_bag(path, mocap_pitch_step=True)
            result = alignment.analyze(str(path))
            sources = result['baseline_source_diagnostics']['sources']
            self.assertGreater(sources['mocap']['rotation_scatter_p90_deg'], .5)
            self.assertLess(sources['onboard']['rotation_scatter_p90_deg'], .01)
            self.assertGreater(sources['gravity']['mocap_tilt_disagreement_median_deg'], 1.)
            self.assertLess(sources['gravity']['onboard_tilt_disagreement_median_deg'], .01)
            self.assertFalse(result['ground_check_valid'])

    def test_shared_physical_tilt_is_not_a_frame_disagreement(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"tilted.bag"
            create_bag(path, common_static_tilt=True)
            result = alignment.analyze(str(path))
            sources = result['baseline_source_diagnostics']['sources']
            self.assertAlmostEqual(sources['gravity']['roll_pitch_median_deg'][0], 5.)
            self.assertLess(sources['gravity']['mocap_tilt_disagreement_median_deg'], .01)
            self.assertLess(sources['gravity']['onboard_tilt_disagreement_median_deg'], .01)
            self.assertLess(result['baseline']['relative_rotation_magnitude_deg'], .01)

    def test_telemetry_gaps_use_uptime_differences_not_clock_epochs(self):
        rows = {'/rate': [(1000.01, 50.0), (1000.12, 50.1),
                          (1000.21, 50.2), (1000.72, 50.7)]}
        result = alignment.telemetry_timing(rows, 1000, 1001)['/rate']
        self.assertAlmostEqual(result['median_firmware_interval_s'], .1)
        self.assertAlmostEqual(result['max_firmware_gap_s'], .5)
        self.assertAlmostEqual(result['receive_minus_uptime_span_s'], .01)
        self.assertEqual(result['estimated_missing_intervals'], 4)
        unknown = alignment.telemetry_timing({'/rate': [(1, 0), (2, 0)]}, 0, 3)
        self.assertNotIn('estimated_missing_intervals', unknown['/rate'])

    def test_matching_axes_and_disarmed_status(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"correct.bag"
            create_bag(path)
            result = alignment.analyze(str(path))
            self.assertLess(np.linalg.norm(result["baseline"]["mocap_minus_onboard_rotation_deg"]), .01)
            self.assertFalse(result["supervisor_armed_observed"])
            self.assertTrue(result["ground_check_valid"])
            self.assertLess(np.linalg.norm(result["gravity_reference"]["gravity_roll_pitch_deg"]), .01)
            self.assertTrue(all(axis["correlation"] > .99 for axis in result["axes"]))
            self.assertTrue(all(axis["result"] == "方向/幅值基本一致" for axis in result["axes"]))

    def test_reversed_pitch_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"wrong_pitch.bag"
            create_bag(path, invert_pitch=True)
            result = alignment.analyze(str(path))
            self.assertLess(result["axes"][1]["correlation"], -.99)
            self.assertNotEqual(result["axes"][1]["result"], "方向/幅值基本一致")
            self.assertFalse(result["ground_check_valid"])

    def test_static_frame_offset_is_detected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"offset.bag"
            create_bag(path, offset_roll=5)
            result = alignment.analyze(str(path))
            self.assertAlmostEqual(result["baseline"]["mocap_minus_onboard_rotation_deg"][0], 5, places=3)
            self.assertTrue(any("超过2度" in reason for reason in result["baseline"]["failure_reasons"]))
            self.assertFalse(result["ground_check_valid"])

    def test_logging_gap_reports_offset_without_accepting_baseline(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"log_gap.bag"
            create_bag(path, offset_roll=5, attitude_dropout=True)
            result = alignment.analyze(str(path))
            baseline = result["baseline"]
            self.assertGreater(baseline["duration_s"], 5)
            self.assertGreater(baseline["max_valid_sample_gap_s"], .35)
            self.assertAlmostEqual(baseline["mocap_minus_onboard_rotation_deg"][0], 5, places=3)
            self.assertTrue(any("配对空窗" in reason for reason in baseline["failure_reasons"]))
            self.assertTrue(any("超过2度" in reason for reason in baseline["failure_reasons"]))
            self.assertFalse(result["ground_check_valid"])


if __name__ == "__main__":
    unittest.main()
