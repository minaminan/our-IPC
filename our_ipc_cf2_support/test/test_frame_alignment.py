#!/usr/bin/env python3
"""Synthetic identifiability tests; not a physical calibration acceptance."""
import importlib.util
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
    'frame_alignment', Path(__file__).resolve().parents[1]/'scripts/diagnose_cf2_frame_alignment.py')
frame = importlib.util.module_from_spec(spec)
spec.loader.exec_module(frame)


def synthetic_poses(c=None, gravity=None, yaw_only=False, noise=0.):
    c = Rotation.identity() if c is None else c
    gravity = np.array([0., 0., 1.]) if gravity is None else np.asarray(gravity, dtype=float)
    gravity /= np.linalg.norm(gravity)
    angles = ([[0, 0, i*30] for i in range(6)] if yaw_only else
              [[0,0,0],[25,0,0],[-25,0,0],[0,25,0],[0,-25,0],[0,0,90]])
    marker = Rotation.from_euler('xyz', angles, degrees=True)
    acc = c.inv().apply(marker.inv().apply(gravity))
    rng = np.random.RandomState(37)
    acc += rng.normal(size=acc.shape)*noise
    return [dict(marker_quaternion_xyzw=q.tolist(),acceleration_g=a.tolist())
            for q,a in zip(marker.as_quat(),acc)]


class FrameAlignmentTest(unittest.TestCase):
    def test_extracts_independent_stationary_poses_from_bag(self):
        transform=Rotation.from_euler('xyz',[2,-1,.5],degrees=True)
        gravity=np.array([.01,-.02,1.]);gravity/=np.linalg.norm(gravity)
        poses=synthetic_poses(transform,gravity)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'six_holds.bag'
            with rosbag.Bag(str(path),'w') as bag:
                for group,p in enumerate(poses):
                    for i in range(700):
                        t=1000.+group*8+i*.01
                        stamp=rospy.Time.from_sec(t)
                        msg=Odometry()
                        q=msg.pose.pose.orientation
                        q.x,q.y,q.z,q.w=p['marker_quaternion_xyzw']
                        bag.write('/mocap/odom',msg,stamp)
                        if i%10==0:
                            imu=GenericLogData();imu.values=p['acceleration_g']
                            rate=GenericLogData();rate.values=[0]*6
                            bag.write('/cf2/imu_diag',imu,stamp)
                            bag.write('/cf2/rate_diag',rate,stamp)
                        if i%20==0:
                            sup=GenericLogData();sup.values=[0x201]
                            bag.write('/cf2/supervisor',sup,stamp)
            selected,source=frame.extract_poses(str(path))
            self.assertEqual(len(selected),6,source)
            self.assertFalse(source['armed_observed'])
            result=frame.diagnose_poses(selected)
            self.assertTrue(result['fit_identifiable'],result)
            estimate=Rotation.from_quat(result['candidate_marker_from_body_quaternion_xyzw'])
            self.assertLess(np.degrees((estimate.inv()*transform).magnitude()),.001)

    def test_stationary_diagnostic_can_use_sparse_logs_without_accepting_motion(self):
        # Continuous stationary mocap gives evidence through a telemetry gap.
        # This is not the separate 0.35s flight/ground continuity acceptance.
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'sparse_rest.bag'
            with rosbag.Bag(str(path),'w') as bag:
                for i in range(1200):
                    t=1000.+i*.01;stamp=rospy.Time.from_sec(t)
                    od=Odometry();od.pose.pose.orientation.w=1
                    bag.write('/mocap/odom',od,stamp)
                    if i%10==0 and i%200 not in range(50,110):
                        imu=GenericLogData();imu.values=[0,0,1]
                        rate=GenericLogData();rate.values=[0]*6
                        bag.write('/cf2/imu_diag',imu,stamp)
                        bag.write('/cf2/rate_diag',rate,stamp)
                    if i%20==0:
                        sup=GenericLogData();sup.values=[0x201]
                        bag.write('/cf2/supervisor',sup,stamp)
            poses,source=frame.extract_poses(str(path))
            self.assertEqual(len(poses),1,source)
            self.assertGreater(poses[0]['max_gaps_odom_accel_gyro_s'][1],.35)
            strict,_=frame.extract_poses(str(path),log_gap_max_s=.35)
            self.assertFalse(strict)
            self.assertFalse(frame.diagnose_poses(poses)['fit_identifiable'])

    def test_separates_body_frame_rotation_and_world_tilt(self):
        expected = Rotation.from_euler('xyz',[2,-1,.5],degrees=True)
        gravity = np.array([.01,-.02,1.]);gravity/=np.linalg.norm(gravity)
        result = frame.diagnose_poses(synthetic_poses(expected,gravity))
        self.assertTrue(result['fit_identifiable'],result)
        fitted = Rotation.from_quat(result['candidate_marker_from_body_quaternion_xyzw'])
        self.assertLess(np.degrees((fitted.inv()*expected).magnitude()),.001)
        self.assertLess(np.linalg.norm(np.array(result['candidate_world_gravity_unit'])-gravity),1e-5)
        self.assertFalse(result['ready_to_apply'])

    def test_noise_does_not_require_a_perfect_level_or_exact_pose_angle(self):
        expected = Rotation.from_euler('xyz',[-2.5,.8,-.4],degrees=True)
        result = frame.diagnose_poses(synthetic_poses(expected,[.02,.01,1.],noise=.0005))
        self.assertTrue(result['fit_identifiable'],result)
        fitted=Rotation.from_quat(result['candidate_marker_from_body_quaternion_xyzw'])
        self.assertLess(np.degrees((fitted.inv()*expected).magnitude()),.15)

    def test_one_pose_does_not_determine_a_correction(self):
        result=frame.diagnose_poses(synthetic_poses()[:1])
        self.assertFalse(result['fit_identifiable'])
        self.assertNotIn('candidate_marker_from_body_quaternion_xyzw',result)

    def test_repeating_same_pose_does_not_increase_observability(self):
        result=frame.diagnose_poses(synthetic_poses()[:1]*6)
        self.assertFalse(result['fit_identifiable'])
        self.assertEqual(result['independent_pose_count'],1)

    def test_one_duplicate_among_six_is_not_an_independent_pose(self):
        poses=synthetic_poses()
        poses[-1]=dict(poses[0])
        result=frame.diagnose_poses(poses)
        self.assertFalse(result['fit_identifiable'])
        self.assertEqual(result['independent_pose_count'],5)
        self.assertNotIn('candidate_marker_from_body_quaternion_xyzw',result)

    def test_only_yaw_is_rank_deficient_even_with_six_distinct_headings(self):
        result=frame.diagnose_poses(synthetic_poses(yaw_only=True))
        self.assertFalse(result['fit_identifiable'])

    def test_pose_dependent_marker_error_is_not_a_constant_rotation(self):
        poses=synthetic_poses()
        q=Rotation.from_quat(poses[2]['marker_quaternion_xyzw'])
        poses[2]['marker_quaternion_xyzw']=(q*Rotation.from_euler('y',8,degrees=True)).as_quat().tolist()
        result=frame.diagnose_poses(poses)
        self.assertFalse(result['fit_identifiable'],result)
        self.assertNotIn('candidate_marker_from_body_quaternion_xyzw',result)


if __name__=='__main__':
    unittest.main()
