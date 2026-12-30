#!/usr/bin/env python3
"""Check that landing evidence never treats missing logs or airborne zero as success."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

import rosbag
import rospy
from crazyswarm.msg import GenericLogData
from nav_msgs.msg import Odometry
from std_msgs.msg import String

spec = importlib.util.spec_from_file_location('landing_analysis', Path(__file__).resolve().parents[1] / 'scripts/analyze_cf2_landing_bag.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class LandingAnalysisTest(unittest.TestCase):
    def bag_result(self, airborne_zero=False, confirmed=True):
        with tempfile.TemporaryDirectory(prefix='cf2_landing_analysis_') as temp:
            p = Path(temp) / 'test.bag'
            with rosbag.Bag(str(p), 'w') as bag:
                def write(topic, msg, t):
                    bag.write(topic, msg, rospy.Time.from_sec(t))
                write('/cf2/landing_status', String(data='BODYRATE_READY'), 100.)
                write('/ego_crazyswarm_bridge/state', String(data='TRACKING'), 100.)
                write('/ego_crazyswarm_bridge/state', String(data='LAND_REQUESTED'), 101.)
                if confirmed:
                    write('/cf2/landing_status', String(data='HIGH_LEVEL_CONFIRMED'), 101.2)
                t = 103.
                odom = Odometry()
                odom.pose.pose.position.z = .5 if airborne_zero else .05
                write('/mocap/odom', odom, t)
                log = GenericLogData()
                log.values = [0., 0., 0., 0., 0.]
                write('/cf2/hover', log, t)
                write('/ego_crazyswarm_bridge/state', String(data='TOUCHDOWN_UNVERIFIED'), 104.)
                write('/ego_crazyswarm_bridge/state', String(data='MOTOR_STOP_SENT_UNVERIFIED'), 104.1)
            return module.analyze(p)

    def test_airborne_zero_is_failure(self):
        result = self.bag_result(airborne_zero=True)
        self.assertEqual(result['result'], 'FAIL')
        self.assertAlmostEqual(result['first_airborne_zero']['height_m'], .5)

    def test_missing_onboard_confirmation_is_incomplete(self):
        self.assertEqual(self.bag_result(confirmed=False)['result'], 'INCOMPLETE')

    def test_complete_logs_are_evidence_not_physical_certification(self):
        result = self.bag_result()
        self.assertEqual(result['result'], 'EVIDENCE_COMPLETE')
        self.assertIn('not confirmation', result['note'])


if __name__ == '__main__':
    unittest.main()
