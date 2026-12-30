#!/usr/bin/env python3
"""Exact monotonic deadlines, missing data, single request and manual exit."""
import importlib.util
from pathlib import Path
import unittest

spec=importlib.util.spec_from_file_location('deadline_guard',Path(__file__).resolve().parents[1]/'scripts/f1_deadline_guard.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class GuardPolicyTest(unittest.TestCase):
    def test_no_ground_or_prehover_service_request(self):
        p=module.DeadlinePolicy();p.odom(.05,10)
        self.assertIsNone(p.claim(1000))

    def test_exact_45_seconds_survives_stale_or_missing_odom(self):
        p=module.DeadlinePolicy();p.odom(.4,100)
        self.assertIsNone(p.claim(144.999))
        self.assertEqual(p.claim(145)['reason'],'airborne_deadline')

    def test_exact_two_seconds_and_no_timer_reset(self):
        p=module.DeadlinePolicy();p.odom(.45,10);p.state('TRACKING',20);p.state('TRACKING',21)
        self.assertIsNone(p.claim(21.999))
        self.assertEqual(p.claim(22)['reason'],'tracking_deadline')
        self.assertIsNone(p.claim(100))

    def test_earlier_airborne_deadline_wins(self):
        p=module.DeadlinePolicy();p.odom(.45,100);p.state('TRACKING',144)
        self.assertEqual(p.claim(145)['reason'],'airborne_deadline')

    def test_manual_land_cancels_duplicate_request(self):
        for state in module.LAND_STATES:
            p=module.DeadlinePolicy();p.odom(.45,10);p.state('TRACKING',20);p.state(state,21)
            self.assertIsNone(p.claim(100))

    def test_bad_time_limits_and_nonfinite_position(self):
        for value in [0,-1,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):module.DeadlinePolicy(value,45)
        p=module.DeadlinePolicy();p.odom(float('nan'),0)
        self.assertIsNone(p.claim(100))


if __name__=='__main__':unittest.main()
