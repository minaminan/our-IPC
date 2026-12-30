#!/usr/bin/env python3
"""Real bridge fault/landing state machine; mock only ROS service transport.
No ROS master, bridge node, radio or vehicle is started.
"""
import importlib.util
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

path = Path(__file__).resolve().parents[1] / 'ctbr_runtime/ego_crazyswarm_bridge.py'
spec = importlib.util.spec_from_file_location('task_bridge_contract', path)
bridge_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge_module)


class ImmediateThread:
    def __init__(self, target, args, daemon):
        self.target, self.args = target, args
    def start(self):
        self.target(*self.args)


class TaskBridgeContractTest(unittest.TestCase):
    def make_bridge(self):
        b = bridge_module.EgoCrazyswarmBridge.__new__(bridge_module.EgoCrazyswarmBridge)
        b._lock = threading.RLock()
        b._mode, b._shadow, b._state = 'bodyrate', False, 'TRACKING'
        b._bodyrate_control_started = b._bodyrate_handoff_done = True
        b._emergency_latched = b._landing_transition_active = b._output_suppressed = False
        b._tracking_enabled = True
        b._landing_generation = 0
        b._hold_setpoint = ([0,0,1],0)
        b._land_height, b._land_duration, b._service_timeout = .05, 2.5, .5
        b._land_service_name = '/test/cf2/land'
        b._server_landing_stage = 'BODYRATE_READY'
        b._crazyswarm_command_connected_locked = lambda: True
        b.states, b.rpc_calls = [], []
        def state(value, reason):
            b._state = value; b.states.append(value)
        def rpc(*args):
            self.assertTrue(b._output_suppressed)
            b.rpc_calls.append(args)
        b._set_state_locked = state
        b._land_proxy = rpc
        b._call_service_with_timeout = lambda label, call: (True, call(), '', False)
        return b

    def test_fault_suppresses_before_single_guarded_land_rpc(self):
        b = self.make_bridge()
        msg = SimpleNamespace(data='task MPC CTBR: MPC QP invalid or failed')
        with patch.object(bridge_module.rospy, 'wait_for_service'), \
             patch.object(bridge_module.threading, 'Thread', ImmediateThread):
            for _ in range(5): b._bodyrate_safety_callback(msg)
        self.assertEqual(b.states, ['LAND_REQUESTED', 'LANDING'])
        self.assertEqual(len(b.rpc_calls), 1)
        self.assertTrue(b._output_suppressed)
        self.assertFalse(b._tracking_enabled)

    def test_rpc_timeout_never_reenables_task_stream(self):
        b = self.make_bridge()
        b._call_service_with_timeout = lambda *a: (False, None, 'timeout', True)
        with patch.object(bridge_module.rospy, 'wait_for_service'), \
             patch.object(bridge_module.threading, 'Thread', ImmediateThread):
            b._bodyrate_safety_callback(SimpleNamespace(data='task MPC CTBR: stale state'))
        self.assertEqual(b._state, 'LANDING')
        self.assertTrue(b._output_suppressed)
        self.assertFalse(b._tracking_enabled)

    def test_shadow_and_pre_takeover_request_do_not_claim_landing(self):
        for shadow, state, started in [(True,'TRACKING',True),(False,'WAITING_FOR_TRAJECTORY',False)]:
            b = self.make_bridge()
            b._shadow, b._state, b._bodyrate_control_started = shadow,state,started
            b._bodyrate_safety_callback(SimpleNamespace(data='task MPC CTBR: invalid output'))
            self.assertEqual(b.states, [])
            self.assertEqual(b.rpc_calls, [])


if __name__ == '__main__':
    unittest.main()
