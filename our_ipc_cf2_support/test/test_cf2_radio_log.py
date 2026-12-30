#!/usr/bin/env python3
"""Offline checks for false healthy results and telemetry-only collection."""

import importlib.util
import json
from pathlib import Path
import queue
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


spec = importlib.util.spec_from_file_location(
    "radio_log", Path(__file__).resolve().parents[1] / "scripts/check_cf2_radio_log.py")
radio = importlib.util.module_from_spec(spec)
spec.loader.exec_module(radio)


def rows(offsets, timestamps=None):
    if timestamps is None:
        timestamps = [int(offset * 1000) for offset in offsets]
    return [(offset, 1000 + offset, stamp, {}) for offset, stamp in zip(offsets, timestamps)]


class RadioLogTest(unittest.TestCase):
    def run_task_capture(self, hover_hole=False, armed=False):
        captured = {}
        for name, period, variables in radio.PROFILES['task']:
            offsets = [i*.05 for i in range(1200) if not (hover_hole and name == 'hover' and 600 <= i < 603)]
            captured[name] = [(t, 1000+t, round(t*1000), {
                variable: (515 if armed else 513) if variable == 'supervisor.info'
                else 3900 if variable == 'pm.vbatMV' else 0.0 for variable in variables}) for t in offsets]
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(radio, 'active_radio_clients', return_value=[]), \
                 patch('cflib.crtp.radiodriver.set_retries'), patch('cflib.crtp.init_drivers'), \
                 patch('cflib.crazyflie.Crazyflie'), \
                 patch.object(radio, 'collect', return_value=(captured, 60., True, False, [], {'enabled': True})), \
                 patch('sys.argv', ['check_cf2_radio_log.py', '--profile', 'task', '--output-dir', folder]):
                code = radio.main()
            return code, json.loads(Path(folder, 'summary.json').read_text())

    def test_task_hover_gap_cannot_pass_under_generic_350ms_limit(self):
        code, summary = self.run_task_capture(hover_hole=True)
        self.assertEqual(code, 1)
        self.assertGreater(summary['streams']['hover']['host_average_rate_hz'], 19)
        self.assertAlmostEqual(summary['streams']['hover']['host_interval_max_s'], .2)
        self.assertFalse(summary['streams']['hover']['continuity_check_passed'])
        self.assertTrue(summary['streams']['log1']['continuity_check_passed'])
        self.assertEqual(summary['receive_gap_limits_s']['hover'], .15)

    def test_task_armed_trace_fails_even_when_all_streams_are_continuous(self):
        code, summary = self.run_task_capture(armed=True)
        self.assertEqual(code, 1)
        self.assertTrue(summary['continuity_check_passed'])
        self.assertFalse(summary['ground_checks']['disarmed_not_flying_unlocked'])
        self.assertFalse(summary['diagnostic_check_passed'])

    def test_task_ground_diagnostic_pass_does_not_approve_flight(self):
        code, summary = self.run_task_capture()
        self.assertEqual(code, 0)
        self.assertTrue(summary['diagnostic_check_passed'])
        self.assertFalse(summary['external_pose_uplink'])
        self.assertFalse(summary['task_flight_approved'])

    def test_regular_ten_hz_trace_passes(self):
        result = radio.summarize_stream(rows([i / 10 for i in range(600)]), 60, 100, True)
        self.assertTrue(result["continuity_check_passed"])
        self.assertAlmostEqual(result["host_average_rate_hz"], 10)
        self.assertEqual(result["estimated_missing_firmware_periods"], 0)

    def test_one_second_hole_fails_despite_high_average(self):
        offsets = [i / 10 for i in range(600) if not 300 <= i < 310]
        result = radio.summarize_stream(rows(offsets), 60, 100, True)
        self.assertGreater(result["host_average_rate_hz"], 9)
        self.assertFalse(result["continuity_check_passed"])
        self.assertEqual(result["estimated_missing_firmware_periods"], 10)

    def test_regular_firmware_times_do_not_hide_host_stall(self):
        result = radio.summarize_stream(
            rows([0, .1, .2, 1.2, 1.21, 1.22], [0, 100, 200, 300, 400, 500]),
            1.3, 100, True)
        self.assertEqual(result["firmware_interval_max_ms"], 100)
        self.assertEqual(result["estimated_missing_firmware_periods"], 0)
        self.assertFalse(result["continuity_check_passed"])

    def test_trailing_outage_is_included(self):
        result = radio.summarize_stream(rows([i / 10 for i in range(590)]), 60, 100, True)
        self.assertAlmostEqual(result["host_average_rate_hz"], 10)
        self.assertGreater(result["max_receive_silence_including_boundaries_s"], 1)
        self.assertFalse(result["continuity_check_passed"])

    def test_firmware_timestamp_wrap_is_valid_but_reset_is_not(self):
        m = radio.TIMESTAMP_MODULUS
        result = radio.summarize_stream(
            rows([0, .1, .2], [m - 150, m - 50, 50]), .3, 100, True)
        self.assertTrue(result["continuity_check_passed"])
        reset = radio.summarize_stream(rows([0, .1], [1000, 10]), .2, 100, True)
        self.assertFalse(reset["continuity_check_passed"])

    def test_interrupted_or_empty_capture_cannot_pass(self):
        self.assertFalse(radio.summarize_stream(
            rows([i / 10 for i in range(10)]), 1, 100, False)["continuity_check_passed"])
        self.assertFalse(radio.summarize_stream([], 60, 100, True)["continuity_check_passed"])

    def test_busy_radio_is_rejected_before_driver_initialization(self):
        with patch.object(radio, "active_radio_clients",
                          return_value=[{"pid": 123, "name": "crazyswarm_server"}]), \
                patch("sys.argv", ["check_cf2_radio_log.py"]), \
                patch("cflib.crtp.init_drivers") as init:
            self.assertEqual(radio.main(), 2)
            init.assert_not_called()

    def test_retry_comparison_is_applied_before_connection_and_saved(self):
        variables = radio.PROFILES["gyro"][0][2]
        samples = [(i / 10, 1000 + i / 10, i * 100, {v: 0.0 for v in variables})
                   for i in range(600)]
        for retries in (0, 3):
            with self.subTest(retries=retries), tempfile.TemporaryDirectory() as folder:
                with patch.object(radio, "active_radio_clients", return_value=[]), \
                        patch("cflib.crtp.radiodriver.set_retries") as set_retries, \
                        patch("cflib.crtp.init_drivers"), \
                        patch("cflib.crazyflie.Crazyflie") as cf_type, \
                        patch("sys.argv", ["check_cf2_radio_log.py", "--auto-retries", str(retries),
                                           "--output-dir", folder]), \
                        patch.object(radio, "collect") as collect:
                    def fake_collect(*args):
                        set_retries.assert_called_once_with(retries)
                        return ({"gyro": samples}, 60.0, True, False, [],
                                {"requested": "auto", "enabled": True,
                                 "disable_requests_sent": 0, "disable_ack_observed": False})
                    collect.side_effect = fake_collect
                    self.assertEqual(radio.main(), 0)
                    cf_type.return_value.open_link.assert_not_called()
                summary = json.loads(Path(folder, "summary.json").read_text())
                self.assertEqual(summary["radio_auto_retries"], retries)
                self.assertTrue(summary["continuity_check_passed"])

    def test_safe_link_off_negotiates_aircraft_and_host_using_real_cflib_thread(self):
        from cflib.crtp import radiodriver
        original = radiodriver._RadioDriverThread
        status = {"disable_requests_sent": 0, "disable_ack_observed": False}
        packets = []

        def send_packet(packet):
            packets.append(tuple(packet))
            if tuple(packet) == (0xff, 0x05, 0):
                return SimpleNamespace(ack=True, data=bytes(packet))
            # Terminate after the first ordinary poll; no radio is accessed.
            thread._sp = True
            return SimpleNamespace(ack=True, data=b"")

        device = SimpleNamespace(send_packet=send_packet)
        driver = SimpleNamespace(needs_resending=False)
        with radio.configure_safe_link("off", status):
            thread = radiodriver._RadioDriverThread(
                device, queue.Queue(), queue.Queue(), None, None, driver, None)
            driver._thread = thread
            thread.run()
            radio.verify_safe_link(SimpleNamespace(link=driver), "off", status)
        self.assertIs(radiodriver._RadioDriverThread, original)
        self.assertEqual(packets[:10], [(0xff, 0x05, 0)] * 10)
        self.assertNotIn((0xff, 0x05, 1), packets)
        self.assertTrue(driver.needs_resending)
        self.assertFalse(status["enabled"])
        self.assertTrue(status["disable_ack_observed"])

    def test_safe_link_off_without_aircraft_confirmation_is_rejected(self):
        cf = SimpleNamespace(link=SimpleNamespace(_thread=SimpleNamespace(_has_safelink=False)))
        with self.assertRaises(RuntimeError):
            radio.verify_safe_link(cf, "off", {"disable_ack_observed": False})

    def test_safe_link_adapter_is_restored_after_setup_failure(self):
        from cflib.crtp import radiodriver
        original = radiodriver._RadioDriverThread
        with self.assertRaises(RuntimeError):
            with radio.configure_safe_link("off", {}):
                raise RuntimeError("Connection failure")
        self.assertIs(radiodriver._RadioDriverThread, original)

    def test_invalid_retry_count_is_rejected_before_radio_setup(self):
        with patch("sys.argv", ["check_cf2_radio_log.py", "--auto-retries", "16"]), \
                patch.object(radio, "active_radio_clients") as clients, \
                self.assertRaises(SystemExit) as result:
            radio.main()
        self.assertEqual(result.exception.code, 2)
        clients.assert_not_called()

    def test_collector_only_configures_logs_and_closes_link(self):
        class Callbacks:
            def __init__(self):
                self.callbacks = []

            def add_callback(self, callback):
                self.callbacks.append(callback)

            def call(self, *args):
                for callback in self.callbacks:
                    callback(*args)

        class Config:
            def __init__(self, name, period_in_ms):
                self.name = name
                self.variables = []
                self.data_received_cb = Callbacks()
                self.error_cb = Callbacks()
                self.halt = threading.Event()

            def add_variable(self, name):
                self.variables.append(name)

            def start(self):
                def publish():
                    timestamp = 0
                    while not self.halt.is_set():
                        self.data_received_cb.call(
                            timestamp, {name: 0 for name in self.variables}, self)
                        timestamp += 100
                        self.halt.wait(.005)
                self.thread = threading.Thread(target=publish)
                self.thread.start()

            def stop(self):
                self.halt.set()
                self.thread.join()

            def delete(self):
                pass

        cf = Mock()
        cf.fully_connected = Callbacks()
        cf.connection_failed = Callbacks()
        cf.connection_lost = Callbacks()
        cf.open_link.side_effect = lambda uri: cf.fully_connected.call(uri)
        result, elapsed, completed, interrupted, errors, safe_link = radio.collect(
            cf, Config, "radio://0/80/2M/E7E7E7E702", "gyro", .04, 0, .1)
        self.assertTrue(completed, errors)
        self.assertFalse(interrupted)
        self.assertEqual(safe_link["requested"], "auto")
        self.assertGreater(len(result["gyro"]), 1)
        cf.log.reset.assert_called_once()
        cf.param.set_value.assert_not_called()
        cf.platform.send_arming_request.assert_not_called()
        cf.commander.send_setpoint.assert_not_called()
        cf.close_link.assert_called_once()
        cf.param.get_value.return_value = '1'
        task_result = radio.collect(cf, Config, "radio://0/80/2M/E7E7E7E702", "task", .04, 0, .1)
        self.assertTrue(task_result[2], task_result[4])
        self.assertEqual(task_result[5]['firmware_parameters_read_only']['stabilizer.controller']['value'], '1')
        cf.param.set_value.assert_not_called()
        cf.platform.send_arming_request.assert_not_called()
        cf.commander.send_setpoint.assert_not_called()


if __name__ == "__main__":
    unittest.main()
