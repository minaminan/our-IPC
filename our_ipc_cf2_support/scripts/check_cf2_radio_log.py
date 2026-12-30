#!/usr/bin/env python3
"""Ground-only cflib telemetry comparison; no ARM or flight parameter writes.

The installed cflib sends a zero-thrust setpoint when closing its connection.
This script never sends nonzero control commands. Reboot DISARMED, remove props,
and close other radio clients before use. No ROS environment is required.
"""

import argparse
import csv
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
from datetime import datetime


PROFILES = {
    "gyro": [("gyro", 100, ("gyro.x", "gyro.y", "gyro.z"))],
    "ground": [
        ("rate_diag", 100, ("controller.rollRate", "controller.pitchRate",
                            "controller.yawRate", "gyro.x", "gyro.y", "gyro.z")),
        ("attitude_diag", 100, ("stabilizer.roll", "stabilizer.pitch",
                                "stabilizer.yaw", "pid_rate.roll_outI",
                                "pid_rate.pitch_outI", "pid_rate.yaw_outI")),
        ("supervisor", 200, ("supervisor.info",)),
        ("imu_diag", 100, ("acc.x", "acc.y", "acc.z")),
    ],
    "task": [
        ("log1", 50, ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z")),
        ("hover", 50, ("stabilizer.thrust", "motor.m1req", "motor.m2req", "motor.m3req",
                       "motor.m4req", "pm.vbatMV", "stateEstimate.vz")),
        ("landing_diag", 50, ("ctrltarget.z", "ctrltarget.vz", "stateEstimate.z",
                              "stateEstimate.vz", "stabilizer.thrust", "supervisor.info",
                              "stateEstimate.yaw")),
    ],
}
TASK_GAP_LIMITS = {"log1": .80, "hover": .15, "landing_diag": .35}
TIMESTAMP_MODULUS = 1 << 24  # cflib log protocol: 24-bit milliseconds
RADIO_CLIENTS = {
    "crazyswarm_server", "cfclient", "cfheadless", "cfloader", "cf_arm.py",
    "bodyrate_symbol_test.py", "bodyrate_symbol_test_logged.py",
    "check_bodyrate_server_pitch.py", "check_cf2_radio_log.py",
}


def active_radio_clients():
    """Best-effort Linux process check; does not acquire or reset the radio."""
    clients = []
    for folder in Path("/proc").iterdir():
        if not folder.name.isdigit() or int(folder.name) == os.getpid():
            continue
        try:
            args = folder.joinpath("cmdline").read_bytes().split(bytes([0]))
            names = {Path(arg.decode(errors="replace")).name for arg in args[:3]}
            matches = names & RADIO_CLIENTS
            if matches:
                clients.append({"pid": int(folder.name), "name": sorted(matches)[0]})
        except (OSError, ValueError):
            continue
    return clients


def summarize_stream(rows, elapsed_s, period_ms, completed, gap_limit_s=0.35):
    """Rows contain monotonic receive offsets, Unix time, CF time, and values."""
    offsets = [row[0] for row in rows]
    host_gaps = [b - a for a, b in zip(offsets, offsets[1:])]
    boundary_gaps = ([offsets[0], max(0.0, elapsed_s - offsets[-1])]
                     if offsets else [elapsed_s])
    firmware_deltas = [(b[2] - a[2]) % TIMESTAMP_MODULUS
                       for a, b in zip(rows, rows[1:])]
    anomalies = sum(delta == 0 or delta >= TIMESTAMP_MODULUS // 2
                    for delta in firmware_deltas)
    valid_deltas = [delta for delta in firmware_deltas
                    if 0 < delta < TIMESTAMP_MODULUS // 2]
    span = offsets[-1] - offsets[0] if len(rows) >= 2 else 0.0
    average = (len(rows) - 1) / span if span > 0 else None
    observed_rate = len(rows) / elapsed_s if elapsed_s > 0 else 0.0
    silence = max(host_gaps + boundary_gaps)
    nominal_rate = 1000.0 / period_ms
    passed = (completed and len(rows) >= 2 and average is not None
              and average >= 0.8 * nominal_rate
              and observed_rate >= 0.8 * nominal_rate
              and silence <= gap_limit_s and anomalies == 0)
    return {
        "samples": len(rows),
        "nominal_rate_hz": nominal_rate,
        "host_average_rate_hz": average,
        "samples_per_observed_second": observed_rate,
        "host_interval_max_s": max(host_gaps) if host_gaps else None,
        "max_receive_silence_including_boundaries_s": silence,
        "firmware_interval_max_ms": max(valid_deltas) if valid_deltas else None,
        "firmware_timestamp_anomalies": anomalies,
        "estimated_missing_firmware_periods": sum(
            max(0, int(delta / period_ms + 0.5) - 1) for delta in valid_deltas),
        "continuity_check_passed": passed,
        "receive_gap_limit_s": gap_limit_s,
        "relative_receive_source_shift_end_ms": ((offsets[-1]-offsets[0])*1000-sum(valid_deltas))
            if len(rows) >= 2 and not anomalies else None,
        "relative_shift_semantics": "Change since first sample; not absolute latency or synchronized clocks",
    }


def task_ground_checks(rows, safe_link_status):
    """Ground execution evidence only; never request a mode or parameter change."""
    hover, landing = rows['hover'], rows['landing_diag']
    return dict(
        zero_thrust_and_motor_requests=bool(hover) and all(all(row[3][name] == 0 for name in
            ['stabilizer.thrust', 'motor.m1req', 'motor.m2req', 'motor.m3req', 'motor.m4req']) for row in hover),
        disarmed_not_flying_unlocked=bool(landing) and all(
            row[3]['supervisor.info'] == int(row[3]['supervisor.info']) and
            not int(row[3]['supervisor.info']) & (0x02 | 0x08 | 0x10 | 0x20 | 0x40 | 0x80)
            and row[3]['stabilizer.thrust'] == 0 for row in landing),
        safelink_confirmed=safe_link_status.get('enabled') is True)


class SafeLinkOffRadio:
    """Replace only the startup enable request with an acknowledged disable.

    The installed cflib thread attempts ff/05/01 up to ten times, then falls
    back to its ordinary non-SafeLink loop if it sees no enable echo. Sending
    ff/05/00 instead disables the aircraft too; changing just a host boolean
    after negotiation would leave the two ends using different protocols.
    All other traffic and cflib's polling/retry logic are forwarded unchanged.
    """

    def __init__(self, radio, status):
        self.radio = radio
        self.status = status

    def __getattr__(self, name):
        return getattr(self.radio, name)

    def send_packet(self, packet):
        if tuple(packet) == (0xff, 0x05, 0x01):
            packet = (0xff, 0x05, 0x00)
            self.status["disable_requests_sent"] += 1
        response = self.radio.send_packet(packet)
        if response is not None and response.ack and tuple(response.data) == (0xff, 0x05, 0):
            self.status["disable_ack_observed"] = True
        return response


@contextmanager
def configure_safe_link(mode, status):
    """Adapt the installed driver's handshake only in this standalone process."""
    if mode == "auto":
        yield
        return
    from cflib.crtp import radiodriver
    original = radiodriver._RadioDriverThread
    # This adapter is specific to the driver implementation inspected here.
    # Refuse an unfamiliar cflib rather than silently reporting a false mode.
    import inspect
    source = inspect.getsource(original.run)
    if 'self._radio.send_packet((0xff, 0x05, 0x01))' not in source:
        raise RuntimeError("当前 cflib 握手实现不同，不能运行 SafeLink off 对照")

    class DiagnosticThread(original):
        def __init__(self, radio, *args, **kwargs):
            super().__init__(SafeLinkOffRadio(radio, status), *args, **kwargs)

    radiodriver._RadioDriverThread = DiagnosticThread
    try:
        yield
    finally:
        radiodriver._RadioDriverThread = original


def verify_safe_link(cf, mode, status):
    driver = getattr(cf, "link", None)
    thread = getattr(driver, "_thread", None)
    enabled = getattr(thread, "_has_safelink", None)
    status["enabled"] = enabled if isinstance(enabled, bool) else None
    if mode == "off" and (enabled is not False or not status["disable_ack_observed"]):
        raise RuntimeError("SafeLink off 未确认（需飞机端禁用应答和主机端禁用状态），本轮无效")


def collect(cf, log_config_type, uri, profile, duration_s, warmup_s, connect_timeout_s,
            safe_link="auto"):
    """Collect only logs; write files after collection to keep callbacks short."""
    lock = threading.Lock()
    ready = threading.Event()
    failed = threading.Event()
    errors, configs = [], []
    rows = {name: [] for name, _, _ in PROFILES[profile]}
    seen = set()
    timing = {"start": None, "deadline": None}
    completed, interrupted, elapsed = False, False, 0.0
    safe_link_status = {"requested": safe_link, "enabled": None,
                        "disable_requests_sent": 0, "disable_ack_observed": False}
    mode_guard = configure_safe_link(safe_link, safe_link_status)

    def error(message):
        with lock:
            errors.append(str(message))
        failed.set()

    def wait_until(predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not predicate():
            if failed.is_set():
                raise RuntimeError("; ".join(errors))
            if time.monotonic() >= deadline:
                raise RuntimeError("Timeout: " + description)
            failed.wait(0.05)
        if failed.is_set():
            raise RuntimeError("; ".join(errors))

    def on_data(timestamp, data, config):
        now, unix = time.monotonic(), time.time()
        with lock:
            seen.add(config.name)
            if timing["start"] is None or now > timing["deadline"]:
                return
            variables = next(variables for name, _, variables in PROFILES[profile]
                             if name == config.name)
            if any(name not in data or not math.isfinite(float(data[name]))
                   for name in variables):
                errors.append("Invalid log values: " + config.name)
                failed.set()
                return
            rows[config.name].append(
                (now - timing["start"], unix, int(timestamp),
                 {name: data[name] for name in variables}))

    cf.fully_connected.add_callback(lambda uri: ready.set())
    cf.connection_failed.add_callback(lambda uri, msg: error("Connection failed: " + msg))
    cf.connection_lost.add_callback(lambda uri, msg: error("Connection lost: " + msg))
    try:
        mode_guard.__enter__()
        cf.open_link(uri)
        # Wait for the parameter download to finish before measuring log traffic.
        wait_until(ready.is_set, connect_timeout_s, "connection/TOC/parameter download")
        verify_safe_link(cf, safe_link, safe_link_status)
        if profile == "task":
            # Read the downloaded cache; the standalone probe does not apply
            # the Crazyswarm startup parameters to a freshly rebooted aircraft.
            parameters = {}
            for name in ['stabilizer.controller', 'stabilizer.estimator', 'commander.enHighLevel',
                         'flightmode.stabModeRoll', 'flightmode.stabModePitch', 'flightmode.stabModeYaw']:
                try:
                    parameters[name] = dict(value=str(cf.param.get_value(name)), error=None)
                except Exception as exc:
                    parameters[name] = dict(value=None, error=str(exc))
            safe_link_status['firmware_parameters_read_only'] = parameters
        print("SafeLink 状态: " + json.dumps(safe_link_status), flush=True)
        # A previous ROS/cflib client may have left log blocks running on the
        # Crazyflie. Clear them before registering this run, otherwise their
        # first packets can arrive as harmless "No LogEntry" warnings.
        cf.log.reset()
        for name, period_ms, variables in PROFILES[profile]:
            config = log_config_type(name=name, period_in_ms=period_ms)
            for variable in variables:
                config.add_variable(variable)
            config.data_received_cb.add_callback(on_data)
            config.error_cb.add_callback(
                lambda logconf, msg: error(logconf.name + ": " + msg))
            cf.log.add_config(config)
            configs.append(config)
            config.start()
        wait_until(lambda: len(seen) == len(configs), 10.0, "first data from all log blocks")
        warmup_end = time.monotonic() + warmup_s
        wait_until(lambda: time.monotonic() >= warmup_end, warmup_s + 1.0, "warmup")
        with lock:
            timing["start"] = time.monotonic()
            timing["deadline"] = timing["start"] + duration_s
        print("开始采集 %.0f s；保持飞机、radio 和外设位置不变。" % duration_s, flush=True)
        next_progress = timing["start"] + 10.0
        while time.monotonic() < timing["deadline"]:
            if failed.wait(min(0.1, max(0.0, timing["deadline"] - time.monotonic()))):
                break
            if time.monotonic() >= next_progress:
                with lock:
                    counts = {name: len(samples) for name, samples in rows.items()}
                print("样本数: " + json.dumps(counts), flush=True)
                next_progress += 10.0
        completed = not failed.is_set() and time.monotonic() >= timing["deadline"]
    except KeyboardInterrupt:
        interrupted = True
    except Exception as exc:
        error(exc)
    finally:
        with lock:
            if timing["start"] is not None:
                elapsed = min(duration_s, max(0.0, time.monotonic() - timing["start"]))
            timing["start"] = None
        for config in configs:
            try:
                config.stop()
                config.delete()
            except Exception as exc:
                error("Log cleanup: " + str(exc))
        try:
            cf.close_link()  # Installed cflib sends its standard zero-thrust packet.
        except Exception as exc:
            error("Link cleanup: " + str(exc))
        mode_guard.__exit__(None, None, None)
    completed = completed and not errors and not interrupted
    return rows, elapsed, completed, interrupted, errors, safe_link_status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uri", default="radio://0/80/2M/E7E7E7E702")
    parser.add_argument("--profile", choices=sorted(PROFILES), default="gyro")
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--warmup", type=float, default=2.0)
    parser.add_argument("--connect-timeout", type=float, default=30.0)
    parser.add_argument("--auto-retries", type=int, choices=range(16), default=3,
                        help="Crazyradio automatic retries (ARC); this comparison defaults to 3")
    parser.add_argument("--safe-link", choices=("auto", "off"), default="auto",
                        help="SafeLink mode; auto=cflib default, off approximates C++ ENABLE_SAFELINK=0")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 5.0:
        parser.error("--duration must be finite and at least 5 seconds")
    if not math.isfinite(args.warmup) or args.warmup < 0:
        parser.error("--warmup must be finite and nonnegative")
    if not math.isfinite(args.connect_timeout) or args.connect_timeout <= 0:
        parser.error("--connect-timeout must be finite and positive")
    if not args.uri.startswith("radio://"):
        parser.error("This comparison requires a radio:// URI")
    clients = active_radio_clients()
    if clients:
        print("拒绝连接：先退出这些 radio 客户端：" + json.dumps(clients), file=sys.stderr)
        return 2
    try:
        import cflib.crtp
        from cflib.crtp.radiodriver import set_retries
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.log import LogConfig
    except ImportError:
        print("当前 Python 缺少 cflib；请使用已安装 cflib 的 /usr/bin/python3。", file=sys.stderr)
        return 1
    folder = (args.output_dir or Path.home() / (
        "cf2_radio_%s_%s" % (args.profile, datetime.now().strftime("%Y%m%d_%H%M%S_%f"))))
    folder = folder.expanduser().resolve()
    if folder.exists() and any(folder.iterdir()):
        parser.error("Output directory must be new or empty: " + str(folder))
    folder.mkdir(parents=True, exist_ok=True)
    print("地面 DISARM、拆桨；不 ARM、不改飞控参数、不发送非零控制指令。")
    print("URI: %s; profile: %s; ARC: %d; SafeLink: %s; output: %s" %
          (args.uri, args.profile, args.auto_retries, args.safe_link, folder), flush=True)
    # Set the driver default before opening the connection. This changes only
    # this standalone process; the ROS/C++ configuration remains untouched.
    set_retries(args.auto_retries)
    cflib.crtp.init_drivers()
    cf = Crazyflie(rw_cache=str(Path.home() / ".cache/ipc_cf2_radio_toc"))
    rows, elapsed, completed, interrupted, errors, safe_link_status = collect(
        cf, LogConfig, args.uri, args.profile, args.duration, args.warmup, args.connect_timeout,
        args.safe_link)
    firmware_parameters = safe_link_status.pop('firmware_parameters_read_only', {})
    streams = {}
    for name, period_ms, variables in PROFILES[args.profile]:
        with folder.joinpath(name + ".csv").open("w", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(["host_elapsed_s", "host_unix_s", "firmware_time_ms"] + list(variables))
            for offset, unix, timestamp, data in rows[name]:
                writer.writerow([offset, unix, timestamp] + [data[var] for var in variables])
        streams[name] = summarize_stream(rows[name], elapsed, period_ms, completed,
            TASK_GAP_LIMITS[name] if args.profile == 'task' else .35)
    ground_checks = task_ground_checks(rows, safe_link_status) if args.profile == 'task' else {}
    diagnostic_passed = (all(s['continuity_check_passed'] for s in streams.values())
                         and all(ground_checks.values()))
    summary = {
        "uri": args.uri, "profile": args.profile,
        "radio_auto_retries": args.auto_retries,
        "safe_link": safe_link_status,
        "python_executable": sys.executable, "cflib_path": cflib.__file__,
        "requested_duration_s": args.duration, "observed_duration_s": elapsed,
        "completed": completed, "interrupted": interrupted, "errors": errors,
        "receive_gap_limit_s": None if args.profile == 'task' else .35,
        "receive_gap_limits_s": {name: result['receive_gap_limit_s'] for name, result in streams.items()},
        "streams": streams, "ground_checks": ground_checks,
        "diagnostic_check_passed": diagnostic_passed,
        "external_pose_uplink": False, "task_flight_approved": False,
        "firmware_parameters_read_only": firmware_parameters,
        "firmware_parameters_applied": False,
        "continuity_check_passed": all(s["continuity_check_passed"] for s in streams.values()),
        "note": ("Ground telemetry comparison only; not flight acceptance. Firmware gaps "
                 "do not alone identify firmware, radio, USB or host scheduling as the cause. "
                 "No external-pose uplink, IPC or bridge is running in this collector, so even "
                 "a task-profile PASS cannot establish full ROS flight-load performance. "
                 "Startup firmware parameters are read from the cache, not applied to match Crazyswarm."),
    }
    summary_path = folder / "summary.json"
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + chr(10))
    for name, result in streams.items():
        rate = result["host_average_rate_hz"]
        print("%s: %.2f Hz, max interval=%s s, max silence=%.3f s, CF max interval=%s ms, %s" %
              (name, rate if rate is not None else 0.0, result["host_interval_max_s"],
               result["max_receive_silence_including_boundaries_s"],
               result["firmware_interval_max_ms"],
               "PASS" if result["continuity_check_passed"] else "FAIL"))
    print("SUMMARY: " + str(summary_path))
    if ground_checks:
        print("GROUND CHECKS: " + json.dumps(ground_checks), flush=True)
    for message in errors:
        print("ERROR: " + message, file=sys.stderr)
    return 130 if interrupted else (0 if diagnostic_passed else 1)


if __name__ == "__main__":
    sys.exit(main())
