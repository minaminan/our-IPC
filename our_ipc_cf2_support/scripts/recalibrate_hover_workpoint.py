#!/usr/bin/env python3
"""Recalibrate hover_perc from a steady high-level hover rosbag.

Wraps `calibrate_hover_seed.py` and optionally updates `hover_perc` in a planner
YAML file and `hold_thrust` in a bridge YAML file. No ROS nodes, radio, or ARM
services are touched.

Example:
    python3 recalibrate_hover_workpoint.py ~/hover_calib.bag
    python3 recalibrate_hover_workpoint.py ~/hover_calib.bag \\
        --planner-yaml $(rospack find our_ipc_cf2_support)/config/param_cf2_flight.yaml \\
        --bridge-yaml $(rospack find our_ipc_cf2_support)/config/cf2_bridge_live.yaml \\
        --apply
"""
import argparse
import json
import re
import subprocess
import sys
from pathlib import Path


def _replace_top_level_key(text, key, value_str):
    pattern = re.compile(rf"^({re.escape(key)}:\s*)([0-9eE.+\-]+)(\s*(?:#.*)?)$", re.MULTILINE)
    new_text, count = pattern.subn(rf"\g<1>{value_str}\g<3>", text, count=1)
    if count != 1:
        raise RuntimeError(f"Expected exactly 1 top-level '{key}:' entry, found {count}")
    return new_text


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("bag", type=Path, help="Steady hover rosbag (controller=1, no takeover)")
    ap.add_argument(
        "--output-dir",
        type=Path,
        default=Path.home() / ".ros" / "our_ipc_logs" / "hover_calibration",
        help="Directory for calibrate_hover_seed.py output",
    )
    ap.add_argument("--planner-yaml", type=Path, default=None, help="YAML containing hover_perc")
    ap.add_argument("--bridge-yaml", type=Path, default=None, help="YAML containing hold_thrust")
    ap.add_argument("--value", type=float, default=None, help="Override calibrated hover_perc")
    ap.add_argument("--apply", action="store_true", help="Write the value into provided YAML files")
    args = ap.parse_args()

    bag = args.bag.expanduser().resolve()
    if not bag.is_file():
        raise SystemExit(f"Bag not found: {bag}")

    helper = Path(__file__).resolve().parent / "calibrate_hover_seed.py"
    if not helper.is_file():
        raise SystemExit(f"Helper script missing: {helper}")

    args.output_dir.expanduser().mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, str(helper), str(bag), "--output-dir", str(args.output_dir.expanduser())]
    subprocess.run(cmd, check=True)

    cal_json = args.output_dir.expanduser() / "flight_calibration.json"
    candidate = args.value
    if candidate is None and cal_json.is_file():
        data = json.loads(cal_json.read_text())
        candidate = data.get("candidate_hover_u") or data.get("recommended_hover_u")
        if candidate is None:
            groups = data.get("voltage_groups") or []
            valid = [g for g in groups if g.get("enough_windows_for_local_candidate")]
            if valid:
                candidate = valid[0].get("descriptive_u_median")

    if candidate is None:
        print(f"No automatic candidate extracted; inspect {cal_json} and pass --value.")
        return 1

    if not 0.08 < float(candidate) < 0.80:
        raise SystemExit(f"Candidate hover_perc out of safe range (0.08, 0.80): {candidate}")

    value_str = f"{float(candidate):.4f}"
    print(f"Recommended hover_perc / hold_thrust = {value_str}")

    if not args.apply:
        print("Dry-run complete (--apply not passed); no YAML files modified.")
        return 0

    if args.planner_yaml is not None:
        p = args.planner_yaml.expanduser().resolve()
        p.write_text(_replace_top_level_key(p.read_text(), "hover_perc", value_str))
        print(f"Updated hover_perc in {p}")
    if args.bridge_yaml is not None:
        b = args.bridge_yaml.expanduser().resolve()
        b.write_text(_replace_top_level_key(b.read_text(), "hold_thrust", value_str))
        print(f"Updated hold_thrust in {b}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
