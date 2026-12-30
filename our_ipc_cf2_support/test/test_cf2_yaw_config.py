#!/usr/bin/env python3
"""Check heading hold through the real controller with CF legacy settings.

The onboard legacy yaw input integrates a heading target; CF must not also use
the simulator's kYaw=10 world-zero heading feedback. No hardware is contacted.
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[2]


class Cf2HeadingConfigTest(unittest.TestCase):
    def test_captured_heading_and_rate_limit(self):
        with (ROOT / "our_ipc_cf2_support/config/param_cf2_flight.yaml").open() as stream:
            config = yaml.safe_load(stream)
        tracking = config["tracking"]
        # This harness exercises TrackingController::compute itself. The yaw
        # feed-forward is the planner's existing yaw_gain*(yaw_r - yaw).
        cpp = r'''
#include "tracking_controller.h"
#include <cmath>
#include <iostream>
int main(int argc, char** argv) {
  our_ipc::TrackingParams params;
  params.feedback_enabled = true;
  params.protection_enabled = true;
  params.kYaw = std::stod(argv[1]);
  params.rate_limit_z = std::stod(argv[2]);
  const double gain = std::stod(argv[3]);
  our_ipc::TrackingController ctrl;
  ctrl.setParams(params);
  const Eigen::Quaterniond heading(Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ()));
  // A captured nonzero heading must be held, not driven toward world yaw=0.
  auto held = ctrl.compute(heading, Eigen::Vector3d::Zero(), heading, .6);
  if (std::abs(held.omega_cmd.z()) > 1e-9) return 1;
  for (double error : {-0.10, 0.10}) {
    const Eigen::Quaterniond actual(Eigen::AngleAxisd(1.0 + error, Eigen::Vector3d::UnitZ()));
    Eigen::Vector3d ff(0, 0, -gain * error);
    auto correcting = ctrl.compute(actual, ff, actual, .6);
    if (correcting.omega_cmd.z() * error >= 0) return 2;
    if (std::abs(correcting.omega_cmd.z()) > .1) return 3;
  }
  auto limited = ctrl.compute(heading, Eigen::Vector3d(0,0,2), heading, .6);
  if (limited.omega_cmd.z() > .30 + 1e-9 || !limited.rate_clamped) return 4;
  std::cout << "Captured heading is preserved; yaw correction <=0.1 rad/s; limit <=0.3 rad/s\n";
}
'''
        with tempfile.TemporaryDirectory(prefix="cf2_yaw_config_") as folder:
            source, binary = Path(folder) / "test.cpp", Path(folder) / "test"
            source.write_text(cpp)
            subprocess.run(["g++", "-std=c++14", "-O2", "-I/usr/include/eigen3",
                            "-I" + str(ROOT / "our-IPC/include"), str(source), "-o", str(binary)], check=True)
            subprocess.run([str(binary), str(tracking["kYaw"]),
                            str(tracking["rate_limit_z"]), str(config["yaw_gain"])], check=True)


if __name__ == "__main__":
    unittest.main()
