#include "task_ctbr_safety.h"
#include <iostream>
#include <limits>

static void require(bool value, const char* reason) {
    if (!value) throw std::runtime_error(reason);
}
static our_ipc::TaskCtbrSafety ready(bool map = false) {
    our_ipc::TaskCtbrSafety g;
    our_ipc::TaskCtbrSafetyLimits limits;
    limits.require_map = map;
    g.configure(limits);
    g.bridgeState("WAITING_FOR_TRAJECTORY", 1.0);
    g.bridgeHeartbeat(1.0);
    g.odometry(100.0, 1.0);
    if (map) g.map(100.0, 1.0);
    g.activate(1.0);
    require(g.check(100.0, 1.0), "fresh takeover rejected");
    return g;
}
int main() {
    try {
        {
            auto g = ready();
            require(!g.acceptsGoal(), "goal accepted during takeover");
            g.bridgeState("SHADOW", 1.01);
            require(g.check(100.01, 1.01) && g.acceptsGoal(), "shadow preview disabled");
        }
        {
            auto g = ready();
            g.bridgeState("TRACKING", 1.01);
            for (int i = 1; i <= 100; ++i) {
                double t = 1.0 + i*.01;
                g.odometry(99.0+t, t); g.bridgeHeartbeat(t); g.output(t);
                require(g.check(99.0+t, t), "latched state event incorrectly treated as heartbeat");
            }
            g.fault("QP invalid", 2.01);
            g.fault("later failure", 2.02);
            g.activate(3.0); g.bridgeState("TRACKING", 3.0);
            g.odometry(102.0, 3.0); g.bridgeHeartbeat(3.0); g.output(3.0);
            require(!g.check(102.0, 3.0) && g.reason()=="QP invalid" && g.requestLand(),
                    "fault resumed or original cause overwritten");
        }
        {
            auto g = ready();
            g.output(1.13); g.bridgeHeartbeat(1.13);
            require(!g.check(100.13, 1.13) && g.reason()=="odometry stale or future", "state timeout missed");
        }
        {
            auto g = ready();
            g.odometry(100.13, 1.13);
            require(!g.check(100.13, 1.13) && g.reason()=="task CTBR output gap", "output gap missed");
        }
        {
            auto g = ready();
            g.odometry(100.7, 1.7); g.output(1.7);
            require(!g.check(100.7, 1.7) && g.reason()=="bridge status timeout", "bridge death missed");
        }
        {
            auto g = ready(true);
            g.odometry(100.51, 1.51); g.bridgeHeartbeat(1.51); g.output(1.51);
            require(!g.check(100.51, 1.51) && g.reason()=="pointcloud stale or missing", "map timeout missed");
        }
        for (const char* state : {"LAND_REQUESTED", "LANDING", "HOLDING", "SERVER_LOST", "EMERGENCY", "IDLE"}) {
            auto g = ready();
            g.bridgeState("TRACKING", 1.01); g.bridgeState(state, 1.02);
            require(g.latched() && !g.requestLand(), "bridge exit did not suppress task output");
        }
        for (double stamp : {100.1, 0.0, std::numeric_limits<double>::quiet_NaN()}) {
            auto g = ready(); g.odometry(stamp, 1.01);
            require(!g.check(100.01, 1.01), "invalid timestamp allowed");
        }
        {
            auto g = ready(); g.odometry(100.0, 1.0); g.output(1.13); g.bridgeHeartbeat(1.13);
            require(!g.check(100.0, 1.13), "paused ROS clock bypassed steady receipt timeout");
        }
        {
            our_ipc::TaskCtbrSafety g;
            require(!g.check(100, 1) && !g.latched(), "manual/preflight armed itself");
            our_ipc::TaskCtbrSafetyLimits limits; limits.command_timeout = 0;
            bool rejected = false;
            try { g.configure(limits); } catch (const std::invalid_argument&) { rejected = true; }
            require(rejected, "invalid timeout accepted");
        }
        std::cout << "PASS task CTBR latch, stale state/map, output gap, bridge heartbeat/exit, clock and configuration\n";
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
