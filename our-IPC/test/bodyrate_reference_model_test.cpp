#include "bodyrate_reference_model.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

namespace {
int failures = 0;
void check(bool ok, const std::string& name) {
    if (!ok) {
        std::cerr << "FAIL: " << name << '\n';
        ++failures;
    }
}
void near(double actual, double expected, const std::string& name, double tol = 1e-10) {
    check(std::abs(actual - expected) < tol, name);
}
template <class F> void rejects(F action, const std::string& name) {
    try { action(); check(false, name); }
    catch (const std::invalid_argument&) {}
}

// Independent analytic triple-integrator propagation for the sampling tests.
Eigen::VectorXd integrate(const Eigen::VectorXd& x, const Eigen::Vector3d& j, double dt) {
    Eigen::VectorXd next(9);
    next.head<3>() = x.head<3>() + dt * x.segment<3>(3) +
                     0.5 * dt * dt * x.tail<3>() + j * (dt * dt * dt / 6.0);
    next.segment<3>(3) = x.segment<3>(3) + dt * x.tail<3>() + j * (dt * dt / 2.0);
    next.tail<3>() = x.tail<3>() + dt * j;
    return next;
}
}  // namespace

int main() {
    constexpr double mass = 0.0453, hover = 0.42359, g = 9.81;
    our_ipc::BodyrateThrustModel model(mass, hover);
    near(model.normalizedThrust(mass * g), hover, "weight maps to hover command");
    near(model.accelerationScale(), g / hover, "single acceleration scale");
    near(model.worldAcceleration(Eigen::Quaterniond::Identity(), hover).norm(), 0.0,
         "hover has zero net acceleration, independently of legacy hover_perc");
    near(model.worldAcceleration(Eigen::Quaterniond::Identity(), 0.0).z(), -g,
         "zero force is free fall in the airborne model");
    near(model.worldAcceleration(Eigen::Quaterniond::Identity(), hover * 1.1).z(), 0.1 * g,
         "10 percent extra force produces upward acceleration");

    // A physically specified 2 m/s^2 horizontal acceleration: desired force
    // direction and magnitude must reproduce it, including gravity exactly once.
    const double ax = 2.0;
    const Eigen::Quaterniond tilted(Eigen::AngleAxisd(std::atan2(ax, g), Eigen::Vector3d::UnitY()));
    const double u = model.normalizedThrust(mass * std::hypot(g, ax));
    const auto a = model.worldAcceleration(tilted, u);
    near(a.x(), ax, "tilted force produces expected horizontal acceleration");
    near(a.y(), 0.0, "tilted force has no lateral acceleration");
    near(a.z(), 0.0, "tilt compensation preserves altitude acceleration");
    for (double m : {0.03, 0.0453, 0.07}) {
        for (double h : {0.35, 0.42359, 0.60}) {
            our_ipc::BodyrateThrustModel local(m, h);
            near(local.worldAcceleration(Eigen::Quaterniond::Identity(), h).norm(), 0.0,
                 "hover invariant across mass/seed groups");
        }
    }
    rejects([] { our_ipc::BodyrateThrustModel m(0.0, hover); }, "zero mass rejected");
    rejects([] { our_ipc::BodyrateThrustModel m(mass, 0.0); }, "zero seed rejected");
    rejects([] { our_ipc::BodyrateThrustModel m(mass, 1.0); }, "out of range seed rejected");
    rejects([] { our_ipc::BodyrateThrustModel m(mass, std::numeric_limits<double>::quiet_NaN()); },
            "NaN seed rejected");

    our_ipc::BodyrateThrustHistory history;
    our_ipc::StampedThrust sample;
    check(!history.atOrBefore(100.0, 0.15, sample), "no command is explicitly unknown");
    check(history.add(100.0, hover), "first downstream command accepted");
    check(history.add(100.02, 0.9), "later clipped downstream command accepted");
    check(history.atOrBefore(100.01, 0.15, sample), "past command found");
    near(sample.thrust, hover, "future command never paired with old odometry");
    check(history.atOrBefore(100.02, 0.15, sample), "equal timestamp is valid");
    near(sample.thrust, 0.9, "model uses downstream clipped thrust");
    check(!history.atOrBefore(99.99, 0.15, sample), "all-future history invalid");
    check(!history.atOrBefore(100.20, 0.15, sample), "stale command invalid");
    check(!history.add(100.01, hover), "out-of-order command ignored");
    check(!history.add(101.0, std::numeric_limits<double>::quiet_NaN()), "NaN thrust rejected");
    check(!history.add(101.0, 1.1), "out of range thrust rejected");
    check(!history.add(0.0, hover), "unstamped command rejected");
    for (int i = 1; i <= 200; ++i) history.add(101.0 + 0.02 * i, hover);
    check(!history.atOrBefore(100.01, 10.0, sample), "bounded history evicts ancient samples");

    Eigen::VectorXd x(9);
    x << 1.0, -2.0, .5, .3, -.2, .1, .2, .1, -.1;
    const Eigen::Vector3d jerk(1.0, -2.0, 3.0);
    int reads = 0;
    auto constant = [&](int index) {
        check(index >= 0 && index < 15, "sampler never reads outside horizon");
        ++reads;
        return jerk;
    };
    for (double t : {0.0, 0.035, 0.1, 0.15, 0.3, 1.5, 9.0}) {
        auto s = our_ipc::sampleMpcReference(x, t, .1, 15, constant, integrate);
        const double effective = std::min(t, 1.5);
        near(s.delay_s, effective, "reported offset is actual sample time");
        near((s.state - integrate(x, jerk, effective)).norm(), 0.0,
             "zero/exact/fractional/horizon sample matches analytic motion");
    }
    auto boundary = our_ipc::sampleMpcReference(x, .3, .1, 15, constant, integrate);
    check(boundary.command_index == 3, "decimal boundary chooses matching jerk segment");
    reads = 0;
    auto zero = our_ipc::sampleMpcReference(x, 0.0, .1, 15, constant, integrate);
    check(reads == 1 && zero.command_index == 0, "zero delay has no unintended propagation");

    auto switching = [](int index) {
        return Eigen::Vector3d(index == 0 ? 6.0 : -6.0, 0.0, 0.0);
    };
    Eigen::VectorXd origin = Eigen::VectorXd::Zero(9);
    auto s = our_ipc::sampleMpcReference(origin, .15, .1, 2, switching, integrate);
    near(s.state(0), .003125, "partial next-segment position");
    near(s.state(3), .0525, "partial next-segment velocity");
    near(s.state(6), .3, "partial next-segment acceleration");
    near(s.jerk.x(), -6.0, "jerk and p/v/a share the reference segment");
    rejects([&] { our_ipc::sampleMpcReference(x, -.01, .1, 15, constant, integrate); },
            "negative prediction offset rejected");
    rejects([&] { our_ipc::sampleMpcReference(x, 0.0, 0.0, 15, constant, integrate); },
            "zero prediction step rejected");
    rejects([&] { our_ipc::sampleMpcReference(x, 0.0, .1, 0, constant, integrate); },
            "empty prediction horizon rejected");

    if (failures) return 1;
    std::cout << "PASS: force/acceleration invariants, downstream-input freshness, "
                 "exact MPC reference timing and changing-jerk sampling\n";
    return 0;
}
