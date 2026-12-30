#ifndef OUR_IPC_TASK_CTBR_SAFETY_H
#define OUR_IPC_TASK_CTBR_SAFETY_H

#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <string>

namespace our_ipc {

// The caller serializes this state with the actual command publications.
// ROS stamps measure source age; steady seconds measure receipt/output gaps.
struct TaskCtbrSafetyLimits {
    double state_timeout{0.12}, command_timeout{0.12};
    double bridge_timeout{0.60}, map_timeout{0.50}, future_tolerance{0.02};
    bool require_map{false};
};

class TaskCtbrSafety {
public:
    void configure(const TaskCtbrSafetyLimits& limits) {
        for (double v : {limits.state_timeout, limits.command_timeout,
                         limits.bridge_timeout, limits.map_timeout, limits.future_tolerance})
            if (!std::isfinite(v) || v <= 0.0)
                throw std::invalid_argument("invalid task CTBR safety timeout");
        limits_ = limits;
    }
    const TaskCtbrSafetyLimits& limits() const { return limits_; }
    bool active() const { return active_; }
    bool latched() const { return !reason_.empty(); }
    const std::string& reason() const { return reason_; }
    double faultTime() const { return fault_time_; }
    bool requestLand() const { return latched() && request_land_; }
    bool acceptsGoal() const { return !latched() && (bridge_state_ == "TRACKING" || bridge_state_ == "SHADOW"); }
    void activate(double steady) {
        if (!active_) { active_ = true; last_output_ = steady; }
    }
    void fault(const std::string& reason, double steady, bool request_land = true) {
        if (!active_ || latched()) return;
        reason_ = reason; fault_time_ = steady; request_land_ = request_land;
    }
    void odometry(double stamp, double steady) {
        odom_stamp_ = stamp; odom_received_ = steady; have_odom_ = true;
    }
    void map(double stamp, double steady) {
        map_stamp_ = stamp; map_received_ = steady; have_map_ = true;
    }
    void bridgeState(const std::string& state, double steady) {
        bridge_state_ = state;
        if (state == "TRACKING") seen_tracking_ = true;
        if (active_ && !bridgeAllowed()) fault("bridge left task control: " + state, steady, false);
    }
    void bridgeHeartbeat(double steady) { bridge_received_ = steady; have_bridge_ = true; }
    void output(double steady) { last_output_ = steady; }
    bool check(double ros_now, double steady) {
        if (!active_ || latched()) return false;
        if (!bridgeAllowed()) fault("bridge not ready: " + bridge_state_, steady, false);
        else if (!have_bridge_ || steady - bridge_received_ > limits_.bridge_timeout)
            fault("bridge status timeout", steady);
        else if (!have_odom_ || !fresh(odom_stamp_, odom_received_, ros_now, steady, limits_.state_timeout))
            fault("odometry stale or future", steady);
        else if (limits_.require_map && (!have_map_ ||
                 !fresh(map_stamp_, map_received_, ros_now, steady, limits_.map_timeout)))
            fault("pointcloud stale or missing", steady);
        else if (steady - last_output_ > limits_.command_timeout)
            fault("task CTBR output gap", steady);
        return !latched();
    }
private:
    bool fresh(double stamp, double received, double ros_now, double steady, double timeout) const {
        return std::isfinite(stamp) && stamp > 0 && std::isfinite(ros_now) &&
               ros_now - stamp <= timeout && stamp - ros_now <= limits_.future_tolerance &&
               steady >= received && steady - received <= timeout;
    }
    bool bridgeAllowed() const {
        return bridge_state_ == "TRACKING" ||
               (!seen_tracking_ && (bridge_state_ == "SHADOW" || bridge_state_ == "IDLE" ||
                                    bridge_state_ == "WAITING_FOR_TRAJECTORY"));
    }
    TaskCtbrSafetyLimits limits_;
    bool active_{false}, request_land_{false}, seen_tracking_{false};
    bool have_odom_{false}, have_map_{false}, have_bridge_{false};
    std::string reason_, bridge_state_;
    double fault_time_{0}, odom_stamp_{0}, odom_received_{0}, map_stamp_{0};
    double map_received_{0}, bridge_received_{0}, last_output_{0};
};
}  // namespace our_ipc
#endif
