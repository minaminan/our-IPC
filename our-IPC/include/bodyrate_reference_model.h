#ifndef OUR_IPC_BODYRATE_REFERENCE_MODEL_H
#define OUR_IPC_BODYRATE_REFERENCE_MODEL_H

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace our_ipc {

// Local linear force model for normalized AttitudeTarget thrust. This is not
// the legacy raw/PWM value and is not an acceleration measurement.
class BodyrateThrustModel {
public:
    BodyrateThrustModel(double mass_kg = 0.0453, double hover_u = 0.59914,
                        double gravity = 9.81)
        : mass_kg_(mass_kg), hover_u_(hover_u), gravity_(gravity) {
        if (!std::isfinite(mass_kg_) || mass_kg_ <= 0.0 ||
            !std::isfinite(hover_u_) || hover_u_ <= 0.0 || hover_u_ >= 1.0 ||
            !std::isfinite(gravity_) || gravity_ <= 0.0) {
            throw std::invalid_argument("invalid bodyrate thrust model");
        }
    }

    double accelerationScale() const { return gravity_ / hover_u_; }
    double normalizedThrust(double body_force_n) const {
        return body_force_n / (mass_kg_ * gravity_) * hover_u_;
    }
    Eigen::Vector3d worldAcceleration(const Eigen::Quaterniond& world_body,
                                      double normalized_thrust) const {
        return (world_body * Eigen::Vector3d::UnitZ()) *
                   (normalized_thrust * accelerationScale()) -
               Eigen::Vector3d(0.0, 0.0, gravity_);
    }

private:
    double mass_kg_, hover_u_, gravity_;
};

struct StampedThrust {
    double stamp_s{0.0};
    double thrust{0.0};
};

struct BodyrateAccelerationEstimate {
    bool valid{false};
    StampedThrust input;
    double age_s{-1.0};
    Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
};

struct ThrustHistoryCheck {
    const char* reason{"not_checked"};
    double latest_age_s{-1}, maximum_gap_s{-1}, thrust_span{-1}, covered_span_s{0};
    int samples{0};
};

// Commands actually published by the bridge, rather than planner commands
// which may have been suppressed. Caller provides synchronization.
class BodyrateThrustHistory {
public:
    bool add(double stamp_s, double thrust) {
        if (!std::isfinite(stamp_s) || stamp_s <= 0.0 ||
            !std::isfinite(thrust) || thrust < 0.0 || thrust > 1.0 ||
            (!samples_.empty() && stamp_s < samples_.back().stamp_s)) return false;
        samples_.push_back({stamp_s, thrust});
        while (samples_.size() > 128) samples_.pop_front();
        return true;
    }

    bool atOrBefore(double state_stamp_s, double max_age_s, StampedThrust& out) const {
        if (!std::isfinite(state_stamp_s) || state_stamp_s <= 0.0 ||
            !std::isfinite(max_age_s) || max_age_s <= 0.0) return false;
        for (auto it = samples_.rbegin(); it != samples_.rend(); ++it) {
            if (it->stamp_s > state_stamp_s) continue;
            if (state_stamp_s - it->stamp_s > max_age_s) return false;
            out = *it;
            return true;
        }
        return false;
    }

    // For scale identification only: accept a past command interval only if
    // fully covered and effectively constant. This avoids assigning a guessed
    // uplink/motor delay to a changing input. Not a proof of motor execution.
    bool stableBefore(double stamp,double window,double variation,StampedThrust& out,
                      ThrustHistoryCheck* diagnostic=nullptr) const {
        if(diagnostic) *diagnostic=ThrustHistoryCheck();
        if(samples_.empty() || samples_.front().stamp_s>stamp-window) {
            if(diagnostic) diagnostic->reason=samples_.empty()?"no_samples":"history_too_short";
            return false;
        }
        double low=1,high=0,newer=stamp; bool covered=false,found=false;
        for(auto it=samples_.rbegin();it!=samples_.rend();++it) {
            if(it->stamp_s>stamp) continue;
            if(diagnostic) {
                diagnostic->maximum_gap_s=std::max(diagnostic->maximum_gap_s,newer-it->stamp_s);
                if(!found) diagnostic->latest_age_s=stamp-it->stamp_s;
            }
            if(newer-it->stamp_s>.06) {
                if(diagnostic) diagnostic->reason="gap_over_60ms";
                return false;
            }
            newer=it->stamp_s;
            if(!found) { out=*it; found=true; }
            low=std::min(low,it->thrust);high=std::max(high,it->thrust);
            if(diagnostic) {
                ++diagnostic->samples;diagnostic->latest_age_s=stamp-out.stamp_s;
                diagnostic->thrust_span=high-low;diagnostic->covered_span_s=stamp-it->stamp_s;
            }
            if(it->stamp_s<=stamp-window) { covered=true;break; }
        }
        const bool valid=found && covered && stamp-out.stamp_s<=.06 && high-low<=variation;
        if(diagnostic) diagnostic->reason=!found?"no_causal_sample":!covered?"window_not_covered":
            stamp-out.stamp_s>.06?"latest_age_over_60ms":high-low>variation?"thrust_variation_over_0p002":"ready";
        return valid;
    }

private:
    std::deque<StampedThrust> samples_;
};

struct MpcReferenceSample {
    Eigen::VectorXd state;
    Eigen::Vector3d jerk{Eigen::Vector3d::Zero()};
    int command_index{0};
    double delay_s{0.0};
};

// Sample the piecewise-constant jerk solution at an exact offset from X_0.
// Zero delay means X_0, a fractional step is integrated only for that fraction,
// and a request beyond the horizon stops at the last predicted state.
// advance() uses the planner's SystemModel, including its configured drag.
template <class JerkAt, class Advance>
MpcReferenceSample sampleMpcReference(const Eigen::VectorXd& initial_state,
                                     double requested_delay_s, double step_s,
                                     int horizon, JerkAt jerk_at, Advance advance) {
    if (!std::isfinite(requested_delay_s) || requested_delay_s < 0.0 ||
        !std::isfinite(step_s) || step_s <= 0.0 || horizon <= 0) {
        throw std::invalid_argument("invalid MPC reference sampling time");
    }
    MpcReferenceSample out;
    out.state = initial_state;
    out.delay_s = std::min(requested_delay_s, step_s * horizon);
    for (int i = 0; i < horizon; ++i) {
        const double duration = std::min(step_s, out.delay_s - i * step_s);
        if (duration <= 0.0) break;
        out.state = advance(out.state, jerk_at(i), duration);
    }
    // Use the jerk on the right of a segment boundary (last one at the horizon).
    out.command_index = std::min(horizon - 1, static_cast<int>(
        std::floor(out.delay_s / step_s + 1e-10)));
    out.jerk = jerk_at(out.command_index);
    return out;
}

}  // namespace our_ipc

#endif
