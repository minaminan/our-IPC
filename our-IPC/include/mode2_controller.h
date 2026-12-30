#ifndef OUR_IPC_MODE2_CONTROLLER_H
#define OUR_IPC_MODE2_CONTROLLER_H

#include "bodyrate_reference_model.h"
#include "tracking_controller.h"
#include <string>

namespace our_ipc {

struct MotionReference {
    Eigen::Vector3d p{Eigen::Vector3d::Zero()}, v{Eigen::Vector3d::Zero()};
    Eigen::Vector3d a{Eigen::Vector3d::Zero()}, j{Eigen::Vector3d::Zero()};
    double stamp{0.0}, yaw{0.0};
    bool moving{false};
};

// Rest-to-rest seventh-order reference. A new segment is allowed only after
// the old one finishes; p/v/a/j are analytic derivatives of the same curve.
class SmoothPointReference {
public:
    void reset(const Eigen::Vector3d& p, double yaw, double now) {
        start_ = goal_ = p; yaw_ = yaw; start_time_ = now; duration_ = 0.0;
    }
    void start(const Eigen::Vector3d& goal, double now, double vmax, double amax, double jmax) {
        start_ = goal_; goal_ = goal; start_time_ = now;
        const double d = (goal_ - start_).norm();
        // Exact extrema: max s'=2.1875, max |s''|<7.514, max |s'''|=52.5.
        duration_ = d < 1e-9 ? 0.0 : std::max({0.5, 2.1875*d/vmax,
                     std::sqrt(7.514*d/amax), std::cbrt(52.5*d/jmax)}) * 1.001;
    }
    MotionReference sample(double now) const {
        MotionReference r; r.stamp = now; r.yaw = yaw_; r.p = goal_;
        if (duration_ <= 0.0 || now >= start_time_ + duration_) return r;
        const double u = std::max(0.0, (now - start_time_) / duration_);
        const double u2=u*u, u3=u2*u, u4=u3*u;
        const double s = u4*(35.0 + u*(-84.0 + u*(70.0 - 20.0*u)));
        const double sd = 140.0*u3*std::pow(1.0-u, 3);
        const double sdd = 420.0*u2*std::pow(1.0-u, 2)*(1.0-2.0*u);
        const double sddd = 840.0*u - 5040.0*u2 + 8400.0*u3 - 4200.0*u4;
        const Eigen::Vector3d delta = goal_ - start_;
        r.p = start_ + s*delta; r.v = sd/duration_*delta;
        r.a = sdd/(duration_*duration_)*delta;
        r.j = sddd/std::pow(duration_, 3)*delta; r.moving = true;
        return r;
    }
    const Eigen::Vector3d& goal() const { return goal_; }
    double duration() const { return duration_; }
private:
    Eigen::Vector3d start_{Eigen::Vector3d::Zero()}, goal_{Eigen::Vector3d::Zero()};
    double yaw_{0.0}, start_time_{0.0}, duration_{0.0};
};

struct Mode2Limits {
    double goal_step{0.20}, goal_error{0.25}, goal_speed{0.08};
    double ref_speed{0.10}, ref_acc{0.20}, ref_jerk{0.60};
    double acc_xy{0.80}, acc_z{0.60}, tilt_rad{8.0*M_PI/180.0};
    double brake_speed{0.30}, brake_release{0.07}, brake_acc{0.40};
    double land_speed{0.60}, land_speed_duration{0.20}, brake_timeout{4.0};
    double state_timeout{0.12}, future_tolerance{0.02}, max_dt{0.05};
    double integral_radius{0.15}, integral_limit{0.20};
    double actual_tilt_rad{35.0*M_PI/180.0};
    Eigen::Vector3d fence_min{-3.0,-3.0,0.30}, fence_max{3.0,3.0,2.40};
};

struct Mode2State {
    Eigen::Vector3d p{Eigen::Vector3d::Zero()}, v{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond q{Eigen::Quaterniond::Identity()};
    double stamp{0.0};
};

struct Mode2Output {
    bool valid{false}, request_land{false}, force_limited{false}, integral_frozen{false};
    bool rate_limited{false}, thrust_limited{false};
    int mode{0}; // 0 HOLD, 1 MOVING, 2 BRAKING, 3 BRAKE_HOLD, 4 FAULT
    std::string reason;
    MotionReference ref;
    Eigen::Vector3d force_raw{Eigen::Vector3d::Zero()}, force{Eigen::Vector3d::Zero()};
    Eigen::Vector3d integral{Eigen::Vector3d::Zero()}, omega{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond desired_q{Eigen::Quaterniond::Identity()};
    double thrust{0.0}, body_force_n{0.0}, tilt_rad{0.0};
};

// Defaults are the live tracking law. The offline comparison can remove one
// reference term at a time without duplicating the production controller.
struct Mode2ReferenceTerms {
    bool velocity{true}, acceleration{true};
};

// Shared by the ROS live path and the dynamics harness. No ROS calls, raw/PWM
// mapping, hidden MPC output or transport access inside this controller.
class Mode2Controller {
public:
    void configure(double mass, double hover, const Eigen::Vector3d& kp,
                   const Eigen::Vector3d& kv, const Eigen::Vector3d& ki,
                   const TrackingParams& tracking, const Mode2Limits& limits,
                   const Mode2ReferenceTerms& reference_terms = Mode2ReferenceTerms()) {
        model_ = BodyrateThrustModel(mass, hover); mass_ = mass; hover_ = hover;
        kp_ = kp; kv_ = kv; ki_ = ki; limits_ = limits; reference_terms_ = reference_terms;
        if (!kp.allFinite() || !kv.allFinite() || !ki.allFinite() ||
            kp.minCoeff() < 0 || kv.minCoeff() < 0 || ki.minCoeff() < 0)
            throw std::invalid_argument("mode2 gains must be finite and nonnegative");
        const double positive[] = {limits.goal_step,limits.goal_error,limits.goal_speed,
            limits.ref_speed,limits.ref_acc,limits.ref_jerk,limits.acc_xy,limits.acc_z,
            limits.tilt_rad,limits.brake_speed,limits.brake_release,limits.brake_acc,
            limits.land_speed,limits.land_speed_duration,limits.brake_timeout,
            limits.state_timeout,limits.max_dt,limits.integral_radius,limits.integral_limit,
            limits.actual_tilt_rad,tracking.kR,tracking.rate_limit_xy,tracking.rate_limit_z};
        for (double v:positive) if (!std::isfinite(v) || v <= 0)
            throw std::invalid_argument("mode2 limits must be finite and positive");
        if (!std::isfinite(limits.future_tolerance) || limits.future_tolerance < 0 ||
            limits.ref_speed >= limits.brake_speed || limits.brake_release >= limits.brake_speed ||
            limits.brake_speed >= limits.land_speed || limits.brake_acc > limits.acc_xy ||
            limits.brake_acc > limits.acc_z || limits.acc_z >= 9.81 ||
            limits.tilt_rad >= M_PI/2 || limits.actual_tilt_rad >= M_PI/2 ||
            !limits.fence_min.allFinite() || !limits.fence_max.allFinite() ||
            (limits.fence_max-limits.fence_min).minCoeff() <= 0 ||
            !tracking.feedback_enabled || !tracking.protection_enabled ||
            !std::isfinite(tracking.thrust_min) || !std::isfinite(tracking.thrust_max) ||
            tracking.thrust_min < 0 || tracking.thrust_max > 1 ||
            tracking.thrust_min >= hover || hover >= tracking.thrust_max)
            throw std::invalid_argument("inconsistent mode2 motion/execution limits");
        tracking_ = tracking; tracking_.kYaw = 0.0; attitude_.setParams(tracking_);
    }
    void reset(const Mode2State& state, double now) {
        if (!state.p.allFinite() || !state.q.coeffs().allFinite() ||
            !std::isfinite(now) || state.q.norm()<.90 || state.q.norm()>1.10) {
            initialized_=false; return;
        }
        const Eigen::Matrix3d rotation=state.q.normalized().toRotationMatrix();
        integral_.setZero(); yaw_ = std::atan2(rotation(1,0),rotation(0,0));
        reference_.reset(state.p,yaw_,now); last_now_=now; high_speed_since_=-1.0;
        brake_started_=-1.0; braking_=brake_latched_=false; initialized_=true;
    }
    std::string acceptGoal(const Eigen::Vector3d& goal, const Mode2State& state, double now) {
        if (!initialized_) return "controller not initialized";
        const auto error = validate(state,now);
        if (!error.empty()) return error;
        if (!goal.allFinite()) return "non-finite goal";
        if (!inside(goal)) return "goal outside motion geofence";
        if (brake_latched_) return "safety brake latched; explicit new Command required";
        if (reference_.sample(now).moving) return "previous reference is still moving";
        if (state.v.norm() > limits_.goal_speed) return "aircraft is not stationary";
        if ((goal-reference_.goal()).norm() > limits_.goal_step+1e-9) return "goal step exceeds acceptance limit";
        if ((goal-state.p).norm() > limits_.goal_error) return "goal too far from actual position";
        reference_.start(goal,now,limits_.ref_speed,limits_.ref_acc,limits_.ref_jerk);
        return "";
    }
    Mode2Output update(const Mode2State& state, double now, bool control_active) {
        return updateImpl(state,now,control_active,nullptr);
    }
    // External references use exactly the same feedback, mapping and safety
    // state as the internal smooth point generator. The live caller does not
    // use this entry until its separate MPC integration has been validated.
    Mode2Output updateReference(const Mode2State& state, const MotionReference& ref,
                               double now, bool control_active) {
        return updateImpl(state,now,control_active,&ref);
    }
    const SmoothPointReference& reference() const { return reference_; }
    const Mode2Limits& limits() const { return limits_; }
    void requestBrake(const Mode2State& state,double now) {
        if(!initialized_ || !validate(state,now).empty()) return;
        if(!brake_latched_) {
            brake_latched_=braking_=true;brake_started_=now;reference_.reset(state.p,yaw_,now);
        }
    }
private:
    Mode2Output updateImpl(const Mode2State& state, double now, bool control_active,
                          const MotionReference* external) {
        Mode2Output out;
        out.reason = validate(state,now);
        if (!initialized_) out.reason = "controller not initialized";
        const double dt = now-last_now_;
        if (out.reason.empty() && (!std::isfinite(dt) || dt <= 0 || dt > limits_.max_dt))
            out.reason = "control interval invalid or too long";
        if(out.reason.empty() && external && !brake_latched_) {
            if(!external->p.allFinite() || !external->v.allFinite() || !external->a.allFinite() ||
               !external->j.allFinite() || !std::isfinite(external->yaw) ||
               !std::isfinite(external->stamp) || external->stamp<=0 ||
               now-external->stamp>limits_.state_timeout || external->stamp-now>limits_.future_tolerance)
                out.reason="invalid or stale external reference";
            else if(!inside(external->p) || external->v.norm()>limits_.ref_speed+1e-6 ||
                    external->a.norm()>limits_.ref_acc+1e-6 || external->j.norm()>limits_.ref_jerk+1e-6)
                out.reason="external reference exceeds motion limits";
        }
        if (!out.reason.empty()) {
            out.mode=4; out.request_land=control_active; return out;
        }
        last_now_=now;
        const double speed=state.v.norm();
        if (control_active && speed > limits_.land_speed) {
            if (high_speed_since_<0) high_speed_since_=now;
            if (now-high_speed_since_>=limits_.land_speed_duration) {
                out.request_land=true; out.reason="persistent hard overspeed";
            }
        } else high_speed_since_=-1.0;
        if (speed>limits_.brake_speed && !braking_) {
            brake_latched_=braking_=true; brake_started_=now;
            reference_.reset(state.p,yaw_,now); // Explicit safety interruption.
        }
        if (braking_ && speed<limits_.brake_release) {
            if ((state.p-reference_.goal()).norm()<=limits_.goal_error) {
                braking_=false; reference_.reset(state.p,yaw_,now);
            }
        }
        if (braking_ && now-brake_started_>limits_.brake_timeout && control_active) {
            out.request_land=true; out.reason="braking timeout";
        }
        if (braking_ && (state.p-reference_.goal()).norm()>limits_.goal_error && control_active) {
            out.request_land=true; out.reason="braking displacement exceeds hold margin";
        }
        out.ref=external && !brake_latched_?*external:reference_.sample(now);
        out.mode=braking_?2:(brake_latched_?3:(out.ref.moving?1:0));
        const Eigen::Vector3d ep=state.p-out.ref.p;
        Eigen::Vector3d candidate=integral_;
        const bool integrate=control_active && !brake_latched_ && ep.norm()<=limits_.integral_radius;
        if (integrate) candidate=(integral_+ep*dt).cwiseMax(-limits_.integral_limit).cwiseMin(limits_.integral_limit);
        else out.integral_frozen=true;
        evaluate(state,out.ref,candidate,braking_,out);
        // Freeze only increments that drive the currently saturated direction
        // farther out. Unwinding increments remain allowed.
        for(int i=0;i<3;++i) {
            const double delta_force=-ki_(i)*(candidate(i)-integral_(i));
            if (delta_force*(out.force_raw(i)-out.force(i))>1e-12 ||
                ((out.rate_limited || out.thrust_limited) &&
                 std::abs(candidate(i))>std::abs(integral_(i))+1e-12)) {
                candidate(i)=integral_(i); out.integral_frozen=true;
            }
        }
        integral_=candidate;
        evaluate(state,out.ref,integral_,braking_,out);
        if (!out.force.allFinite() || !out.omega.allFinite() ||
            !out.desired_q.coeffs().allFinite() || !std::isfinite(out.thrust)) {
            out.mode=4; out.request_land=control_active; out.reason="non-finite control result";
            return out;
        }
        out.integral=integral_; out.valid=true;
        return out;
    }
    bool inside(const Eigen::Vector3d& p) const {
        return (p.array()>=limits_.fence_min.array()).all() && (p.array()<=limits_.fence_max.array()).all();
    }
    std::string validate(const Mode2State& s,double now) const {
        if (!std::isfinite(now) || !std::isfinite(s.stamp) || s.stamp<=0 ||
            !s.p.allFinite() || !s.v.allFinite() || !s.q.coeffs().allFinite() ||
            s.q.norm()<.90 || s.q.norm()>1.10) return "invalid state";
        if (now-s.stamp>limits_.state_timeout || s.stamp-now>limits_.future_tolerance) return "stale or future state";
        if (!inside(s.p)) return "actual position outside motion geofence";
        if ((s.q.normalized()*Eigen::Vector3d::UnitZ()).z()<std::cos(limits_.actual_tilt_rad))
            return "actual tilt exceeds recovery envelope";
        return "";
    }
    void evaluate(const Mode2State& s,const MotionReference& ref,const Eigen::Vector3d& integ,
                  bool braking,Mode2Output& out) const {
        const Eigen::Vector3d gravity(0,0,9.81);
        const Eigen::Vector3d ref_a=reference_terms_.acceleration?ref.a:Eigen::Vector3d::Zero();
        const Eigen::Vector3d ref_v=reference_terms_.velocity?ref.v:Eigen::Vector3d::Zero();
        Eigen::Vector3d f=mass_*(gravity+ref_a)-kp_.cwiseProduct(s.p-ref.p)
            -kv_.cwiseProduct(s.v-ref_v)-ki_.cwiseProduct(integ);
        out.force_raw=f;
        if (braking && s.v.norm()>1e-8) {
            const Eigen::Vector3d direction=s.v.normalized();
            const double along=(f/mass_-gravity).dot(direction);
            if (along > -limits_.brake_acc) f-=mass_*(along+limits_.brake_acc)*direction;
        }
        f.z()=std::max(mass_*(9.81-limits_.acc_z),std::min(mass_*(9.81+limits_.acc_z),f.z()));
        const double xy=f.head<2>().norm();
        const double max_xy=std::min(mass_*limits_.acc_xy,f.z()*std::tan(limits_.tilt_rad));
        if(xy>max_xy) f.head<2>()*=max_xy/xy;
        const double max_force=mass_*9.81*tracking_.thrust_max/hover_;
        if(f.norm()>max_force) f*=max_force/f.norm();
        out.force=f; out.force_limited=(f-out.force_raw).norm()>1e-10;
        const Eigen::Vector3d zd=f.normalized();
        Eigen::Vector3d xc(std::cos(ref.yaw),std::sin(ref.yaw),0);
        Eigen::Vector3d yd=zd.cross(xc).normalized();
        Eigen::Matrix3d rd; rd.col(0)=yd.cross(zd);rd.col(1)=yd;rd.col(2)=zd;
        out.desired_q=Eigen::Quaterniond(rd);out.tilt_rad=std::acos(std::min(1.0,zd.z()));
        const Eigen::Quaterniond q=s.q.normalized();
        const double projected=f.dot(q*Eigen::Vector3d::UnitZ());
        const auto execution=attitude_.compute(out.desired_q,Eigen::Vector3d::Zero(),q,
                                               model_.normalizedThrust(projected));
        out.omega=execution.omega_cmd;out.thrust=execution.thrust_cmd;
        out.body_force_n=out.thrust/hover_*mass_*9.81;
        out.rate_limited=execution.rate_clamped;out.thrust_limited=execution.thrust_clamped;
    }
    Mode2Limits limits_;
    Mode2ReferenceTerms reference_terms_;
    TrackingParams tracking_;
    TrackingController attitude_;
    BodyrateThrustModel model_;
    double mass_{.0453},hover_{.42359},yaw_{0},last_now_{0},high_speed_since_{-1},brake_started_{-1};
    Eigen::Vector3d kp_{.1,.1,.45},kv_{.12,.12,.35},ki_{0,0,.20},integral_{Eigen::Vector3d::Zero()};
    SmoothPointReference reference_;
    bool initialized_{false},braking_{false},brake_latched_{false};
};
} // namespace our_ipc
#endif
