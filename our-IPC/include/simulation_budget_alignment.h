#ifndef OUR_IPC_SIMULATION_BUDGET_ALIGNMENT_H
#define OUR_IPC_SIMULATION_BUDGET_ALIGNMENT_H

#include "mpc_plan_reuse.h"
#include <deque>
#include <limits>
#include <stdexcept>

namespace our_ipc {
struct PriorPlanResidual {
    bool valid{false};
    int reason{1}; // 0 valid; 1 no causal published plan; 2 outside horizon; 3 invalid observation.
    long plan_id{-1};
    double observation_stamp{0}, source_stamp{0}, publication_stamp{0}, age{0};
    Eigen::Vector3d observed{Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
    Eigen::Vector3d predicted{Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
    Eigen::Vector3d error{Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
};

// Diagnostic only. ROS publication time is availability, not measured motor execution.
// Never renew a plan's origin, repeat its last jerk or use an unpublished future plan.
class PublishedPlanHistory {
    struct Entry { MpcPlan plan; double publication; long id; };
    std::deque<Entry> entries_;
public:
    void clear() { entries_.clear(); }
    bool add(const MpcPlan& plan, double publication, long id) {
        if(!plan.valid() || !std::isfinite(plan.source_stamp) ||
           !std::isfinite(publication) || publication<plan.source_stamp) return false;
        for(const auto& j:plan.jerk) if(!j.allFinite()) return false;
        if(!entries_.empty() && publication<entries_.back().publication) clear();
        entries_.push_back({plan,publication,id});
        while(entries_.size()>256) entries_.pop_front();
        return true;
    }
    PriorPlanResidual query(double stamp,const Eigen::Vector3d& observed) const {
        PriorPlanResidual r; r.observation_stamp=stamp; r.observed=observed;
        if(!std::isfinite(stamp) || !observed.allFinite()) { r.reason=3; return r; }
        for(auto it=entries_.rbegin();it!=entries_.rend();++it) {
            const auto& plan=it->plan;
            if(it->publication>stamp || plan.source_stamp>stamp) continue;
            const double elapsed=stamp-plan.source_stamp;
            r.source_stamp=plan.source_stamp; r.publication_stamp=it->publication;
            r.age=elapsed; r.plan_id=it->id;
            if(elapsed>plan.step*plan.jerk.size()) { r.reason=2; return r; }
            MpcState x=plan.initial;
            double remaining=elapsed;
            for(size_t k=0;k<plan.jerk.size() && remaining>0;++k) {
                const double dt=std::min(remaining,plan.step);
                x=integrateJerk(x,plan.jerk[k],dt); remaining-=dt;
            }
            r.predicted=x.head<3>(); r.error=observed-r.predicted;
            r.valid=x.allFinite() && r.error.allFinite(); r.reason=r.valid?0:3;
            return r;
        }
        return r;
    }
};

struct ConsistentTubeBudget {
    double instantaneous_speed{0}, window_speed_upper{0};
    double monitor_threshold{0}, reserved_tracking{0}, radius{0};
};

// For zero-drag piecewise-constant jerk with bounded node velocities and
// linearly varying acceleration: any point is <=dt/2 from a bounded endpoint.
// Hence ||v(t)|| <= max(||v0||,||v_box||)+dt/2*max(||a0||,||a_box||).
// This conservative bound covers the entire horizon, not just its first node.
inline ConsistentTubeBudget consistentTubeBudget(double other,double r0,double kv,double step,
    const Eigen::Vector3d& v,const Eigen::Vector3d& a,const MpcMotionBounds& bounds) {
    if(!std::isfinite(other) || !std::isfinite(r0) || !std::isfinite(kv) ||
       !std::isfinite(step) || other<0 || r0<0 || kv<0 || step<=0 ||
       !v.allFinite() || !a.allFinite() || !bounds.v_min.allFinite() || !bounds.v_max.allFinite() ||
       !bounds.a_min.allFinite() || !bounds.a_max.allFinite() ||
       (bounds.v_min.array()>bounds.v_max.array()).any() ||
       (bounds.a_min.array()>bounds.a_max.array()).any()) throw std::invalid_argument("invalid tube budget inputs");
    const auto vb=bounds.v_min.cwiseAbs().cwiseMax(bounds.v_max.cwiseAbs());
    const auto ab=bounds.a_min.cwiseAbs().cwiseMax(bounds.a_max.cwiseAbs());
    ConsistentTubeBudget result;
    result.instantaneous_speed=v.norm();
    result.window_speed_upper=std::max(v.norm(),vb.norm())+.5*step*std::max(a.norm(),ab.norm());
    result.monitor_threshold=r0+kv*result.instantaneous_speed;
    result.reserved_tracking=r0+kv*result.window_speed_upper;
    result.radius=other+result.reserved_tracking;
    return result;
}

inline double referenceMargin(const Corridor& planes,const Eigen::Vector3d& point) {
    if(planes.rows()==0 || !planes.allFinite() || !point.allFinite()) return -std::numeric_limits<double>::infinity();
    double margin=std::numeric_limits<double>::infinity();
    for(int i=0;i<planes.rows();++i) {
        const double norm=planes.row(i).head<3>().norm();
        if(norm<1e-10) return -std::numeric_limits<double>::infinity();
        margin=std::min(margin,-(planes.row(i).head<3>().dot(point)+planes(i,3))/norm);
    }
    return margin;
}
} // namespace our_ipc
#endif
