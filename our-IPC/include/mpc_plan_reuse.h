#ifndef OUR_IPC_MPC_PLAN_REUSE_H
#define OUR_IPC_MPC_PLAN_REUSE_H

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace our_ipc {
using MpcState = Eigen::Matrix<double,9,1>;
using Corridor = Eigen::Matrix<double,Eigen::Dynamic,4>;
struct MpcMotionBounds {
    Eigen::Vector3d v_min, v_max, a_min, a_max, j_min, j_max;
};
struct MpcPlan {
    MpcState initial{MpcState::Zero()};
    std::vector<Eigen::Vector3d> jerk;
    double step{0}, origin_steady{0}, source_stamp{0};
    bool valid() const { return !jerk.empty() && std::isfinite(step) && step>0 &&
        std::isfinite(origin_steady) && initial.allFinite(); }
};
struct MpcPlanCheck {
    bool valid{false};
    std::string reason;
    MpcState command_state{MpcState::Zero()};
    MpcState terminal_state{MpcState::Zero()};
    Eigen::Vector3d command_jerk{Eigen::Vector3d::Zero()};
    double age{0}, remaining{0};
};

// Exact zero-drag, piecewise-constant jerk dynamics used by the task MPC.
inline MpcState integrateJerk(const MpcState& x, const Eigen::Vector3d& j, double t) {
    MpcState y;
    y.head<3>()=x.head<3>()+t*x.segment<3>(3)+.5*t*t*x.tail<3>()+(t*t*t/6)*j;
    y.segment<3>(3)=x.segment<3>(3)+t*x.tail<3>()+.5*t*t*j;
    y.tail<3>()=x.tail<3>()+t*j;
    return y;
}
inline std::vector<double> polynomialRoots(double a, double b, double c, double duration) {
    std::vector<double> result;
    auto add=[&](double t) { if(std::isfinite(t) && t>0 && t<duration) result.push_back(t); };
    if(std::abs(a)<1e-12) { if(std::abs(b)>1e-12) add(-c/b); }
    else {
        const double d=b*b-4*a*c;
        if(d>=0) {
            const double q=-.5*(b+std::copysign(std::sqrt(d),b));
            if(std::abs(q)>1e-15) { add(q/a); add(c/q); }
            else add(-b/(2*a));
        }
    }
    return result;
}
inline bool within(const Eigen::Vector3d& x,const Eigen::Vector3d& lo,const Eigen::Vector3d& hi) {
    return x.allFinite() && (x.array()>=lo.array()-1e-5).all() && (x.array()<=hi.array()+1e-5).all();
}
inline bool segmentFeasible(const MpcState& x,const Eigen::Vector3d& j,double duration,
                            const MpcMotionBounds& b,const Corridor& planes,double margin,std::string& why) {
    if(!x.allFinite() || !j.allFinite() || planes.rows()==0 || !planes.allFinite()) {
        why="invalid state/jerk/corridor"; return false;
    }
    if(!within(j,b.j_min,b.j_max)) { why="jerk bound"; return false; }
    const MpcState end=integrateJerk(x,j,duration);
    if(!within(x.tail<3>(),b.a_min,b.a_max) || !within(end.tail<3>(),b.a_min,b.a_max) ||
       !within(x.segment<3>(3),b.v_min,b.v_max) || !within(end.segment<3>(3),b.v_min,b.v_max)) {
        why="raw velocity/acceleration bound"; return false;
    }
    for(int a=0;a<3;++a) {
        if(std::abs(j[a])>1e-12) {
            const double t=-x[6+a]/j[a];
            if(t>0 && t<duration && !within(integrateJerk(x,j,t).segment<3>(3),b.v_min,b.v_max)) {
                why="interior velocity bound"; return false;
            }
        }
    }
    for(int k=0;k<planes.rows();++k) {
        const Eigen::Vector3d n=planes.row(k).head<3>();
        const double norm=n.norm();
        if(norm<1e-10) { why="degenerate corridor plane"; return false; }
        auto times=polynomialRoots(.5*n.dot(j),n.dot(x.tail<3>()),n.dot(x.segment<3>(3)),duration);
        times.push_back(0); times.push_back(duration);
        for(double t:times) if(n.dot(integrateJerk(x,j,t).head<3>())+planes(k,3)+margin*norm>1e-5*norm) {
            why="continuous corridor violation"; return false;
        }
    }
    return true;
}

// Validate the ENTIRE unexpired tail from today's raw state against today's
// per-step corridors. Split both at old jerk changes and new corridor changes.
// No index clamping, zero padding, or renewal of the original plan deadline.
inline MpcPlanCheck checkMpcPlan(const MpcPlan& plan,const MpcState& current,double now,
                               const MpcMotionBounds& bounds,const std::vector<Corridor>& corridors,
                               double max_age,double command_lookahead,double margin) {
    MpcPlanCheck out;
    auto fail=[&](const char* why) { out.reason=why; return out; };
    if(!plan.valid() || !current.allFinite() || !std::isfinite(now) || !std::isfinite(max_age) ||
       !std::isfinite(command_lookahead) || !std::isfinite(margin) || max_age<=0 || margin<0)
        return fail("no valid plan/state/settings");
    out.age=now-plan.origin_steady;
    out.remaining=plan.step*plan.jerk.size()-out.age;
    if(out.age<0 || out.age>max_age) return fail("plan age exceeded");
    if(command_lookahead<0 || out.remaining<=command_lookahead+1e-8) return fail("plan exhausted");
    if(corridors.size()<static_cast<size_t>(std::ceil(out.remaining/plan.step-1e-8)))
        return fail("missing current corridor coverage");
    MpcState state=current;
    double elapsed=0;
    bool command_found=false;
    while(elapsed<out.remaining-1e-8) {
        const int old_index=static_cast<int>(std::floor((out.age+elapsed+1e-9)/plan.step));
        const int corridor_index=static_cast<int>(std::floor((elapsed+1e-9)/plan.step));
        if(old_index<0 || old_index>=static_cast<int>(plan.jerk.size()) ||
           corridor_index>=static_cast<int>(corridors.size())) return fail("plan/corridor exhausted");
        const double next=std::min({out.remaining,(old_index+1)*plan.step-out.age,(corridor_index+1)*plan.step});
        const double dt=next-elapsed;
        if(dt<=1e-9) return fail("invalid time alignment");
        if(!segmentFeasible(state,plan.jerk[old_index],dt,bounds,corridors[corridor_index],margin,out.reason)) return out;
        if(!command_found && command_lookahead<next+1e-8) {
            out.command_state=integrateJerk(state,plan.jerk[old_index],std::max(0.,command_lookahead-elapsed));
            // Right-continuous jerk at a knot; no repeated terminal segment.
            const int command_index=std::min(static_cast<int>(plan.jerk.size())-1,
                static_cast<int>(std::floor((out.age+command_lookahead+1e-9)/plan.step)));
            out.command_jerk=plan.jerk[command_index]; command_found=true;
        }
        state=integrateJerk(state,plan.jerk[old_index],dt); elapsed=next;
    }
    out.valid=command_found;
    out.terminal_state=state;
    if(!out.valid) out.reason="command outside certified tail";
    return out;
}
}  // namespace our_ipc
#endif
