#include "simulation_budget_alignment.h"
#include "sfc_cache.h"
#include <iostream>
#include <stdexcept>

void check(bool condition,const char* name) {
    if(!condition) throw std::runtime_error(name);
    std::cout<<"PASS "<<name<<"\n";
}

int main() {
    our_ipc::MpcPlan plan;plan.initial.setZero();plan.initial[3]=.3;
    plan.step=.1;plan.source_stamp=100.;plan.origin_steady=1.;
    plan.jerk.assign(3,Eigen::Vector3d::Zero());
    our_ipc::PublishedPlanHistory history;
    check(history.add(plan,100.002,1),"accepted_publication");
    auto r=history.query(100.01,Eigen::Vector3d(.003,0,0));
    check(r.valid && r.error.norm()<1e-12,"constant_velocity_same_time_zero");
    const auto legacy=our_ipc::integrateJerk(plan.initial,Eigen::Vector3d::Zero(),.1);
    check(std::abs((plan.initial.head<3>()-legacy.head<3>()).norm()-.03)<1e-12,"legacy_forward_bias_3cm");
    check(!history.query(100.001,Eigen::Vector3d::Zero()).valid,"unpublished_plan_not_causal");
    auto next=plan;next.source_stamp=100.01;next.initial.head<3>()=Eigen::Vector3d(9,0,0);
    check(history.add(next,100.02,2),"second_publication");
    r=history.query(100.015,Eigen::Vector3d(.0045,0,0));
    check(r.valid && r.plan_id==1 && r.error.norm()<1e-12,"newer_future_publication_not_used");
    r=history.query(100.5,Eigen::Vector3d::Zero());
    check(!r.valid && r.reason==2 && !r.error.allFinite(),"no_terminal_jerk_extrapolation");
    history.clear();check(!history.query(100.05,Eigen::Vector3d::Zero()).valid,"execution_change_clears_reference");
    plan.jerk[0]=Eigen::Vector3d(1,0,0);plan.jerk[1]=Eigen::Vector3d(-1,0,0);
    history.add(plan,100.002,3);
    auto truth=our_ipc::integrateJerk(our_ipc::integrateJerk(plan.initial,plan.jerk[0],.1),plan.jerk[1],.05);
    r=history.query(100.15,truth.head<3>());
    check(r.valid && r.error.norm()<1e-12,"piecewise_jerk_fractional_time_alignment");
    check(!history.query(100.15,Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0)).valid,"invalid_observation_not_zero_error");
    auto bad=plan;bad.jerk[0].x()=std::numeric_limits<double>::infinity();
    check(!history.add(bad,100.003,4),"nonfinite_plan_not_accepted");
    our_ipc::MpcMotionBounds bounds{Eigen::Vector3d(-.5,-.5,-.3),Eigen::Vector3d(.5,.5,.3),
        Eigen::Vector3d::Constant(-.6),Eigen::Vector3d::Constant(.6),
        Eigen::Vector3d::Constant(-1.2),Eigen::Vector3d::Constant(1.2)};
    const auto budget=our_ipc::consistentTubeBudget(.12,.05,.1,.1,Eigen::Vector3d(.5,0,0),Eigen::Vector3d::Zero(),bounds);
    check(std::abs(budget.monitor_threshold-.10)<1e-12 && budget.reserved_tracking>=budget.monitor_threshold,
        "v05_monitor_10cm_reserved_not_5cm");
    check(budget.window_speed_upper>bounds.v_max.norm(),"inter_node_speed_allowance_included");
    const auto fixed=our_ipc::consistentTubeBudget(.12,.05,0,.1,Eigen::Vector3d(.5,0,0),Eigen::Vector3d::Zero(),bounds);
    check(std::abs(fixed.radius-.17)<1e-12 && std::abs(fixed.monitor_threshold-.05)<1e-12,"zero_kv_constant_budget");
    const auto overspeed=our_ipc::consistentTubeBudget(.12,.05,.1,.1,Eigen::Vector3d(1,0,0),Eigen::Vector3d::Zero(),bounds);
    check(overspeed.window_speed_upper>=1 && overspeed.reserved_tracking>=overspeed.monitor_threshold,"raw_speed_not_clipped_for_budget");
    bool rejected=false;
    try {our_ipc::consistentTubeBudget(.12,.05,-.1,.1,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),bounds);}
    catch(const std::invalid_argument&) {rejected=true;}
    check(rejected,"negative_budget_rejected");
    sfc_cache::PlaneMatrix cube(6,4);cube<<2,0,0,-2,-2,0,0,-2,0,3,0,-3,0,-3,0,-3,0,0,4,-4,0,0,-4,-4;
    const auto shrunk=sfc_cache::shrinkPlanes(cube,budget.radius);
    check(std::abs(our_ipc::referenceMargin(shrunk,Eigen::Vector3d::Zero())-(1-budget.radius))<1e-12,
        "unnormalized_planes_metric_shrink");
    auto narrow=cube;narrow.col(3)*=.20;
    check(our_ipc::referenceMargin(sfc_cache::shrinkPlanes(narrow,budget.radius),Eigen::Vector3d::Zero())<0,
        "narrow_corridor_reports_insufficient_budget");
    sfc_cache::SFCCache cache;cache.setParams(true,1,.17,0);
    cache.update({cube},1,100.);
    cache.setShrink(budget.radius);cache.invalidate(sfc_cache::R_INIT);
    std::vector<int> cover;sfc_cache::InvalidReason reason;
    check(!cache.tryAssign(Eigen::Vector3d::Zero(),{Eigen::Vector3d::Zero()},1,cover,reason,100.1),
        "radius_change_cannot_reuse_stale_shrink");
    cache.update({cube},1,100.1);
    check(std::abs(our_ipc::referenceMargin(cache.corridorPlanes(0),Eigen::Vector3d::Zero())-(1-budget.radius))<1e-12,
        "rebuild_uses_raw_planes_once");
    std::cout<<"ALL_PASS 20\n";
}
