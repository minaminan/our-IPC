#include "mpc.h"
#include <iostream>

static void require(bool x,const char* why) { if(!x) throw std::runtime_error(why); }
static our_ipc::Corridor box(double radius=10) {
    our_ipc::Corridor p(6,4);
    p << 1,0,0,-radius, -1,0,0,-radius, 0,1,0,-radius,
         0,-1,0,-radius, 0,0,1,-radius, 0,0,-1,-radius;
    return p;
}
int main() {
    ros::Time::init();
    try {
        our_ipc::MpcMotionBounds bounds;
        bounds.v_min=bounds.a_min=bounds.j_min=Eigen::Vector3d::Constant(-10);
        bounds.v_max=bounds.a_max=bounds.j_max=Eigen::Vector3d::Constant(10);
        our_ipc::MpcPlan plan; plan.step=.1; plan.origin_steady=10; plan.source_stamp=100;
        plan.jerk={{1,0,0},{-1,0,0},{2,0,0},{0,0,0}};
        std::vector<our_ipc::Corridor> corridors(4,box());
        auto state=our_ipc::MpcState::Zero().eval();
        auto checked=our_ipc::checkMpcPlan(plan,state,10.01,bounds,corridors,.3,.02,0);
        require(checked.valid && std::abs(checked.command_state[6]-.02)<1e-10 && checked.command_jerk.x()==1,
                "10ms incorrectly shifted a 100ms jerk segment");
        checked=our_ipc::checkMpcPlan(plan,state,10.09,bounds,corridors,.3,.02,0);
        require(checked.valid && std::abs(checked.command_state[6])<1e-10 && checked.command_jerk.x()==-1,
                "fractional cross-knot integration wrong");
        checked=our_ipc::checkMpcPlan(plan,state,10.1,bounds,corridors,.3,0,0);
        require(checked.valid && checked.command_jerk.x()==-1,"knot jerk not right continuous");
        require(!our_ipc::checkMpcPlan(plan,state,10.4,bounds,corridors,1,.01,0).valid,"exhausted plan replayed terminal jerk");
        require(!our_ipc::checkMpcPlan(plan,state,10.21,bounds,corridors,.2,.01,0).valid,"plan deadline renewed");
        auto missing=corridors; missing[1].resize(0,4);
        require(!our_ipc::checkMpcPlan(plan,state,10,bounds,missing,.3,.01,0).valid,"missing future corridor ignored");
        auto narrow=corridors; narrow[0](0,3)=.001;
        require(!our_ipc::checkMpcPlan(plan,state,10,bounds,narrow,.3,.01,0).valid,"new corridor ignored");
        narrow=corridors; narrow[0].row(0).setZero();
        require(!our_ipc::checkMpcPlan(plan,state,10,bounds,narrow,.3,.01,0).valid,"zero plane accepted");
        narrow=corridors; narrow[0](0,0)=std::numeric_limits<double>::quiet_NaN();
        require(!our_ipc::checkMpcPlan(plan,state,10,bounds,narrow,.3,.01,0).valid,"NaN plane accepted");
        std::string why;
        auto x=state; x[3]=1; x[6]=-2;
        auto slab=box(); slab(0,3)=-.1;
        require(!our_ipc::segmentFeasible(x,{0,0,0},1,bounds,slab,0,why),"interior position excursion missed");
        x=state; x[6]=2;
        auto speed_bounds=bounds; speed_bounds.v_max.x()=.4;
        require(!our_ipc::segmentFeasible(x,{-4,0,0},1,speed_bounds,box(),0,why),"interior velocity excursion missed");

        MPCParameters params;
        params.velocity_min=Eigen::Vector3d::Constant(-.5); params.velocity_max=-params.velocity_min;
        params.acceleration_min=Eigen::Vector3d::Constant(-.6); params.acceleration_max=-params.acceleration_min;
        params.jerk_min=Eigen::Vector3d::Constant(-1.2); params.jerk_max=-params.jerk_min;
        MPCPlannerClass mpc(params);
        mpc.SetStatus({0,0,1},{.3,0,0},{0,0,0});
        mpc.SetTerminalStop(true,{0,0,1},.35);
        for(int k=0;k<mpc.MPC_HORIZON;++k) { auto p=box(); mpc.SetFSC(p,k); mpc.SetGoal({0,0,1},{0,0,0},{0,0,0},k); }
        require(mpc.Run(),"same MPC cannot solve moving-state stop");
        auto hold=mpc.CopyPlan(10,100);
        auto end=hold.initial;
        for(const auto& j:hold.jerk) end=our_ipc::integrateJerk(end,j,hold.step);
        require(end.segment<3>(3).norm()<1e-5 && end.tail<3>().norm()<1e-5,"terminal stop is only a cost");
        require(std::abs(end.x())<=.35001,"stop escaped fixed anchor region");
        std::vector<our_ipc::Corridor> hold_corridors(15,box());
        require(our_ipc::checkMpcPlan(hold,hold.initial,10,mpc.MotionBounds(),hold_corridors,.2,.1,0).valid,
                "stop trajectory failed continuous validation");
        // Independent triple-integrator closed loop: drive a moving state to a
        // fixed anchor, using exactly the same MPC, no position PID.
        our_ipc::MpcState actual=hold.initial;
        for(int tick=0;tick<500;++tick) {
            mpc.SetStatus(actual.head<3>(),actual.segment<3>(3),actual.tail<3>());
            mpc.SetTerminalStop(true,{0,0,1},.35);
            for(int k=0;k<15;++k) { auto p=box(); mpc.SetFSC(p,k); mpc.SetGoal({0,0,1},{0,0,0},{0,0,0},k); }
            require(mpc.Run(),"closed-loop fixed-anchor hold solve failed");
            auto candidate=mpc.CopyPlan(10+tick*.01,100+tick*.01);
            auto check=our_ipc::checkMpcPlan(candidate,actual,10+tick*.01,mpc.MotionBounds(),hold_corridors,.2,.01,0);
            require(check.valid,"hold violated continuous constraints");
            actual=check.command_state;
        }
        require(actual.head<3>().isApprox(Eigen::Vector3d(0,0,1),.02) && actual.segment<3>(3).norm()<.03,
                "fixed-anchor hold did not settle");
        mpc.SetTerminalStop(false);
        mpc.SetStatus({0,0,1},{0,0,0},{0,0,0});
        for(int k=0;k<15;++k) { auto p=box();mpc.SetFSC(p,k);mpc.SetGoal({.5,0,1},{0,0,0},{0,0,0},k); }
        require(mpc.Run(),"terminal stop constraint leaked into resumed mission");
        auto moving=mpc.CopyPlan(20,110); auto moving_end=moving.initial;
        for(auto& j:moving.jerk) moving_end=our_ipc::integrateJerk(moving_end,j,.1);
        require(moving_end.x()>.35,"resumed mission still trapped in hold region");
        std::cout << "PASS substep timing, tail expiry, new/invalid corridors, interior extrema, same-MPC stop/hold/resume\n";
    } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
