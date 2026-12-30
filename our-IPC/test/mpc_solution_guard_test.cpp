#include "mpc.h"
#include <iostream>
#include <limits>

static void require(bool value,const char* message) {
    if(!value)throw std::runtime_error(message);
}

int main() {
    ros::Time::init();
    try {
        MPCParameters parameters;
        MPCPlannerClass planner(parameters);
        Eigen::Vector3d command;
        planner.GetOptimCmd(command,0);
        require(command.isZero(),"uninitialized solver exposed a command");
        auto reference=[&]() {
            planner.SetStatus({0,0,1},{0,0,0},{0,0,0});
            for(int k=0;k<planner.MPC_HORIZON;++k)planner.SetGoal({.05,0,1},{0,0,0},{0,0,0},k);
        };
        reference();
        require(planner.Run(),"valid problem rejected");
        Eigen::Vector3d accepted;
        planner.GetOptimCmd(accepted,0);
        require(accepted.allFinite() && accepted.norm()>1e-6,"valid moving solution missing");
        planner.SetStatus({std::numeric_limits<double>::quiet_NaN(),0,1},{0,0,0},{0,0,0});
        require(!planner.Run(),"non-finite initial state accepted");
        planner.GetOptimCmd(command,0);
        require((command-accepted).norm()==0,"invalid state overwrote last verified plan");
        reference();
        Eigen::Matrix<double,Eigen::Dynamic,4> impossible(2,4);
        impossible<<1,0,0,1, -1,0,0,1;
        for(int k=0;k<planner.MPC_HORIZON;++k)planner.SetFSC(impossible,k);
        require(!planner.Run(),"infeasible solution accepted");
        planner.GetOptimCmd(command,0);
        require((command-accepted).norm()==0,"failed solve overwrote last verified plan");
        reference();
        require(planner.Run(),"solver did not recover after invalid/infeasible input");
        planner.GetOptimCmd(command,0);
        require(command.allFinite(),"recovered solution invalid");
        std::cout<<"PASS invalid input, infeasible solution, command retention and recovery\n";
    } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
