#include "task_state_estimator.h"
#include "bodyrate_reference_model.h"
#include <iostream>
#include <stdexcept>
#include <random>
static void require(bool b,const char* s) {if(!b)throw std::runtime_error(s);}
int main() {
    try {
        our_ipc::TaskVelocityAcceleration fit;
        for(int k=0;k<21;++k) {
            const double t=.003*k;
            fit.add(100+t,{.2+.3*t+.4*t*t,-.1+.2*t,.5},.04);
        }
        require(fit.valid,"source-time fit not ready");
        require((fit.acceleration-Eigen::Vector3d(.3+.8*.06,.2,0)).norm()<1e-9,"endpoint derivative wrong");
        require(!fit.add(100.05,{0,0,0}),"out-of-order sample accepted");
        require(!fit.valid,"invalid sample left old fit valid");
        require(!fit.add(101,{0,0,0}),"gap did not reset estimate");
        our_ipc::BodyrateThrustHistory history;
        for(int k=0;k<20;++k)history.add(100+.02*k,.42359);
        our_ipc::StampedThrust input;
        require(history.stableBefore(100.3,.18,.002,input),"stable past interval rejected");
        require(input.stamp_s<=100.3,"future command used");
        history.add(100.4,.45);
        require(!history.stableBefore(100.41,.18,.002,input),"changing input learned as stable");
        require(!history.stableBefore(100.01,.18,.002,input),"uncovered interval accepted");
        our_ipc::BodyrateThrustHistory missing;
        missing.add(100,.42359);missing.add(100.15,.42359);missing.add(100.2,.42359);
        require(!missing.stableBefore(100.2,.18,.002,input),"feedback hole accepted as continuous input");
        // Quantify noise amplification; do not silently label the derivative
        // a measurement or clip it into the planning envelope.
        std::mt19937 rng(1725);std::normal_distribution<double> noise(0,.001);
        our_ipc::TaskVelocityAcceleration noisy;
        double sum=0;int count=0;
        for(int i=0;i<1000;++i) {
            noisy.add(200+i*.005,{noise(rng),noise(rng),noise(rng)});
            if(noisy.valid) {sum+=noisy.acceleration.squaredNorm();++count;}
        }
        require(count>900,"noise study insufficient fits");
        std::cout<<"velocity sigma .001 => acceleration vector RMS "<<std::sqrt(sum/count)<<" m/s^2 (not flight validation)\n";
        std::cout<<"PASS causal source-stamp acceleration, startup/gap/order, stable past command gate\n";
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
