#ifndef OUR_IPC_TASK_STATE_ESTIMATOR_H
#define OUR_IPC_TASK_STATE_ESTIMATOR_H

#include <Eigen/Dense>
#include <deque>
#include <cmath>

namespace our_ipc {
// Causal, source-time quadratic velocity fit. No truth/IMU/future commands.
// The endpoint derivative estimates acceleration at the latest source stamp;
// external velocity filtering delay is not undone by this fit.
class TaskVelocityAcceleration {
public:
    struct Sample { double stamp; Eigen::Vector3d velocity; };
    bool add(double stamp,const Eigen::Vector3d& velocity,double window=.04) {
        valid=false;
        if(!std::isfinite(stamp) || stamp<=0 || !velocity.allFinite() ||
           (!samples_.empty() && stamp<=samples_.back().stamp)) return false;
        if(!samples_.empty() && stamp-samples_.back().stamp>.12) samples_.clear();
        samples_.push_back({stamp,velocity});
        while(samples_.size()>64 || (samples_.size()>1 && stamp-samples_.front().stamp>window)) samples_.pop_front();
        if(samples_.size()<5 || stamp-samples_.front().stamp<window*.65) return false;
        Eigen::MatrixXd design(samples_.size(),3),values(samples_.size(),3);
        for(size_t i=0;i<samples_.size();++i) {
            const double t=(samples_[i].stamp-stamp)/window;
            design.row(i)<<1,t,.5*t*t;values.row(i)=samples_[i].velocity.transpose();
        }
        const auto qr=design.colPivHouseholderQr();
        if(qr.rank()!=3) return false;
        Eigen::MatrixXd coefficients=qr.solve(values);
        acceleration=coefficients.row(1).transpose()/window;
        residual=(design*coefficients-values).rowwise().norm().maxCoeff();
        valid=acceleration.allFinite() && std::isfinite(residual);
        return valid;
    }
    bool valid{false};
    double residual{0};
    Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
private:
    std::deque<Sample> samples_;
};
}  // namespace our_ipc
#endif
