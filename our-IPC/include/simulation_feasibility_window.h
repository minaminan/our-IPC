#pragma once
#include "simulation_budget_alignment.h"
#include <algorithm>

namespace our_ipc {
// Input is an EMVP corridor after its own obstacle inflation and before the
// additional tube. Inverting a known uniform tube is exact up to roundoff.
inline Corridor undoTubeShrink(const Corridor& effective,double radius) {
    Corridor raw=effective;
    for(int j=0;j<raw.rows();++j)raw(j,3)-=raw.row(j).head<3>().norm()*radius;
    return raw;
}
struct TubeWindowCheck {
    bool valid{false},covered{false};
    double raw_margin{std::numeric_limits<double>::infinity()};
    double effective_margin{std::numeric_limits<double>::infinity()};
    double radius_error{0};
};
inline TubeWindowCheck checkTubeWindow(const std::vector<Corridor>& raw,
    const std::vector<Corridor>& effective,const std::vector<Eigen::Vector3d>& refs,
    double radius,double epsilon) {
    TubeWindowCheck result;
    if(raw.empty() || raw.size()!=effective.size() || raw.size()!=refs.size() ||
       !std::isfinite(radius) || radius<0 || !std::isfinite(epsilon) || epsilon<0)return result;
    for(size_t k=0;k<raw.size();++k) {
        if(raw[k].rows()==0 || raw[k].rows()!=effective[k].rows() ||
           !raw[k].allFinite() || !effective[k].allFinite() || !refs[k].allFinite())return result;
        for(int j=0;j<raw[k].rows();++j) {
            const double norm=raw[k].row(j).head<3>().norm();
            if(norm<1e-10 || (raw[k].row(j).head<3>()-effective[k].row(j).head<3>()).norm()>1e-10)return result;
            result.radius_error=std::max(result.radius_error,
                std::abs((effective[k](j,3)-raw[k](j,3))/norm-radius));
        }
        result.raw_margin=std::min(result.raw_margin,referenceMargin(raw[k],refs[k]));
        result.effective_margin=std::min(result.effective_margin,referenceMargin(effective[k],refs[k]));
    }
    result.valid=result.radius_error<=1e-10;
    result.covered=result.valid && result.effective_margin>=epsilon-1e-10;
    return result;
}
}
