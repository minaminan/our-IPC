#pragma once
#include <visualization_msgs/MarkerArray.h>
#include <Eigen/Geometry>
#include <array>

namespace so3_quadrotor {
// Geometry is in metres. Display enlargement is applied only to the markers.
inline visualization_msgs::MarkerArray cf2Visual(const Eigen::Vector3d& pos,
        const Eigen::Quaterniond& q,const Eigen::Vector4d& phase,double arm,double prop,
        double scale,const ros::Time& stamp) {
    using V=Eigen::Vector3d;using Q=Eigen::Quaterniond;using M=visualization_msgs::Marker;
    visualization_msgs::MarkerArray out;
    auto shape=[&](int type,V offset,V size,V color,double alpha=1.,Q local=Q::Identity()) {
        M m;m.header.frame_id="world";m.header.stamp=stamp;m.ns="cf2_brushless";m.id=out.markers.size();
        m.type=type;m.action=M::ADD;const V p=pos+q*(scale*offset);Q r=q*local;
        m.pose.position.x=p.x();m.pose.position.y=p.y();m.pose.position.z=p.z();
        m.pose.orientation.w=r.w();m.pose.orientation.x=r.x();m.pose.orientation.y=r.y();m.pose.orientation.z=r.z();
        m.scale.x=scale*size.x();m.scale.y=scale*size.y();m.scale.z=scale*size.z();
        m.color.r=color.x();m.color.g=color.y();m.color.b=color.z();m.color.a=alpha;
        out.markers.push_back(m);
    };
    const V carbon(.10,.12,.15),pcb(.05,.35,.24),metal(.55,.59,.63),front(.96,.28,.05),rear(.15,.20,.28);
    shape(M::CUBE,{0,0,0},{.044,.033,.003},carbon);
    shape(M::CUBE,{0,0,.005},{.039,.030,.002},pcb);
    shape(M::CUBE,{-.003,0,.013},{.030,.020,.011},{.82,.83,.85}); // Battery
    shape(M::CUBE,{-.003,0,.019},{.006,.021,.0015},carbon); // Strap
    shape(M::CUBE,{.014,0,.007},{.008,.008,.003},{.12,.12,.14}); // Avionics
    const std::array<V,4> motors{{V(arm,0,0),V(-arm,0,0),V(0,arm,0),V(0,-arm,0)}};
    for(int i=0;i<4;++i) {
        const V m=motors[i];Q angle(Eigen::AngleAxisd(std::atan2(m.y(),m.x()),V::UnitZ()));
        shape(M::CUBE,m*.5,{arm,.006,.003},carbon,1.,angle);
        shape(M::CYLINDER,m+V(0,0,.004),{.010,.010,.012},metal);
        shape(M::CYLINDER,m+V(0,0,-.006),{.006,.006,.009},carbon); // Landing foot
        const Q spin(Eigen::AngleAxisd(phase[i],V::UnitZ()));
        shape(M::CUBE,m+V(0,0,.012),{2*prop,.004,.0015},i==0?front:rear,1.,spin);
        shape(M::CYLINDER,m+V(0,0,.012),{2*prop,2*prop,.0004},i==0?front:rear,.16);
        shape(M::CYLINDER,m+V(0,0,.014),{.005,.005,.003},metal);
    }
    shape(M::SPHERE,{.020,0,.005},{.004,.007,.004},front);
    shape(M::SPHERE,{-.020,.010,.005},{.003,.003,.003},{.1,1.,.2});
    shape(M::SPHERE,{-.020,-.010,.005},{.003,.003,.003},{.1,1.,.2});
    return out;
}
}
