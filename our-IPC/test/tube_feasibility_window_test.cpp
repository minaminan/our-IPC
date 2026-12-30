#include "simulation_feasibility_window.h"
#include "sfc_cache.h"
#include <iostream>
#include <stdexcept>
int main(){
 int n=0;auto check=[&](bool x,const char* s){if(!x)throw std::runtime_error(s);std::cout<<"PASS "<<s<<'\n';++n;};
 our_ipc::Corridor raw(6,4);raw<<2,0,0,-2,-2,0,0,-2,0,3,0,-3,0,-3,0,-3,0,0,4,-4,0,0,-4,-4;
 const Eigen::Vector3d p(.1,.2,.3);
 const auto shrunk=sfc_cache::shrinkPlanes(raw,.47);
 auto result=our_ipc::checkTubeWindow({raw},{shrunk},{p},.47,.01);
 check(result.valid&&result.covered,"scaled_plane_metric_window");
 check((our_ipc::undoTubeShrink(shrunk,.47)-raw).norm()<1e-12,"raw_effective_roundtrip");
 check(!our_ipc::checkTubeWindow({raw},{sfc_cache::shrinkPlanes(raw,.17)},{p},.47,.01).valid,"detect_stale_mpc_base_radius");
 check(!our_ipc::checkTubeWindow({raw},{sfc_cache::shrinkPlanes(shrunk,.47)},{p},.47,.01).valid,"detect_double_shrink");
 auto narrow=raw;narrow.col(3)*=.35;
 check(!our_ipc::checkTubeWindow({narrow},{sfc_cache::shrinkPlanes(narrow,.47)},{Eigen::Vector3d::Zero()},.47,.01).covered,"required_budget_cannot_be_clipped_to_narrow_window");
 check(!our_ipc::checkTubeWindow({raw,raw},{shrunk},{p},.47,.01).valid,"reject_missing_horizon_corridor");
 check(!our_ipc::checkTubeWindow({raw},{shrunk},{Eigen::Vector3d(0,0,1)},.47,.01).covered,"last_node_is_checked");
 auto deg=raw;deg.row(0).head<3>().setZero();
 check(!our_ipc::checkTubeWindow({deg},{deg},{p},.47,.01).valid,"reject_degenerate_halfspace");
 auto nan=raw;nan(0,3)=std::numeric_limits<double>::quiet_NaN();
 check(!our_ipc::checkTubeWindow({nan},{shrunk},{p},.47,.01).valid,"reject_nonfinite_geometry");
 check(!our_ipc::checkTubeWindow({raw},{shrunk},{p},.47,-.01).valid,"reject_negative_epsilon");
 sfc_cache::SFCCache cache;cache.setParams(true,1,.17,0);cache.update({raw},1,1);
 cache.setShrink(.47);cache.invalidate(sfc_cache::R_CTRL_ABNORMAL);
 std::vector<int> cover;sfc_cache::InvalidReason why;
 check(!cache.tryAssign(p,{p},1,cover,why,1.1),"radius_change_blocks_stale_cache");
 cache.update({raw},1,1.1);
 check(our_ipc::checkTubeWindow({raw},{cache.corridorPlanes(0)},{p},cache.shrink(),.01).covered,"rebuilt_cache_and_mpc_share_required_radius");
 std::cout<<"ALL_PASS "<<n<<'\n';
}
