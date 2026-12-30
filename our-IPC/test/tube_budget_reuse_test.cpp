#include "simulation_feasibility_window.h"
#include "sfc_cache.h"
#include <iostream>
#include <stdexcept>
int main(){
 int n=0;auto check=[&](bool ok,const char* what){if(!ok)throw std::runtime_error(what);++n;std::cout<<"PASS "<<what<<'\n';};
 our_ipc::Corridor raw(6,4);raw<<1,0,0,-1,-1,0,0,-1,0,1,0,-1,0,-1,0,-1,0,0,1,-1,0,0,-1,-1;
 our_ipc::MpcMotionBounds b;b.v_min=b.a_min=b.j_min=Eigen::Vector3d::Constant(-1);b.v_max=b.a_max=b.j_max=-b.v_min;
 our_ipc::MpcPlan old;old.initial.setZero();old.initial[0]=.5;old.initial[3]=.1;old.step=.1;old.origin_steady=10;old.source_stamp=100;old.jerk.assign(15,Eigen::Vector3d::Zero());
 std::vector<our_ipc::Corridor> old_corridors(15,sfc_cache::shrinkPlanes(raw,.1)),current(15,sfc_cache::shrinkPlanes(raw,.45));
 check(our_ipc::checkMpcPlan(old,old.initial,10,b,old_corridors,.2,.1,0).valid,"old_plan_valid_under_old_budget");
 check(our_ipc::checkTubeWindow({raw},{current[0]},{old.initial.head<3>()},.45,.01).covered,"current_reference_window_can_remain_valid");
 check(!our_ipc::checkMpcPlan(old,old.initial,10,b,current,.2,.1,0).valid,"old_tail_rejected_against_grown_current_budget");
 check(!our_ipc::checkMpcPlan(old,old.initial,10.21,b,old_corridors,.2,.1,0).valid,"budget_recheck_never_renews_plan_age");
 std::cout<<"ALL_PASS "<<n<<'\n';
}
