#ifndef MPC_H_
#define MPC_H_

#include <ros/ros.h>

#include <Eigen/Eigen>
#include "OsqpEigen/OsqpEigen.h"
#include <stdexcept>
#include <limits>
#include "mpc_plan_reuse.h"

// Typed configuration for the offline adapter; the ROS constructor below keeps
// the existing live parameter loading and solver settings.
struct MPCParameters {
    // Optional fixed-height XY polygon bounds: speed, acceleration, jerk.
    // Zero preserves the legacy component-box formulation.
    Eigen::Vector3d planar_norm_limits{0,0,0};
    int horizon{15};
    double step{0.1};
    double position_weight{1000}, velocity_weight{0}, acceleration_weight{0};
    double jerk_weight{0.1}, jerk_difference_weight{0.2};
    double terminal_position_weight{2000}, terminal_velocity_weight{200}, terminal_acceleration_weight{200};
    Eigen::Vector3d velocity_min{-.1,-.1,-.1}, velocity_max{.1,.1,.1};
    Eigen::Vector3d acceleration_min{-.2,-.2,-.2}, acceleration_max{.2,.2,.2};
    Eigen::Vector3d jerk_min{-.6,-.6,-.6}, jerk_max{.6,.6,.6};
};

/* QP formulation:
    min 1/2* x^T H x + f^T x   subject to
    b <= Ax <= b (Ax = b),  d <= Ax <= f,  l <= x <= u
*/
struct mpc_osqp_t {
    Eigen::MatrixXd Ax;
    Eigen::MatrixXd Bx;
    Eigen::MatrixXd M;
    Eigen::MatrixXd C;
    Eigen::MatrixXd Q_bar;
    Eigen::MatrixXd R_bar, R_con_bar;

    Eigen::VectorXd u_low, u_upp, a_low, a_upp, v_low, v_upp;
    Eigen::VectorXd B_a, B_v, B_p;
    Eigen::MatrixXd A_a, A_v, A_p;
    Eigen::MatrixXd M_a, M_v, M_p;

    Eigen::MatrixXd T;
    Eigen::VectorXd D_T;

    Eigen::MatrixXd A_sys;
    Eigen::VectorXd A_sys_low, A_sys_upp;
    Eigen::MatrixXd A_sfc;
    Eigen::VectorXd A_sfc_low, A_sfc_upp;

    Eigen::MatrixXd H;
    Eigen::VectorXd f;
    Eigen::MatrixXd A;
    Eigen::VectorXd Alow, Aupp;
    Eigen::SparseMatrix<double> H_sparse;
    Eigen::SparseMatrix<double> A_sparse;

    Eigen::VectorXd u_optimal;
};

class MPCPlannerClass {
public:
    MPCPlannerClass(){}
    explicit MPCPlannerClass(const MPCParameters& p) {
        const double weights[] = {p.position_weight,p.velocity_weight,p.acceleration_weight,
            p.jerk_weight,p.jerk_difference_weight,p.terminal_position_weight,
            p.terminal_velocity_weight,p.terminal_acceleration_weight};
        if(p.horizon<2 || p.horizon>200 || !std::isfinite(p.step) || p.step<=0)
            throw std::invalid_argument("invalid MPC horizon/step");
        for(double weight:weights) if(!std::isfinite(weight) || weight<0)
            throw std::invalid_argument("invalid MPC weight");
        if(p.position_weight+p.terminal_position_weight<=0 || p.jerk_weight<=0)
            throw std::invalid_argument("MPC needs position tracking and positive jerk regularization");
        const Eigen::Vector3d lower[]={p.velocity_min,p.acceleration_min,p.jerk_min};
        const Eigen::Vector3d upper[]={p.velocity_max,p.acceleration_max,p.jerk_max};
        for(int i=0;i<3;++i) if(!lower[i].allFinite() || !upper[i].allFinite() ||
            (lower[i].array()>=upper[i].array()).any()) throw std::invalid_argument("invalid MPC bounds");
        if(!p.planar_norm_limits.allFinite() || (p.planar_norm_limits.array()<0).any())
            throw std::invalid_argument("invalid planar norm bounds");
        planar_norm_limits_=p.planar_norm_limits;
        strict_solution_=true;
        saturate_state_=false;
        MPC_HORIZON=p.horizon;MPC_STEP=p.step;ctrl_delay_=0;Drag_.setZero();
        R_p_=p.position_weight;R_v_=p.velocity_weight;R_a_=p.acceleration_weight;
        R_u_=p.jerk_weight;R_u_con_=p.jerk_difference_weight;
        R_pN_=p.terminal_position_weight;R_vN_=p.terminal_velocity_weight;R_aN_=p.terminal_acceleration_weight;
        v_min_=p.velocity_min;v_max_=p.velocity_max;
        a_min_=p.acceleration_min;a_max_=p.acceleration_max;
        u_min_=p.jerk_min;u_max_=p.jerk_max;
        ProblemFormation();
        X_0_=Eigen::VectorXd::Zero(9);X_r_=Eigen::VectorXd::Zero(9*MPC_HORIZON);
        planes_.resize(MPC_HORIZON);
    }
    MPCPlannerClass(ros::NodeHandle& nh) {
        Drag_.setZero();
        nh.param("/our_ipc_node/mpc/strict_solver", strict_solution_, false);
        nh.param("/our_ipc_node/mpc/solver_tolerance", solver_tolerance_, 1e-7);
        nh.param("/our_ipc_node/mpc/solver_max_iterations", solver_max_iterations_, 10000);
        nh.param("/our_ipc_node/mpc/solver_time_limit", solver_time_limit_, 0.0);
        nh.param("/our_ipc_node/mpc/normalize_corridor", normalize_corridor_, false);
        if(!std::isfinite(solver_tolerance_) || solver_tolerance_<=0 || solver_tolerance_>1e-5 ||
           solver_max_iterations_<100 || !std::isfinite(solver_time_limit_) || solver_time_limit_<0)
            throw std::invalid_argument("invalid MPC solver settings");

        nh.param("/our_ipc_node/mpc/horizon", MPC_HORIZON, 5);
        nh.param("/our_ipc_node/mpc/step",    MPC_STEP, 0.1);
        nh.param("/our_ipc_node/mpc/ctrl_delay", ctrl_delay_, 0);
        u_last_.resize(ctrl_delay_);
        for (int i = 0; i < u_last_.size(); i++) {
            u_last_[i] = Eigen::Vector3d::Zero();
        }

        nh.param("/our_ipc_node/mpc/R_p",  R_p_, 100.0);
        nh.param("/our_ipc_node/mpc/R_v",  R_v_, 0.0);
        nh.param("/our_ipc_node/mpc/R_a",  R_a_, 0.0);
        nh.param("/our_ipc_node/mpc/R_u",  R_u_, 10.0);
        nh.param("/our_ipc_node/mpc/R_u_con",  R_u_con_, 1.0);
        nh.param("/our_ipc_node/mpc/R_pN", R_pN_, 0.0);
        nh.param("/our_ipc_node/mpc/R_vN", R_vN_, 0.0);
        nh.param("/our_ipc_node/mpc/R_aN", R_aN_, 0.0);

        nh.param("/our_ipc_node/mpc/D_x", Drag_(0, 0), 0.0);
        nh.param("/our_ipc_node/mpc/D_y", Drag_(1, 1), 0.0);
        nh.param("/our_ipc_node/mpc/D_z", Drag_(2, 2), 0.0);

        nh.param("/our_ipc_node/mpc/vx_min", v_min_.x(), -1.0);
        nh.param("/our_ipc_node/mpc/vy_min", v_min_.y(), -1.0);
        nh.param("/our_ipc_node/mpc/vz_min", v_min_.z(), -1.0);
        nh.param("/our_ipc_node/mpc/vx_max", v_max_.x(),  1.0);
        nh.param("/our_ipc_node/mpc/vy_max", v_max_.y(),  1.0);
        nh.param("/our_ipc_node/mpc/vz_max", v_max_.z(),  1.0);

        nh.param("/our_ipc_node/mpc/ax_min", a_min_.x(), -1.0);
        nh.param("/our_ipc_node/mpc/ay_min", a_min_.y(), -1.0);
        nh.param("/our_ipc_node/mpc/az_min", a_min_.z(), -1.0);
        nh.param("/our_ipc_node/mpc/ax_max", a_max_.x(),  1.0);
        nh.param("/our_ipc_node/mpc/ay_max", a_max_.y(),  1.0);
        nh.param("/our_ipc_node/mpc/az_max", a_max_.z(),  1.0);

        nh.param("/our_ipc_node/mpc/ux_min", u_min_.x(), -1.0);
        nh.param("/our_ipc_node/mpc/uy_min", u_min_.y(), -1.0);
        nh.param("/our_ipc_node/mpc/uz_min", u_min_.z(), -1.0);
        nh.param("/our_ipc_node/mpc/ux_max", u_max_.x(),  1.0);
        nh.param("/our_ipc_node/mpc/uy_max", u_max_.y(),  1.0);
        nh.param("/our_ipc_node/mpc/uz_max", u_max_.z(),  1.0);
        // v/a 硬约束的缩放余量（见 ALLConstraint 里的说明）。
        // =1.0 时：v 恰等于 v_max 且 a 恰等于 ±a_max（CF 位置环急转弯时就会）会让第一步的
        // 可行集退化成零测度的棱/角（实测只能取 u_0x = -14.0 一个点）→ OSQP 直接报
        // Primal Infeasible。实飞用 1.03 让可行集重新有体积。
        // ⚠ 欧氏范数安全边界：1.03×0.7×√3 = 1.25 < bridge maximum_acceleration 1.30 ✓
        // 默认 1.0 = 原行为（仿真不动）；实飞 param_real.yaml 置 1.03。
        nh.param("/our_ipc_node/mpc/constraint_slack", constraint_slack_, 1.0);
        nh.param("/our_ipc_node/mpc/planning_acceleration_margin",planning_acceleration_margin_,0.0);
        if(!std::isfinite(planning_acceleration_margin_) || planning_acceleration_margin_<0 ||
           (a_max_-a_min_).minCoeff()<=2*planning_acceleration_margin_)
            throw std::invalid_argument("invalid planning acceleration reserve");

        ProblemFormation();
        X_0_=Eigen::VectorXd::Zero(mpc_.M.cols());
        X_r_=Eigen::VectorXd::Zero(mpc_.M.rows());
        planes_.resize(MPC_HORIZON);
    }
    ~MPCPlannerClass() {}

    void GetOptimCmd(Eigen::Vector3d& u, int segment) {
        if (!has_solution_) { u.setZero(); return; }
        if (segment >= MPC_HORIZON) {
            segment = MPC_HORIZON - 1;
        }
        if (segment < 0) {   // 防御：负索引越界读
            segment = 0;
        }
        u.x() = mpc_.u_optimal(segment * 3 + 0, 0);
        u.y() = mpc_.u_optimal(segment * 3 + 1, 0);
        u.z() = mpc_.u_optimal(segment * 3 + 2, 0);
    }
    void SetGoal(Eigen::Vector3d pr, Eigen::Vector3d vr, Eigen::Vector3d ar, int step) {
        if (step >= MPC_HORIZON || step < 0) {
            ROS_WARN("[MPC]: Check goal index! Error index: %d", step);
            return ;
        }
        Eigen::VectorXd x_0(X_0_.rows(), 1);
        x_0.block(0, 0, pr.rows(), 1) = pr;
        x_0.block(pr.rows(), 0, vr.rows(), 1) = vr;
        x_0.block(pr.rows()+vr.rows(), 0, ar.rows(), 1) = ar;
        X_r_.block(x_0.rows()*step, 0, x_0.rows(), 1) = x_0;
    }
    void SetStatus(Eigen::Vector3d p0, Eigen::Vector3d v0, Eigen::Vector3d a0) {
        odom_v_raw_ = v0;   // 未饱和的原始 odom 速度（诊断用：看 StatusSaturation 是否在夹）
        odom_a_raw_ = a0;
        if(saturate_state_)StatusSaturation(v0, a0); // Keep ROS state handling independent of solver accuracy.
        X_0_.block(0, 0, p0.rows(), 1) = p0;
        X_0_.block(p0.rows(), 0, v0.rows(), 1) = v0;
        X_0_.block(p0.rows()+v0.rows(), 0, a0.rows(), 1) = a0;
        // for (int i = 0; i < ctrl_delay_; i++) {
        //     X_0_ = mpc_.Ax * X_0_ + mpc_.Bx * u_last_[i];
        // }
    }
    void StatusSaturation(Eigen::Vector3d& v0, Eigen::Vector3d& a0) {
        for (int i = 0; i < 3; i++) {
            if (v0(i, 0) > v_max_(i, 0)) v0(i, 0) = v_max_(i, 0);
            if (v0(i, 0) < v_min_(i, 0)) v0(i, 0) = v_min_(i, 0);
            if (a0(i, 0) > a_max_(i, 0)) a0(i, 0) = a_max_(i, 0);
            if (a0(i, 0) < a_min_(i, 0)) a0(i, 0) = a_min_(i, 0);
        }
    }
    void UpdateOutputHistory(Eigen::Vector3d u) {
        if (ctrl_delay_ == 0) return ;
        u_last_.erase(u_last_.begin());
        u_last_.push_back(u);
    }

    bool Run(void);
    // Opt-in task recovery APIs. Legacy/P1/v2 callers retain their behavior.
    void SetStateSaturation(bool enabled) { saturate_state_=enabled; }
    void SetTerminalStop(bool enabled,const Eigen::Vector3d& anchor=Eigen::Vector3d::Zero(),double radius=.35) {
        terminal_stop_=enabled; terminal_anchor_=anchor; terminal_radius_=radius;
    }
    void ClearCorridors() {
        mpc_.T.resize(0,0); mpc_.A_sfc_low.resize(0); mpc_.D_T.resize(0);
        for(auto& p:planes_) p.resize(0,4);
    }
    our_ipc::MpcMotionBounds MotionBounds() const {
        return {v_min_*constraint_slack_,v_max_*constraint_slack_,a_min_*constraint_slack_,
                a_max_*constraint_slack_,u_min_,u_max_};
    }
    bool ZeroDragModel() const { return Drag_.isZero(1e-12); }
    our_ipc::MpcPlan CopyPlan(double origin_steady,double source_stamp) const {
        our_ipc::MpcPlan plan;
        if(!has_solution_) return plan;
        plan.initial=X_0_; plan.step=MPC_STEP; plan.origin_steady=origin_steady; plan.source_stamp=source_stamp;
        for(int k=0;k<MPC_HORIZON;++k) plan.jerk.push_back(mpc_.u_optimal.segment<3>(3*k));
        return plan;
    }
    const std::string& LastSolveReason() const { return last_solve_reason_; }
    bool RecoverableFailure() const {
        return last_solve_reason_=="time_limit" || last_solve_reason_=="iteration_limit" ||
               last_solve_reason_=="primal_infeasible" || last_solve_reason_=="inaccurate";
    }
#ifdef OUR_IPC_TASK_RECOVERY_TEST
    void TestFailure(const std::string& reason) { test_failure_=reason; }
#endif
    void SystemModel(Eigen::MatrixXd& A, Eigen::MatrixXd& B, double t);
    void SetFSC(Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, int step);
    bool IsInFSC(Eigen::Vector3d pos, const Eigen::Matrix<double, Eigen::Dynamic, 4>& planes){
        if (planes.rows() == 0) return false;
        for (int i = 0; i < planes.rows(); i++) {
            if (pos.x()*planes(i,0) + pos.y()*planes(i,1) + 
                pos.z()*planes(i,2) + planes(i,3) > 0) {
                // std::cout << "plane:" << i << " " << planes_.block<1, 4>(i, 0) << std::endl;
                return false;
            }
        }
        return true;
    }

    Eigen::VectorXd X_0_, X_r_;

    // 诊断用：最近一次喂给 MPC 的**未饱和** odom 状态（StatusSaturation 之前）
    Eigen::Vector3d odom_v_raw_{0, 0, 0}, odom_a_raw_{0, 0, 0};

    // mpc param
    int MPC_HORIZON;
    double MPC_STEP;
    int ctrl_delay_;
    std::vector<Eigen::Vector3d> u_last_;

private:
    void ProblemFormation(void);
    void MPCModel(const Eigen::MatrixXd& A, const Eigen::MatrixXd& B, 
                  Eigen::MatrixXd& M, Eigen::MatrixXd& C);
    void QuadraticTerm(mpc_osqp_t& mpc, const Eigen::MatrixXd& Q, const Eigen::MatrixXd& R, 
                        const Eigen::MatrixXd& R_con, const Eigen::MatrixXd& F);
    void LinearTerm(mpc_osqp_t& mpc, const Eigen::VectorXd& x_0, const Eigen::VectorXd& x_r);
    void ALLConstraint(mpc_osqp_t& mpc);
    void UpdateBound(mpc_osqp_t& mpc, const Eigen::VectorXd& x_0);

    mpc_osqp_t mpc_;
    ros::Time print_time_;
    int fps_{0};
    Eigen::Vector3d planar_norm_limits_{0,0,0};
    bool strict_solution_{false};
    bool saturate_state_{true};
    bool has_solution_{false};
    double solver_tolerance_{1e-7}, solver_time_limit_{0.0};
    int solver_max_iterations_{10000};
    bool normalize_corridor_{false};
    bool terminal_stop_{false};
    Eigen::Vector3d terminal_anchor_{Eigen::Vector3d::Zero()};
    double terminal_radius_{.35};
    std::string last_solve_reason_{"not_run"};
#ifdef OUR_IPC_TASK_RECOVERY_TEST
    std::string test_failure_;
#endif
    std::vector<Eigen::Matrix<double, Eigen::Dynamic, 4>> planes_;

    // mpc param
    double R_p_, R_v_, R_a_, R_u_, R_u_con_, R_pN_, R_vN_, R_aN_;
    double constraint_slack_{1.0};  // v/a 约束缩放（>1 = 给可行集留体积）；实飞 1.03
    double planning_acceleration_margin_{0};
    Eigen::Matrix3d Drag_;
    Eigen::Vector3d v_min_, v_max_, a_min_, a_max_, u_min_, u_max_;
};

#endif
