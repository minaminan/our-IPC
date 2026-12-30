#include "mpc.h"

bool MPCPlannerClass::Run(void)
{
    last_solve_reason_="internal_error";
    ros::Time time_0 = ros::Time::now();

    // update reference
    LinearTerm(mpc_, X_0_, X_r_);

    // update system status and their constraints
    UpdateBound(mpc_, X_0_);
    
    // update safe flight corridor constraints
    bool add_sfc_flag = true;
    if (mpc_.T.rows() == 0) add_sfc_flag = false;
    if (add_sfc_flag) {
        mpc_.A_sfc.resize(mpc_.T.rows(), mpc_.A_p.cols());
        mpc_.A_sfc_upp.resize(mpc_.D_T.rows(), 1);
        mpc_.A_sfc = mpc_.T * mpc_.A_p;
        mpc_.A_sfc_upp = -mpc_.D_T - mpc_.T * mpc_.B_p;
    }

    // generate all inequality constraints
    if (add_sfc_flag) {
        mpc_.A.resize(mpc_.A_sys.rows() + mpc_.A_sfc.rows(), mpc_.A_sys.cols());
        mpc_.A.block(0, 0, mpc_.A_sys.rows(), mpc_.A_sys.cols()) = mpc_.A_sys;
        mpc_.A.block(mpc_.A_sys.rows(), 0, mpc_.A_sfc.rows(), mpc_.A_sfc.cols()) = mpc_.A_sfc;
        mpc_.Alow.resize(mpc_.A_sys_low.rows() + mpc_.A_sfc_low.rows(), 1);
        mpc_.Alow.block(0, 0, mpc_.A_sys_low.rows(), 1) = mpc_.A_sys_low;
        mpc_.Alow.block(mpc_.A_sys_low.rows(), 0, mpc_.A_sfc_low.rows(), 1) = mpc_.A_sfc_low;
        mpc_.Aupp.resize(mpc_.A_sys_upp.rows() + mpc_.A_sfc_upp.rows(), 1);
        mpc_.Aupp.block(0, 0, mpc_.A_sys_upp.rows(), 1) = mpc_.A_sys_upp;
        mpc_.Aupp.block(mpc_.A_sys_upp.rows(), 0, mpc_.A_sfc_upp.rows(), 1) = mpc_.A_sfc_upp;
    } else {
        mpc_.A.resize(mpc_.A_sys.rows(), mpc_.A_sys.cols());
        mpc_.A.block(0, 0, mpc_.A_sys.rows(), mpc_.A_sys.cols()) = mpc_.A_sys;
        mpc_.Alow.resize(mpc_.A_sys_low.rows(), 1);
        mpc_.Alow.block(0, 0, mpc_.A_sys_low.rows(), 1) = mpc_.A_sys_low;
        mpc_.Aupp.resize(mpc_.A_sys_upp.rows(), 1);
        mpc_.Aupp.block(0, 0, mpc_.A_sys_upp.rows(), 1) = mpc_.A_sys_upp;
    }

    if(terminal_stop_) {
        const int row=mpc_.A.rows();
        mpc_.A.conservativeResize(row+9,mpc_.A.cols());
        mpc_.Alow.conservativeResize(row+9); mpc_.Aupp.conservativeResize(row+9);
        mpc_.A.block(row,0,3,mpc_.A.cols())=mpc_.A_v.bottomRows(3);
        mpc_.A.block(row+3,0,3,mpc_.A.cols())=mpc_.A_a.bottomRows(3);
        mpc_.Alow.segment<3>(row)=-mpc_.B_v.tail<3>();
        mpc_.Aupp.segment<3>(row)=mpc_.Alow.segment<3>(row);
        mpc_.Alow.segment<3>(row+3)=-mpc_.B_a.tail<3>();
        mpc_.Aupp.segment<3>(row+3)=mpc_.Alow.segment<3>(row+3);
        mpc_.A.block(row+6,0,3,mpc_.A.cols())=mpc_.A_p.bottomRows(3);
        mpc_.Alow.segment<3>(row+6)=terminal_anchor_-Eigen::Vector3d::Constant(terminal_radius_)-mpc_.B_p.tail<3>();
        mpc_.Aupp.segment<3>(row+6)=terminal_anchor_+Eigen::Vector3d::Constant(terminal_radius_)-mpc_.B_p.tail<3>();
    }
    const bool planar=planar_norm_limits_.minCoeff()>0;
    Eigen::VectorXd gradient=mpc_.f;
    if(planar){
        // Fixed-height planning has exactly zero vertical jerk. Eliminate it
        // rather than asking OSQP to satisfy many nearly-zero Z inequalities.
        // The full p/v/a dynamics and post-solve checks remain unchanged.
        const int count=2*MPC_HORIZON;Eigen::MatrixXd h(count,count),a(mpc_.A.rows(),count);
        gradient.resize(count);
        for(int i=0;i<count;++i){const int column=3*(i/2)+i%2;gradient[i]=mpc_.f[column];a.col(i)=mpc_.A.col(column);
            for(int j=0;j<count;++j)h(i,j)=mpc_.H(column,3*(j/2)+j%2);}
        mpc_.H_sparse=h.sparseView();mpc_.A_sparse=a.sparseView();
    }else{mpc_.H_sparse=mpc_.H.sparseView();mpc_.A_sparse=mpc_.A.sparseView();}

    // data reset
    mpc_.T.resize(0, 0);
    mpc_.A_sfc.resize(0, 0);
    mpc_.A_sfc_low.resize(0, 1);
    mpc_.A_sfc_upp.resize(0, 1);
    mpc_.D_T.resize(0, 1);

    // Reject invalid inputs before passing them to OSQP. A failed solve must
    // leave the last verified command sequence intact.
    if(!X_0_.allFinite() || !X_r_.allFinite() || !mpc_.H.allFinite() ||
       !mpc_.f.allFinite() || !mpc_.A.allFinite() || !mpc_.Alow.allFinite() ||
       !mpc_.Aupp.allFinite()) { last_solve_reason_="invalid_input"; return false; }
#ifdef OUR_IPC_TASK_RECOVERY_TEST
    if(!test_failure_.empty()) { last_solve_reason_=test_failure_; test_failure_.clear(); return false; }
#endif

    // use osqp-eigen to solve MPC problem
    OsqpEigen::Solver solver;
    // solver.settings()->setTimeLimit(0.008);
    solver.settings()->setVerbosity(0); // osqp stop print
    solver.settings()->setWarmStart(true);
    if (strict_solution_) {
        solver.settings()->setAbsoluteTolerance(planar_norm_limits_.minCoeff()>0?1e-6:solver_tolerance_);
        solver.settings()->setRelativeTolerance(planar_norm_limits_.minCoeff()>0?1e-6:solver_tolerance_);
        solver.settings()->setMaxIteration(solver_max_iterations_);
        solver.settings()->setAdaptiveRhoInterval(25);
        solver.settings()->setPolish(true);
        if(solver_time_limit_>0)solver.settings()->setTimeLimit(solver_time_limit_);
    }
    // solver.setWarmStart()
    solver.data()->setNumberOfConstraints(mpc_.A_sparse.rows());
    solver.data()->setNumberOfVariables(gradient.rows());
    solver.data()->setHessianMatrix(mpc_.H_sparse);
    solver.data()->setGradient(gradient);
    solver.data()->setLinearConstraintsMatrix(mpc_.A_sparse);
    solver.data()->setLowerBound(mpc_.Alow);
    solver.data()->setUpperBound(mpc_.Aupp);

    bool init_flag = solver.initSolver();
    bool solve_flag = true;
    if (init_flag) {
        if(strict_solution_ && has_solution_) {
            Eigen::VectorXd warm=mpc_.u_optimal;
            if(MPC_HORIZON>1) warm.head(warm.size()-3)=mpc_.u_optimal.tail(warm.size()-3);
            warm.tail<3>().setZero();
            if(planar){Eigen::VectorXd reduced(2*MPC_HORIZON);for(int i=0;i<reduced.size();++i)reduced[i]=warm[3*(i/2)+i%2];solver.setPrimalVariable(reduced);}
            else solver.setPrimalVariable(warm);
        }
        solve_flag = solver.solveProblem()==OsqpEigen::ErrorExitFlag::NoError;
    } else {
        ROS_ERROR("[MPC]: Can't set mpc problem!");
        solve_flag = false;
    }
    fps_++;
    const auto status=init_flag?solver.getStatus():OsqpEigen::Status::Unsolved;
    if(status==OsqpEigen::Status::TimeLimitReached) last_solve_reason_="time_limit";
    else if(status==OsqpEigen::Status::MaxIterReached) last_solve_reason_="iteration_limit";
    else if(status==OsqpEigen::Status::PrimalInfeasible || status==OsqpEigen::Status::PrimalInfeasibleInaccurate)
        last_solve_reason_="primal_infeasible";
    else if(status==OsqpEigen::Status::SolvedInaccurate) last_solve_reason_="inaccurate";
    else if(status==OsqpEigen::Status::Solved) last_solve_reason_="invalid_solution";
    if (solve_flag == true && init_flag == true) {
        Eigen::VectorXd solution=solver.getSolution();
        if((status!=OsqpEigen::Status::Solved && status!=OsqpEigen::Status::SolvedInaccurate) ||
           solution.size()!=gradient.size() || !solution.allFinite()) return false;
        if(planar){Eigen::VectorXd full=Eigen::VectorXd::Zero(3*MPC_HORIZON);
            for(int i=0;i<solution.size();++i)full[3*(i/2)+i%2]=solution[i];solution=full;}
        if(strict_solution_ && status!=OsqpEigen::Status::Solved) return false;
        const Eigen::VectorXd value=mpc_.A*solution;
        const double tolerance=strict_solution_?1e-5:1e-3;
        if(!value.allFinite() || (mpc_.Alow-value).maxCoeff()>tolerance ||
           (value-mpc_.Aupp).maxCoeff()>tolerance) return false;
        mpc_.u_optimal = solution;
        has_solution_=true;
        last_solve_reason_="solved";
        static double vel_max = 0.0;
        if (vel_max < X_0_.block(3,0,3,1).norm()) vel_max = X_0_.block(3,0,3,1).norm();
        if (!strict_solution_ && (ros::Time::now()-print_time_).toSec() > 2.0) {
            print_time_ = ros::Time::now();
            std::cout << "mpc fps: " << fps_/2 << ", this time is: " << (ros::Time::now()-time_0).toSec()*1000 << " ms. " 
                "Velocity now is: " << vel_max << "m/s. " << std::endl;
            fps_ = 0;
        }
        return true;
    } else {
        bool flag = IsInFSC(X_0_.block(0,0,3,1), planes_[0]);
        // 诊断（1 Hz 限流，避免 100 Hz 刷屏）：X_0_ 是 StatusSaturation **之后**的状态，
        // 所以 v/a 一定在限幅内 —— 无解只可能来自「走廊(位置)约束 vs v/a 可达范围」冲突。
        // 下面每步打印 "步号:平面数/参考点是否在该步走廊内(1=在)"：出现 rows=0（该步没有
        // 走廊 = 无约束）或 ref_in=0（参考点跑到自己走廊外）就是问题所在的位置。
        std::string sfc_info;
        for (int k = 0; k < MPC_HORIZON; k++) {
            if (planes_[k].rows() == 0) { sfc_info += " -"; continue; }
            double max_val = -1e30;
            for (int i = 0; i < planes_[k].rows(); i++) {
                double val = X_r_(9*k+0, 0)*planes_[k](i,0) + X_r_(9*k+1, 0)*planes_[k](i,1) +
                             X_r_(9*k+2, 0)*planes_[k](i,2) + planes_[k](i,3);
                if (val > max_val) max_val = val;
            }
            sfc_info += " " + std::to_string(k) + ":" + std::to_string((int)planes_[k].rows()) +
                        "/" + std::to_string((max_val <= 0.0) ? 1 : 0);
        }
        // 弹道一步（t+MPC_STEP）预测位置：位置约束几乎没有控制余量
        // （p1 = p0 + dt*v0 + 0.5dt²a0 + dt³/6*u0，dt=0.1 时 |u0|≤7.3 只给 ~1 mm 权限），
        // 若连 p1 都在 corridor 0 之外 → 必然无解（不是调参能救的，要看近段走廊种子点）。
        const Eigen::Vector3d p0 = X_0_.block(0,0,3,1);
        const Eigen::Vector3d p1_ball = p0 + MPC_STEP * X_0_.block(3,0,3,1)
                                           + 0.5 * MPC_STEP * MPC_STEP * X_0_.block(6,0,3,1);
        double viol0 = -1e30;
        for (int i = 0; i < planes_[0].rows(); i++) {
            double val = planes_[0](i,0)*p1_ball.x() + planes_[0](i,1)*p1_ball.y()
                       + planes_[0](i,2)*p1_ball.z() + planes_[0](i,3);
            if (val > viol0) viol0 = val;
        }
        ROS_ERROR_THROTTLE(1.0, "[MPC] infeasible: p(%.2f %.2f %.2f) v(%.2f %.2f %.2f) a(%.2f %.2f %.2f) "
                                "odom_v(%.2f %.2f %.2f) pos_in_sfc0=%d | p1_ball(%.2f %.2f %.2f) viol0=%+.4f "
                                "| sfc k:rows/ref_in:%s",
                           X_0_(0,0), X_0_(1,0), X_0_(2,0), X_0_(3,0), X_0_(4,0), X_0_(5,0),
                           X_0_(6,0), X_0_(7,0), X_0_(8,0),
                           odom_v_raw_.x(), odom_v_raw_.y(), odom_v_raw_.z(),
                           (int)flag, p1_ball.x(), p1_ball.y(), p1_ball.z(), viol0, sfc_info.c_str());
        if (init_flag) {
            OsqpEigen::Status status = solver.getStatus();
            // ★ 全部改 ROS_ERROR_THROTTLE(1.0)。原来这里是不限流的 ROS_ERROR，
            //   而无解时 planner 每拍都调 Run() → 100 Hz × （本行 + OsqpEigen 库自己那行）
            //   = ~200 行/s 持续几十秒，实测把 100 Hz 线程拖到 pos_cmd 断流 1.35 s。
            if (status == OsqpEigen::Status::DualInfeasibleInaccurate) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: Dual Infeasible Inaccurate");
            }
            if (status == OsqpEigen::Status::PrimalInfeasibleInaccurate) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: Primal Infeasible Inaccurate");
            }
            if (status == OsqpEigen::Status::SolvedInaccurate) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: Solved Inaccurate");
            }
            if (status == OsqpEigen::Status::Sigint) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: Sigint");
            }
            if (status == OsqpEigen::Status::MaxIterReached) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: Max Iter Reached");
            }
            if (status == OsqpEigen::Status::PrimalInfeasible) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: Primal Infeasible");
            }
            if (status == OsqpEigen::Status::DualInfeasible) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: Dual Infeasible");
            }
            if (status == OsqpEigen::Status::NonCvx) {
                ROS_ERROR_THROTTLE(1.0, "[MPC]: Error status: NonCvx");
            }
        }
        return false;
    }
}

void MPCPlannerClass::SetFSC(Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, int step)
{
    if (step >= MPC_HORIZON || step < 0) {
        ROS_WARN("[MPC]: Check sfc index! Error index: %d", step);
        return;
    }
    Eigen::Matrix<double,Eigen::Dynamic,4> conditioned=planes;
    if(normalize_corridor_)for(int i=0;i<conditioned.rows();++i) {
        const double norm=conditioned.row(i).head<3>().norm();
        if(!std::isfinite(norm) || norm<1e-10) {
            // Invalid halfspaces must invalidate the solve, not disappear.
            conditioned.row(i).setConstant(std::numeric_limits<double>::quiet_NaN());
        } else conditioned.row(i)/=norm;
    }
    planes_[step] = conditioned;
    mpc_.T.conservativeResize(mpc_.T.rows() + planes.rows(), mpc_.A_p.rows());
    mpc_.A_sfc_low.conservativeResize(mpc_.A_sfc_low.rows() + planes.rows(), 1);
    mpc_.D_T.conservativeResize(mpc_.D_T.rows() + planes.rows(), 1);
    for (int i = 0; i < planes.rows(); i++) {
        mpc_.T.row(mpc_.T.rows()-1 - i).setZero();
        mpc_.T.block(mpc_.T.rows()-1 - i, step*3, 1, 3) = conditioned.row(i).head<3>();
        mpc_.A_sfc_low(mpc_.A_sfc_low.rows()-1 - i, 0) = -OSQP_INFTY;
        mpc_.D_T(mpc_.D_T.rows()-1 - i, 0) = conditioned(i, 3);
    }
}

void MPCPlannerClass::ProblemFormation(void)
{
    /* system status: {p1, v1, a1, p2, v2, a2, ... , pN, vN, aN} 
       input: {u0, u1, u2, ... , u(N-1)}
    */

    // system model
    SystemModel(mpc_.Ax, mpc_.Bx, MPC_STEP);
    MPCModel(mpc_.Ax, mpc_.Bx, mpc_.M, mpc_.C);

    // cost function (Quadratic term and Linear term)
    Eigen::MatrixXd Q = Eigen::MatrixXd(9, 9).setZero();
    Q.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity() * R_p_;
    Q.block(3, 3, 3, 3) = Eigen::Matrix3d::Identity() * R_v_;
    Q.block(6, 6, 3, 3) = Eigen::Matrix3d::Identity() * R_a_;
    Eigen::MatrixXd R = Eigen::MatrixXd(3, 3).setIdentity() * R_u_;
    Eigen::MatrixXd R_con = Eigen::MatrixXd(3, 3).setIdentity() * R_u_con_;
    Eigen::MatrixXd F = Eigen::MatrixXd(9, 9).setZero();
    F.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity() * R_pN_;
    F.block(3, 3, 3, 3) = Eigen::Matrix3d::Identity() * R_vN_;
    F.block(6, 6, 3, 3) = Eigen::Matrix3d::Identity() * R_aN_;
    QuadraticTerm(mpc_, Q, R, R_con, F);
    LinearTerm(mpc_, Eigen::VectorXd(9, 1).setZero(), Eigen::VectorXd(9*MPC_HORIZON, 1).setZero());

    // system status and input constrains
    ALLConstraint(mpc_);

    // Inequality constrains (none)

    mpc_.u_optimal=Eigen::VectorXd::Zero(mpc_.f.rows());

    ROS_INFO("\033[1;32mMPC problem formation done!\033[0m");
}

void MPCPlannerClass::SystemModel(Eigen::MatrixXd& A, Eigen::MatrixXd& B, double t)
{
    A.resize(9, 9);
    A.setZero();
    A.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity();
    A.block(0, 3, 3, 3) = Eigen::Matrix3d::Identity() * t;
    A.block(0, 6, 3, 3) = Eigen::Matrix3d::Identity() * t * t * 0.5;
    A.block(3, 3, 3, 3) = Eigen::Matrix3d::Identity() * (Eigen::Matrix3d::Identity() - Drag_ * t);
    A.block(3, 6, 3, 3) = Eigen::Matrix3d::Identity() * t;
    A.block(6, 6, 3, 3) = Eigen::Matrix3d::Identity();

    B.resize(9, 3);
    B.setZero();
    B.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity() * 1.0/6.0 * std::pow(t, 3);
    B.block(3, 0, 3, 3) = Eigen::Matrix3d::Identity() * 1.0/2.0 * std::pow(t, 2);
    B.block(6, 0, 3, 3) = Eigen::Matrix3d::Identity() * t;
}

void MPCPlannerClass::MPCModel(const Eigen::MatrixXd& A, const Eigen::MatrixXd& B, 
                               Eigen::MatrixXd& M, Eigen::MatrixXd& C)
{
    M.resize(MPC_HORIZON * A.rows(), A.cols());
    M.setZero();
    C.resize(MPC_HORIZON * B.rows(), MPC_HORIZON * B.cols());
    C.setZero();

    Eigen::MatrixXd temp = Eigen::MatrixXd(A.rows(), A.cols()).setIdentity();
    for (int i = 0; i < MPC_HORIZON; i++) {
        if (i == 0) {
            C.block(0, 0, B.rows(), B.cols()) = B;
        } else {
            Eigen::MatrixXd temp_c = Eigen::MatrixXd(B.rows(), C.cols());
            temp_c << temp * B, C.block((i-1) * B.rows(), 0, B.rows(), B.cols() * (MPC_HORIZON-1));
            C.block(B.rows() * i, 0, B.rows(), C.cols()) = temp_c;
        }

        temp = temp * A;
        M.block(A.rows() * i, 0, A.rows(), A.cols()) = temp;
    }
}

void MPCPlannerClass::QuadraticTerm(mpc_osqp_t& mpc, const Eigen::MatrixXd& Q, const Eigen::MatrixXd& R, 
                                    const Eigen::MatrixXd& R_con, const Eigen::MatrixXd& F)
{
    mpc.Q_bar.resize(Q.rows() * MPC_HORIZON, Q.cols() * MPC_HORIZON);
    mpc.Q_bar.setZero();
    mpc.R_bar.resize(R.rows() * MPC_HORIZON, R.cols() * MPC_HORIZON);
    mpc.R_bar.setZero();
    mpc.R_con_bar.resize(R_con.rows() * MPC_HORIZON, R_con.cols() * MPC_HORIZON);
    mpc.R_con_bar.setZero();
    for (int i = 0; i < MPC_HORIZON; i++) {
        mpc.Q_bar.block(i * Q.rows(), i * Q.cols(), Q.rows(), Q.cols()) = Q;
        mpc.R_bar.block(i * R.rows(), i * R.cols(), R.rows(), R.cols()) = R;
        if (i == 0) mpc.R_con_bar.block(0, 0, R_con.rows(), R_con.cols()) = R_con;
        else if (i == MPC_HORIZON - 1) {
            mpc.R_con_bar.block(i * R_con.rows(), i * R_con.cols(), R_con.rows(), R_con.cols()) = R_con;
            mpc.R_con_bar.block(i * R_con.rows(), (i-1) * R_con.cols(), R_con.rows(), R_con.cols()) = -2 * R_con;
        } else {
            mpc.R_con_bar.block(i * R_con.rows(), i * R_con.cols(), R_con.rows(), R_con.cols()) = 2 * R_con;
            mpc.R_con_bar.block(i * R_con.rows(), (i-1) * R_con.cols(), R_con.rows(), R_con.cols()) = -2 * R_con;
        }
    }
    mpc.Q_bar.block((MPC_HORIZON-1) * Q.rows(), (MPC_HORIZON-1) * Q.cols(), F.rows(), F.cols()) = F;

    mpc.H.resize(mpc.C.rows(), mpc.C.cols());
    mpc.H = mpc.C.transpose() * mpc.Q_bar * mpc.C + mpc.R_bar + mpc.R_con_bar;
    // Historical difference cost stores doubled off-diagonal terms below the
    // diagonal. OSQP consumes the upper triangle: restore its symmetric
    // quadratic form for the new typed/offline path only.
    if(strict_solution_) mpc.H=(.5*(mpc.H+mpc.H.transpose())).eval();
}

void MPCPlannerClass::LinearTerm(mpc_osqp_t& mpc, const Eigen::VectorXd& x_0, const Eigen::VectorXd& x_r)
{
    if (x_r.rows() != mpc.M.rows()) {
        ROS_ERROR("[MPC]: MPC linear term set goal error!");
        return;
    }
    mpc.f.resize(mpc.C.rows(), 1);
    mpc.f = ((x_0.transpose()*mpc.M.transpose() - x_r.transpose()) * mpc.Q_bar * mpc.C).transpose();
}

void MPCPlannerClass::ALLConstraint(mpc_osqp_t& mpc)
{
    const int extra=(planar_norm_limits_.minCoeff()>0)?8*MPC_HORIZON:0;
    mpc.A_sys.resize(3 * MPC_HORIZON * 3+extra, 3 * MPC_HORIZON);
    mpc.A_sys_low.resize(3 * MPC_HORIZON * 3+extra, 1);
    mpc.A_sys_upp.resize(3 * MPC_HORIZON * 3+extra, 1);

    /* --system constraint: input, acceleration, velocity limit-- */
    mpc.u_low.resize(3 * MPC_HORIZON, 1);
    mpc.u_upp.resize(3 * MPC_HORIZON, 1);
    mpc.a_low.resize(3 * MPC_HORIZON, 1);
    mpc.a_upp.resize(3 * MPC_HORIZON, 1);
    mpc.v_low.resize(3 * MPC_HORIZON, 1);
    mpc.v_upp.resize(3 * MPC_HORIZON, 1);
    for (int i = 0; i < MPC_HORIZON; i++) {
        mpc.u_low.block(i * u_min_.rows(), 0, u_min_.rows(), 1) = u_min_;
        mpc.u_upp.block(i * u_max_.rows(), 0, u_max_.rows(), 1) = u_max_;
        // v/a 是逐轴硬约束，而状态会被 StatusSaturation 夹到限幅上：当 "v 正好=v_max 且
        // a 正好=±a_max"（CF 位置环急转弯时常见）时，第一步的可行集退化成一个点/一条棱，
        // OSQP 会直接报 Primal Infeasible。给边界乘 constraint_slack（默认 1.0=原行为；实飞 1.03）让其重新有体积。
        mpc.a_low.block(i * a_min_.rows(), 0, a_min_.rows(), 1) = a_min_ * constraint_slack_+Eigen::Vector3d::Constant(planning_acceleration_margin_);
        mpc.a_upp.block(i * a_max_.rows(), 0, a_max_.rows(), 1) = a_max_ * constraint_slack_-Eigen::Vector3d::Constant(planning_acceleration_margin_);
        mpc.v_low.block(i * v_min_.rows(), 0, v_min_.rows(), 1) = v_min_ * constraint_slack_;
        mpc.v_upp.block(i * v_max_.rows(), 0, v_max_.rows(), 1) = v_max_ * constraint_slack_;
    }
    
    // Leave a small numerical interior for reusing active XY derivatives
    // as the next nominal initial state. This is tighter than the public
    // execution bounds; it does not enlarge the accepted motion envelope.
    if(planar_norm_limits_.minCoeff()>0)for(int k=0;k<MPC_HORIZON;++k)for(int axis=0;axis<2;++axis) {
        const int i=3*k+axis;
        mpc.u_low[i]+=1e-5;mpc.u_upp[i]-=1e-5;
        mpc.a_low[i]+=1e-5;mpc.a_upp[i]-=1e-5;
    }

    // input constraint
    Eigen::MatrixXd A_u;
    A_u.resize(3 * MPC_HORIZON, 3 * MPC_HORIZON);
    A_u.setIdentity();

    // calculate A_p, A_v, A_a: system state position p, v, a transform to input u
    mpc.A_p.resize(3 * MPC_HORIZON, mpc.C.cols());
    mpc.A_v.resize(3 * MPC_HORIZON, mpc.C.cols());
    mpc.A_a.resize(3 * MPC_HORIZON, mpc.C.cols());
    mpc.M_p.resize(3 * MPC_HORIZON, mpc.M.cols());
    mpc.M_v.resize(3 * MPC_HORIZON, mpc.M.cols());
    mpc.M_a.resize(3 * MPC_HORIZON, mpc.M.cols());
    mpc.B_a.resize(mpc.M_p.rows(), 1);
    mpc.B_v.resize(mpc.M_v.rows(), 1);
    mpc.B_p.resize(mpc.M_a.rows(), 1);

    for (int i = 0; i < MPC_HORIZON; i++) {
        mpc.A_p.block(3 * i, 0, 3, mpc.A_p.cols()) = mpc.C.block(9 * i + 0, 0, 3, mpc.C.cols());
        mpc.A_v.block(3 * i, 0, 3, mpc.A_v.cols()) = mpc.C.block(9 * i + 3, 0, 3, mpc.C.cols());
        mpc.A_a.block(3 * i, 0, 3, mpc.A_a.cols()) = mpc.C.block(9 * i + 6, 0, 3, mpc.C.cols());
        mpc.M_p.block(3 * i, 0, 3, mpc.M_p.cols()) = mpc.M.block(9 * i + 0, 0, 3, mpc.M.cols());
        mpc.M_v.block(3 * i, 0, 3, mpc.M_v.cols()) = mpc.M.block(9 * i + 3, 0, 3, mpc.M.cols());
        mpc.M_a.block(3 * i, 0, 3, mpc.M_a.cols()) = mpc.M.block(9 * i + 6, 0, 3, mpc.M.cols());
    }

    mpc.A_sys.block(0, 0, A_u.rows(), A_u.cols()) = A_u;
    mpc.A_sys.block(A_u.rows(), 0, mpc.A_a.rows(), mpc.A_a.cols()) = mpc.A_a;
    mpc.A_sys.block(A_u.rows() + mpc.A_a.rows(), 0, mpc.A_v.rows(), mpc.A_v.cols()) = mpc.A_v;

    // std::cout << "mpc.A_a: " << std::endl << mpc.A_a << std::endl;
    // std::cout << "mpc.A_v: " << std::endl << mpc.A_v << std::endl;
    // std::cout << "mpc.A_p: " << std::endl << mpc.A_p << std::endl;

    Eigen::VectorXd x_0;
    x_0.resize(9, 1);
    x_0.setZero();
    UpdateBound(mpc, x_0);
    // x_0 << 1.0,0.5,0, 2,1,0.5, 0.1,0,0;
    // UpdateBound(mpc, x_0);
}

void MPCPlannerClass::UpdateBound(mpc_osqp_t& mpc, const Eigen::VectorXd& x_0)
{
    if (x_0.rows() != mpc.M_p.cols() || x_0.rows() != mpc.M_v.cols() || x_0.rows() != mpc.M_a.cols()) {
        ROS_ERROR("[MPC]: Update bound error!");
        return;
    }
    mpc.B_p = mpc.M_p * x_0;
    mpc.B_v = mpc.M_v * x_0;
    mpc.B_a = mpc.M_a * x_0;

    mpc.A_sys_low.block(0, 0, mpc.u_low.rows(), 1) = mpc.u_low;
    mpc.A_sys_upp.block(0, 0, mpc.u_upp.rows(), 1) = mpc.u_upp;
    mpc.A_sys_low.block(mpc.u_low.rows(), 0, mpc.a_low.rows(), 1) = mpc.a_low - mpc.B_a;
    mpc.A_sys_upp.block(mpc.u_upp.rows(), 0, mpc.a_upp.rows(), 1) = mpc.a_upp - mpc.B_a;
    mpc.A_sys_low.block(mpc.u_low.rows() + mpc.a_low.rows(), 0, mpc.v_low.rows(), 1) = mpc.v_low - mpc.B_v;
    mpc.A_sys_upp.block(mpc.u_upp.rows() + mpc.a_upp.rows(), 0, mpc.v_upp.rows(), 1) = mpc.v_upp - mpc.B_v;

    if(planar_norm_limits_.minCoeff()>0) {
        // Sixteen-sided inscribed XY velocity polygon. Acceleration/jerk
        // use the inscribed 2-D component boxes configured by the adapter.
        const double cap=planar_norm_limits_[0]*std::cos(M_PI/16.)-
                         planar_norm_limits_[2]*MPC_STEP*MPC_STEP/8.-1e-6;
        int row=9*MPC_HORIZON;
        for(int k=0;k<MPC_HORIZON;++k)for(int d=0;d<8;++d,++row) {
            Eigen::RowVector3d n(std::cos(d*M_PI/8.),std::sin(d*M_PI/8.),0.);
            mpc.A_sys.row(row)=n*mpc.A_v.middleRows(3*k,3);
            const double offset=n.dot(mpc.B_v.segment<3>(3*k));
            mpc.A_sys_low[row]=-cap-offset;
            mpc.A_sys_upp[row]= cap-offset;
        }
    }

    // std::cout << "mpc.B_a: " << mpc.B_a.transpose() << std::endl;
    // std::cout << "mpc.B_v: " << mpc.B_v.transpose() << std::endl;
    // std::cout << "mpc.B_p: " << mpc.B_p.transpose() << std::endl;
}

