#include "planner.h"
#include "../include/polytope/emvp.hpp"

#include <algorithm>
#include <boost/property_tree/json_parser.hpp>

#define BACKWARD_HAS_DW 1
#include "backward.hpp"
namespace backward{
    backward::SignalHandling sh;
}

void PlannerClass::TaskFault(const std::string& reason, bool request_land)
{
    std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
    const bool already = task_safety_.latched();
    task_safety_.fault(reason, TaskSteadyNow(), request_land);
    if (!already && task_safety_.latched()) {
        task_last_report_ = 0;
        ROS_ERROR("[task CTBR] output latched OFF: %s", reason.c_str());
    }
}

bool PlannerClass::TaskMayPublish()
{
    if (!task_safety_enabled_) return true;
    std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
    return task_safety_.check(ros::Time::now().toSec(), TaskSteadyNow());
}

void PlannerClass::BridgeStatusCallback(const std_msgs::StringConstPtr& msg)
{
    std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
    try {
        boost::property_tree::ptree status;
        std::istringstream input(msg->data);
        boost::property_tree::read_json(input, status);
        if (status.get<std::string>("mode") != "bodyrate") {
            TaskFault("bridge mode is not bodyrate"); return;
        }
        task_safety_.bridgeState(status.get<std::string>("state"), TaskSteadyNow());
    } catch (const std::exception&) {
        TaskFault("invalid bridge status"); return;
    }
    task_safety_.bridgeHeartbeat(TaskSteadyNow());
}

void PlannerClass::TaskWatchdogCallback(const ros::WallTimerEvent&)
{
    // Dedicated callback queue: a blocked QP/main spinner must not block this
    // gate. Publication and fault latch share one lock, so a late solver
    // completion cannot publish either pos_cmd or CTBR after the latch.
    std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
    const double steady = TaskSteadyNow();
    task_safety_.check(ros::Time::now().toSec(), steady);
    if (!task_safety_.latched() || steady - task_last_report_ < 0.2) return;
    task_last_report_ = steady;
    if (task_safety_.requestLand()) {
        std_msgs::String request;
        request.data = "task MPC CTBR: " + task_safety_.reason();
        bodyrate_safety_pub_.publish(request);
    }
    std_msgs::String status;
    std::ostringstream text;
    text << std::fixed << std::setprecision(6)
         << "latched=1 fault_steady_s=" << task_safety_.faultTime()
         << " report_ros_s=" << ros::Time::now().toSec()
         << " request_land=" << task_safety_.requestLand()
         << " reason=" << task_safety_.reason();
    status.data = text.str();
    task_status_pub_.publish(status);
}

void PlannerClass::M3Fault(const std::string& reason) {
    m3_gate_=4;
    if(task_safety_enabled_) TaskFault("budget/window: "+reason);
    else m3_latched_=true;
    if(sfc_cache_)sfc_cache_->invalidate(sfc_cache::R_CTRL_ABNORMAL);
    revision_history_.clear();
    std_msgs::String msg;msg.data=reason;m3_fault_pub_.publish(msg);
    ROS_ERROR("[M3 simulation] output latched off before publication: %s",reason.c_str());
}

bool PlannerClass::M3CheckSolvedPlan() {
        const auto plan=mpc_->CopyPlan(0.,mpc_state_stamp_.toSec());
        auto state=plan.initial;m3_qp_min_=std::numeric_limits<double>::infinity();
        for(int k=0;k<mpc_->MPC_HORIZON;++k) {
            state=our_ipc::integrateJerk(state,plan.jerk[k],plan.step);
            m3_qp_min_=std::min(m3_qp_min_,our_ipc::referenceMargin(revision_corridors_[k],state.head<3>()));
            if(cycle_id_%100==0 || m3_repair_ || revision_cache_invalidated_) {
                if(!m3_constraints_.is_open()) {
                    m3_constraints_.open(log_dir_+"/constraints.csv");
                    m3_constraints_<<"cycle,k,j,radius,nx,ny,nz,d_raw,d_effective,ref_x,ref_y,ref_z,pred_x,pred_y,pred_z\n";
                }
                for(int j=0;j<m3_raw_[k].rows();++j) {
                    m3_constraints_<<std::setprecision(17)<<cycle_id_<<','<<k<<','<<j<<','<<r_tube_;
                    for(int z=0;z<4;++z)m3_constraints_<<','<<m3_raw_[k](j,z);
                    m3_constraints_<<','<<revision_corridors_[k](j,3);
                    for(int z=0;z<3;++z)m3_constraints_<<','<<mpc_->X_r_[9*k+z];
                    for(int z=0;z<3;++z)m3_constraints_<<','<<state[z];
                    m3_constraints_<<'\n';
                }
                m3_constraints_.flush();
            }
        }
        if(!std::isfinite(m3_qp_min_) || m3_qp_min_<-1e-5) {
            M3Fault("qp_predicted_corridor_violation");return false;
        }
    return true;
}

bool PlannerClass::M3Assemble() {
    if(m3_latched_ || (task_safety_enabled_ && !TaskMayPublish()))return false;
    // Keep the full required radius; repair the reference, never clip a
    // required uncertainty reserve to make a narrow corridor look feasible.
    Eigen::Vector3d previous=odom_p_;
    for(int k=0;k<mpc_->MPC_HORIZON;++k) {
        Eigen::Vector3d ref=mpc_->X_r_.segment<3>(9*k);
        if(our_ipc::referenceMargin(revision_corridors_[k],ref)<m3_epsilon_) {
            if(our_ipc::referenceMargin(revision_corridors_[k],previous)<m3_epsilon_) {
                M3Fault("required_radius_has_no_reference_window");return false;
            }
            ref=previous;
            mpc_->SetGoal(ref,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),k);
            ++m3_repair_;
        }
        previous=ref;
    }
    std::vector<Eigen::Vector3d> refs;
    for(int k=0;k<mpc_->MPC_HORIZON;++k)refs.push_back(mpc_->X_r_.segment<3>(9*k));
    const auto checked=our_ipc::checkTubeWindow(m3_raw_,revision_corridors_,refs,r_tube_,m3_epsilon_);
    m3_radius_error_=checked.radius_error;m3_raw_margin_=checked.raw_margin;
    m3_effective_margin_=checked.effective_margin;
    if(!checked.valid || !checked.covered || std::abs(sfc_cache_->shrink()-r_tube_)>1e-10) {
        M3Fault("corridor_radius_or_window_mismatch");return false;
    }
    m3_gate_=m3_repair_?2:1;
    if(task_safety_enabled_) task_corridors_.resize(mpc_->MPC_HORIZON);
    for(int k=0;k<mpc_->MPC_HORIZON;++k) {
        our_ipc::Corridor effective=revision_corridors_[k];
        if(task_recovery_enabled_) {
            const int rows=effective.rows();
            effective.conservativeResize(rows+task_fence_.rows(),4);
            effective.bottomRows(task_fence_.rows())=task_fence_;
        }
        if(task_safety_enabled_) task_corridors_[k]=effective;
        mpc_->SetFSC(effective,k);
    }
    return true;
}

void PlannerClass::SetPlanningCorridor(Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, int step, bool already_shrunk)
{
    our_ipc::Corridor effective=planes;
    if(m3_enabled_) {
        if(step<0 || step>=mpc_->MPC_HORIZON) {M3Fault("invalid_corridor_step");return;}
        const auto raw=already_shrunk?our_ipc::undoTubeShrink(planes,r_tube_):planes;
        m3_raw_[step]=raw;
        revision_corridors_[step]=sfc_cache::shrinkPlanes(raw,r_tube_);
        return;
    }
    if(revision_budget_) {
        if(!already_shrunk) effective=sfc_cache::shrinkPlanes(planes,r_tube_);
        if(step>=0 && step<mpc_->MPC_HORIZON) {
            if(revision_corridors_.size()!=static_cast<size_t>(mpc_->MPC_HORIZON)) revision_corridors_.resize(mpc_->MPC_HORIZON);
            revision_corridors_[step]=effective;
        }
    }
    if(task_recovery_enabled_) {
        effective.conservativeResize(planes.rows()+task_fence_.rows(),4);
        effective.bottomRows(task_fence_.rows())=task_fence_;
    }
    if (task_safety_enabled_) {
        if (planes.rows() == 0 || !planes.allFinite()) TaskFault("empty or invalid MPC corridor");
        if (task_corridors_.size() != static_cast<size_t>(mpc_->MPC_HORIZON))
            task_corridors_.resize(mpc_->MPC_HORIZON);
        if (step >= 0 && step < mpc_->MPC_HORIZON) task_corridors_[step] = effective;
    }
    mpc_->SetFSC(effective, step);
}

void PlannerClass::TaskRecoveryReport(const std::string& state,const std::string& reason,double age)
{
    std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
    if(!TaskMayPublish()) return;
    const double now=TaskSteadyNow();
    if(state==task_recovery_state_ && now-task_recovery_report_at_<.2) return;
    task_recovery_state_=state; task_recovery_report_at_=now;
    std_msgs::String status;
    std::ostringstream text;
    text << std::fixed << std::setprecision(6) << "latched=0 recovery=" << state
         << " plan_age_s=" << age << " report_ros_s=" << ros::Time::now().toSec()
         << " hold_entries=" << task_goal_hold_entries_
         << " anchor=" << task_hold_anchor_.transpose() << " reason=" << reason;
    status.data=text.str(); task_status_pub_.publish(status);
}

void PlannerClass::TaskPreflightDiagnostics()
{
    // Called with timer_mutex_: this is a snapshot, never a takeover permission.
    if(!task_preflight_diagnostics_) return;
    const double wall=ros::WallTime::now().toSec();
    if(wall-task_preflight_report_at_<.1) return;
    task_preflight_report_at_=wall;
    const double now=ros::Time::now().toSec();
    const double odom_age=has_odom_flag_?now-odom_time_.toSec():-1;
    bool latched=false;
    { std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);latched=task_safety_.latched(); }
    const double u=acc_model_estimate_.input.thrust;
    const char* gate=!task_safety_enabled_?"task_safety_disabled":!task_preflight_preview_?"preview_disabled":
        mode_!=Manual?"not_manual":!has_odom_flag_?"waiting_for_odometry":latched?"safety_latched":
        task_hover_equilibrium_init_ && task_hover_init_updates_<40?"initialization_updates_below_40":
        !acc_model_estimate_.valid?"causal_input_or_model_invalid":
        !(odom_age<task_safety_.limits().state_timeout)?"odometry_stale":
        !TaskPrehoverInputsFresh(now)?"split_observation_not_fresh":
        !(std::isfinite(u) && u>=.08 && u<=thrust_limit_)?"preview_thrust_out_of_bounds":"ready";
    // JSON has no NaN/Inf. -1 means unavailable, not a measured negative age.
    const auto number=[](double value) { return std::isfinite(value)?value:-1.; };
    std::ostringstream text;
    text<<std::fixed<<std::setprecision(9)<<std::boolalpha
        <<"{\"schema\":1,\"stamp_s\":"<<now<<",\"control_authority\":false"
        <<",\"mode\":"<<int(mode_)<<",\"preview_gate\":\""<<gate<<"\""
        <<",\"initialization_updates\":"<<task_hover_init_updates_<<",\"required_updates\":40"
        <<",\"candidate_published_total\":"<<task_preview_count_
        <<",\"initialization_reason\":\""<<task_init_reason_<<"\""
        <<",\"history_reason\":\""<<task_hover_history_check_.reason<<"\""
        <<",\"history_samples\":"<<task_hover_history_check_.samples
        <<",\"history_maximum_gap_s\":"<<number(task_hover_history_check_.maximum_gap_s)
        <<",\"history_latest_age_s\":"<<number(task_hover_history_check_.latest_age_s)
        <<",\"history_covered_span_s\":"<<number(task_hover_history_check_.covered_span_s)
        <<",\"history_thrust_span\":"<<number(task_hover_history_check_.thrust_span)
        <<",\"stable_window_s\":"<<task_stable_window_
        <<",\"stable_maximum_gap_s\":0.06,\"stable_maximum_thrust_span\":0.002"
        <<",\"body_axis_z\":"<<number(task_init_axis_z_)<<",\"speed_m_s\":"<<number(task_init_speed_)
        <<",\"update_interval_s\":"<<number(task_init_elapsed_)
        <<",\"model_valid\":"<<acc_model_estimate_.valid
        <<",\"causal_input_age_s\":"<<number(acc_model_estimate_.age_s)
        <<",\"model_input_stamp_s\":"<<number(acc_model_estimate_.input.stamp_s)
        <<",\"model_input_u\":"<<number(u)<<",\"odom_age_s\":"<<number(odom_age)
        <<",\"reason_counts\":{";
    bool first=true;
    for(const auto& reason:task_init_reason_counts_) {
        if(!first) text<<",";first=false;text<<"\""<<reason.first<<"\":"<<reason.second;
    }
    {
        std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
        text<<"},\"feedback_received\":"<<task_feedback_received_<<",\"feedback_accepted\":"<<task_feedback_accepted_
            <<",\"split_equilibrium\":"<<task_split_equilibrium_
            <<",\"equilibrium_received\":"<<task_equilibrium_received_
            <<",\"equilibrium_accepted\":"<<task_equilibrium_accepted_
            <<",\"equilibrium_u\":"<<number(task_equilibrium_u_)
            <<",\"equilibrium_age_s\":"<<number(task_equilibrium_stamp_>0?now-task_equilibrium_stamp_:-1)
            <<",\"feedback_rejected\":"<<task_feedback_rejected_
            <<",\"feedback_last_reason\":\""<<task_feedback_reason_<<"\""
            <<",\"last_feedback_age_s\":"<<number(task_feedback_last_stamp_>0?now-task_feedback_last_stamp_:-1)<<"}";
    }
    std_msgs::String status;status.data=text.str();task_preflight_status_pub_.publish(status);
}

bool PlannerClass::TaskRecoveryCommand(Eigen::Vector3d& p,Eigen::Vector3d& v,
                                      Eigen::Vector3d& a,Eigen::Vector3d& j)
{
    if(!TaskMayPublish()) return false;
    if(task_state_enabled_ && (task_forwarded_model_?!acc_model_estimate_.valid:!task_velocity_acc_.valid)) {
        // 2026-11-12 18:33：动捕 100 Hz 下 0.04 s 窗口只装进 4 个样本，而
        // TaskVelocityAcceleration 要求 ≥5 个 ⇒ 这个估计本来就成段不可用
        // （`task_acc_fit_valid` 无效占比 51–66%，最长连续 14 拍）。这是「证据
        // 暂缺」不是故障：跳过本拍，只有连续 300 ms 拿不到才判死。
        if(estimate_fault_.fired(true,TaskSteadyNow()))
            TaskFault("task acceleration estimate unavailable");
        return false;
    }
    estimate_fault_.fired(false,TaskSteadyNow());
    our_ipc::MpcState raw; raw << odom_p_,odom_v_,odom_a_;
    const auto bounds=mpc_->MotionBounds();
    if(!raw.allFinite() || !our_ipc::within(odom_v_,bounds.v_min,bounds.v_max) ||
       !our_ipc::within(odom_a_,bounds.a_min,bounds.a_max)) {
        std::ostringstream detail;
        detail << std::fixed << std::setprecision(4)
               << "raw MPC state outside recovery bounds v=" << odom_v_.transpose()
               << " a=" << odom_a_.transpose()
               << " v_min=" << bounds.v_min.transpose()
               << " v_max=" << bounds.v_max.transpose()
               << " a_min=" << bounds.a_min.transpose()
               << " a_max=" << bounds.a_max.transpose();
        // 2026-11-12 18:13：悬停中动捕二次差分出的 a_y=0.6202 只超上限 3.4%
        // 就把任务判死。单拍越界先跳过，持续 300 ms 才判死。
        if(bounds_fault_.fired(true,TaskSteadyNow())) TaskFault(detail.str());
        return false;
    }
    bounds_fault_.fired(false,TaskSteadyNow());
    const double started=TaskSteadyNow();
    // Map source timestamp into steady time once per snapshot. Reuse is also
    // gated by real elapsed age, so repeated failures cannot renew a plan.
    const double source_epoch=started-(ros::Time::now()-odom_time_).toSec();
    mpc_->SetStatus(odom_p_,odom_v_,odom_a_);
    mpc_state_stamp_=odom_time_;
    acc_model_log_=acc_model_estimate_;
    mpc_->SetTerminalStop(task_holding_,task_hold_anchor_,task_hold_radius_);
#ifdef OUR_IPC_TASK_RECOVERY_TEST
    if(!task_test_failure_.empty()) {
        const bool all=task_test_failure_.find("all:")==0;
        const bool mission=task_test_failure_.find("mission:")==0;
        if(!mission || !task_holding_)
            mpc_->TestFailure(all?task_test_failure_.substr(4):(mission?task_test_failure_.substr(8):task_test_failure_));
        if(!all && !mission) task_test_failure_.clear();
    }
#endif
    bool solved=mpc_->Run();
    bool certified_new_solution=false;
    double accepted_max_age=task_safety_.limits().state_timeout;
    mpc_ok_=solved;
    our_ipc::MpcPlanCheck accepted;
    std::string reason=mpc_->LastSolveReason();
    auto validate=[&](const our_ipc::MpcPlan& plan,double max_age) {
        auto checked=our_ipc::checkMpcPlan(plan,raw,source_epoch,bounds,task_corridors_,
                                       max_age,mpc_->MPC_STEP,task_reuse_margin_);
        if(TaskSteadyNow()-plan.origin_steady>max_age) {
            checked.valid=false; checked.reason="real plan age exceeded";
        }
        if(task_holding_ && checked.valid &&
           (checked.terminal_state.segment<3>(3).norm()>1e-4 || checked.terminal_state.tail<3>().norm()>1e-4 ||
            (checked.terminal_state.head<3>()-task_hold_anchor_).cwiseAbs().maxCoeff()>task_hold_radius_+1e-5)) {
            checked.valid=false; checked.reason="reanchored hold tail no longer ends stopped in anchor region";
        }
        return checked;
    };
    if(solved) {
        if(m3_enabled_ && !M3CheckSolvedPlan()) return false;
        auto candidate=mpc_->CopyPlan(source_epoch,odom_time_.toSec());
        accepted=validate(candidate,task_safety_.limits().state_timeout);
        if(accepted.valid) { task_plan_=candidate; certified_new_solution=true; }
        else reason="proposal rejected: "+accepted.reason;
    } else {
        event_bits_|=EV_MPC_INFEASIBLE; ++mpc_bad_total_;
        if(!mpc_->RecoverableFailure()) { TaskFault("MPC unrecoverable: "+reason); return false; }
    }
    if(!accepted.valid) {
        auto remaining=validate(task_plan_,task_reuse_age_);
        if(remaining.valid) {
            accepted_max_age=task_reuse_age_;
            ++task_reuse_total_;
            accepted=remaining;
            TaskRecoveryReport(task_holding_?"HOLD_REUSE":"REUSE",reason,remaining.age);
        } else {
            const std::string rejection=remaining.reason;
            if(!task_holding_) {
                if(task_max_hold_entries_>0 && task_goal_hold_entries_>=task_max_hold_entries_) {
                    TaskFault("MPC recovery entry budget exhausted for current goal");return false;
                }
                ++task_goal_hold_entries_;
                ++task_hold_total_;
                task_holding_=true; task_hold_anchor_=odom_p_; task_mission_goal_=goal_p_;
                task_hold_started_=TaskSteadyNow(); task_settle_started_=0;
                follow_path_.clear(); replan_flag_=false; new_goal_flag_=false;
                goal_p_=task_hold_anchor_;
                yaw_r_=task_state_enabled_ && task_fixed_heading_?task_fixed_yaw_:yaw_;
                if(sfc_cache_) sfc_cache_->invalidate(sfc_cache::R_CTRL_ABNORMAL);
            }
            // Same optimizer and motion limits; only change mission reference
            // to a fixed hold anchor and add terminal v=a=0 / hold region.
            mpc_->ClearCorridors();
            our_ipc::Corridor hold;
            GenerateAPolytope(odom_p_,odom_p_,hold,0);
            auto shrunk=sfc_cache::shrinkPlanes(hold,r_tube_);
            for(int k=0;k<mpc_->MPC_HORIZON;++k) {
                SetPlanningCorridor(shrunk,k,true);
                mpc_->SetGoal(task_hold_anchor_,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),k);
            }
            if(m3_enabled_ && !M3Assemble()) return false;
            if(!TaskMayPublish()) return false;
            mpc_->SetTerminalStop(true,task_hold_anchor_,task_hold_radius_);
#ifdef OUR_IPC_TASK_RECOVERY_TEST
            if(task_test_failure_.find("all:")==0) mpc_->TestFailure(task_test_failure_.substr(4));
#endif
            if(!mpc_->Run()) { TaskFault("MPC hold failed: "+mpc_->LastSolveReason()); return false; }
            if(m3_enabled_ && !M3CheckSolvedPlan()) return false;
            auto candidate=mpc_->CopyPlan(source_epoch,odom_time_.toSec());
            accepted=validate(candidate,task_safety_.limits().state_timeout);
            if(!accepted.valid) { TaskFault("MPC hold trajectory rejected: "+accepted.reason); return false; }
            task_plan_=candidate;
            certified_new_solution=true;
            TaskRecoveryReport("HOLD",reason+"; old plan rejected: "+rejection);
        }
    } else TaskRecoveryReport(task_holding_?"HOLD":"NORMAL","solved",accepted.age);
    task_published_plan_=task_plan_;
    mpc_ok_=certified_new_solution;
    const double selected_origin=task_plan_.origin_steady;
    if(task_holding_) {
        if(TaskSteadyNow()-task_hold_started_>task_hold_timeout_) {
            TaskFault("MPC hold did not settle before timeout"); return false;
        }
        const bool settled=(odom_p_-task_hold_anchor_).norm()<.02 && odom_v_.norm()<.03 && odom_a_.norm()<.10;
        if(settled && certified_new_solution) {
            if(task_settle_started_==0) task_settle_started_=TaskSteadyNow();
            if(TaskSteadyNow()-task_settle_started_>=task_settle_time_) {
                task_holding_=false; goal_p_=task_mission_goal_; task_plan_=our_ipc::MpcPlan();
                new_goal_flag_=true; replan_flag_=false;
                mpc_->SetTerminalStop(false);
                TaskRecoveryReport("RESUME","fixed-anchor hold settled; replan original mission");
            }
        } else task_settle_started_=0;
    }
    p=accepted.command_state.head<3>(); v=accepted.command_state.segment<3>(3);
    task_plan_age_log_=accepted.age;
    task_output_deadline_=selected_origin+accepted_max_age;
    a=accepted.command_state.tail<3>(); j=accepted.command_jerk;
    log_times_[3]=(TaskSteadyNow()-started)*1000;
    return TaskMayPublish();
}

void PlannerClass::TimerCallback(const ros::TimerEvent &)
{
    std::unique_lock<std::mutex> cycle_lock(timer_mutex_);
    TaskPreflightDiagnostics();
    if (task_safety_enabled_) {
        std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
        if (task_safety_.latched()) return;
    }
    if (!has_odom_flag_) return;
    if (mode_ == Manual) {
        if(revision_align_) revision_history_.clear();
        if (task_safety_enabled_) {
            // prepare_takeover validates fresh attitude candidates while IDLE;
            // no PositionCommand is emitted and bridge retains high-level
            // control until a new Command trajectory passes its own gates.
            if(task_preflight_preview_ && (!task_hover_equilibrium_init_ || task_hover_init_updates_>=40) && acc_model_estimate_.valid &&
               TaskPrehoverInputsFresh(ros::Time::now().toSec()) &&
               (ros::Time::now()-odom_time_).toSec()<task_safety_.limits().state_timeout) {
                const double u=acc_model_estimate_.input.thrust;
                if(std::isfinite(u) && u>=.08 && u<=thrust_limit_) {
                    mavros_msgs::AttitudeTarget preview;
                    preview.header.stamp=ros::Time::now();preview.header.frame_id="preflight_candidate_only";
                    preview.type_mask=mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE;preview.thrust=u;
                    px4ctrl_pub_.publish(preview);
                    if(task_preflight_diagnostics_) ++task_preview_count_;
                }
            }
            return;
        }
        BodyrateCtrlPub(Eigen::Vector3d(0,0,0), 0.05, ros::Time::now());
        return;
    }

    if (task_safety_enabled_) {
        std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
        task_safety_.activate(TaskSteadyNow());
        if (!TaskMayPublish()) { cycle_lock.unlock(); return; }
    }
    if(task_recovery_enabled_ && task_holding_) {
        goal_p_=task_hold_anchor_;
        follow_path_.clear(); replan_flag_=false; new_goal_flag_=false;
    }
    if(task_state_enabled_ && task_fixed_heading_) yaw_r_=task_fixed_yaw_;
    if(task_recovery_enabled_) task_corridors_.assign(mpc_->MPC_HORIZON,our_ipc::Corridor());

    // ★ bridge 进入降落/终态 → 冻结输出（背景见 BridgeStateCallback 的说明）。
    //   冻结期间完全不进 A*/MPC，只以 100 Hz 发一个安全锚点（z 钳到 anchor_z_min_），
    //   既不给两个控制器同时在线打架，也不会把点带到围栏下限以下。
    bool bridge_stop_now;
    std::string bridge_state_now;
    bridge_state_mutex_.lock();
    bridge_stop_now  = bridge_stop_req_;
    bridge_state_now = bridge_state_last_;
    bridge_state_mutex_.unlock();
    if (bridge_stop_now != bridge_stopped_) {
        bridge_stopped_ = bridge_stop_now;
        if (bridge_stopped_) {
            trajectory_id_++;          // 新轨迹新 id（bridge 重起后接管需新 id）
            follow_path_.clear();
            astar_index_ = 0;
            replan_flag_ = false;
            new_goal_flag_ = false;
            hold_anchor_ = odom_p_;
            if (hold_anchor_.z() < anchor_z_min_) hold_anchor_.z() = anchor_z_min_;
            goal_p_ = hold_anchor_;
            yaw_r_ = yaw_;
            ROS_ERROR("\033[41;37m[BRIDGE] %s -> FREEZE our-IPC output at (%.2f %.2f %.2f) \033[0m",
                      bridge_state_now.c_str(), hold_anchor_.x(), hold_anchor_.y(), hold_anchor_.z());
        } else {
            ROS_WARN("\033[42;37m[BRIDGE] %s -> resume our-IPC output \033[0m", bridge_state_now.c_str());
        }
    }
    if (bridge_stopped_) {
        if(revision_align_) revision_history_.clear();
        Eigen::Vector3d zero3 = Eigen::Vector3d::Zero();
        // 冻结期发的是固定锚点（飞机在动时它在后方，CF 自然会刹车），
        // 不要叠加负前瞻；v/a 也不做连续性限速 —— 要的就是立刻发 0（补丁二十）。
        CmdPublish(hold_anchor_, zero3, zero3, zero3, false, false);
        cycle_lock.unlock();
        return;
    }

    // A fresh RC Command transition gets a short planner settling window.
    // The bridge remains on high-level hover, so the first CTBR packet cannot
    // use a stale MPC plan or a just-updated acceleration estimate.
    if (task_command_entry_hold_cycles_ > 0 && mode_ == Command) {
        --task_command_entry_hold_cycles_;
        WriteLogTime();
        cycle_lock.unlock();
        return;
    }

    if (bodyrate_reference_) {
        RunBoundedBodyrate();
        cycle_lock.unlock();
        return;
    }

    if(m3_enabled_ && m3_latched_) {cycle_lock.unlock();return;}
    ros::Time t_start = ros::Time::now();
    m3_published_=false;m3_gate_=0;m3_repair_=0;m3_radius_error_=0;
    if(m3_enabled_) estimateThrustModel(imu_a_);
    ros::Time t_0 = odom_time_;
    revision_cache_invalidated_=false;
    revision_window_covered_=false;
    revision_window_margin_=std::numeric_limits<double>::quiet_NaN();
    if(revision_align_ || revision_budget_) {
        Eigen::Vector3d sampled_p,sampled_v,sampled_a;
        ros::Time sampled_stamp;
        { std::lock_guard<std::mutex> guard(odom_mutex_);
          sampled_p=odom_p_;sampled_v=odom_v_;sampled_a=odom_a_;sampled_stamp=odom_time_; }
        // Query only previously published plans BEFORE this cycle solves/publishes.
        if(revision_align_) revision_residual_=revision_history_.query(sampled_stamp.toSec(),sampled_p);
        if(revision_budget_) {
            revision_current_budget_=our_ipc::consistentTubeBudget(revision_other_budget_,tube_r_track_,tube_r_track_kv_,
                mpc_->MPC_STEP,sampled_v,sampled_a,mpc_->MotionBounds());
            r_tube_=revision_tube_enabled_?revision_current_budget_.radius:0.;
            if(m3_enabled_) {
                m3_base_=r_tube_;
                const double dev=te_coef0_>1e-6?std::fabs(thr2acc_-te_coef0_)/te_coef0_:0.;
                if(hover_esti_flag_ && tube_conservative_en_ && m3_base_>0) {
                    if(dev>te_coef_tol_) ++coef_hi_cnt_; else coef_hi_cnt_=0;
                    if(coef_hi_cnt_>=te_coef_n_) {
                        const double demand=std::min(te_res_extra_max_,te_coef_gain_*(dev-te_coef_tol_));
                        if(demand>m3_extra_+.01) m3_extra_=demand;
                    }
                    if(dev<te_coef_tol_*.7) m3_extra_=0.;
                } else m3_extra_=0.;
                if(m3_test_extra_>=0 && std::chrono::duration<double>(std::chrono::steady_clock::now()-start_mono_).count()>=m3_test_after_) m3_extra_=m3_test_extra_;
                r_tube_=m3_base_+m3_extra_;
                tube_extra_=m3_extra_;
                m3_raw_.assign(mpc_->MPC_HORIZON,our_ipc::Corridor());
            }
            revision_corridors_.assign(mpc_->MPC_HORIZON,our_ipc::Corridor());
            // Old cached planes were already shrunk. Never reuse them after a
            // radius change or add a new shrink on top of the old one.
            if(sfc_cache_ && (!std::isfinite(revision_cache_radius_) || std::abs(r_tube_-revision_cache_radius_)>1e-12)) {
                sfc_cache_->setShrink(r_tube_);
                sfc_cache_->invalidate(sfc_cache::R_INIT);
                revision_cache_invalidated_=true;
                revision_cache_radius_=r_tube_;
            }
        }
    }

    // ---- 实验日志：本周期默认按"非导航段"记录，进入路径跟随后置位 ----
    nav_flag_ = false;
    ref_p_.setZero();
    // 2026-11-13：e_track_ 只在"本周期存在参考路径"时才有定义。无参考时置 NaN，
    // 免得数值 0 同时表示"跟踪完美"和"没有参考"这两种完全不同的情况。
    e_track_.setConstant(std::numeric_limits<double>::quiet_NaN());

    if (mode_ == Command) {
        if (command_entry_reset_) {          // 刚进入 Command：丢弃上一段残留 A* 路径，从当前位置重新悬停
            command_entry_reset_ = false;
            astar_index_ = 0;
            follow_path_.clear();
            replan_flag_ = false;
            ROS_INFO("\033[1;32m[MPC FSM]: Command hold: cleared stale path.\033[0m");
        }
        // ★ odom 跳到物理不可能的值（动捕丢/误匹配）→ 丢弃了那一帧后，这里就地保持：
        //   否则 MPC 会继续朝幻影位置全力纠偏（实测“悬停有点飘 / 点第二个目标后不受控制”）。
        if (odom_glitch_) {
            odom_glitch_ = false;
            goal_p_ = odom_p_;          // 锚在“上一帧好值”
            if (goal_p_.z() < anchor_z_min_) goal_p_.z() = anchor_z_min_;   // ★ 3.18：不得低于围栏下限附近
            yaw_r_ = yaw_;
            follow_path_.clear();
            astar_index_ = 0;
            replan_flag_ = false;
            new_goal_flag_ = false;
            trajectory_id_++;
            ROS_ERROR_THROTTLE(1.0, "\033[41;37m[ODOM] glitch -> HOLD at last good position (%.2f %.2f %.2f) \033[0m",
                               odom_p_.x(), odom_p_.y(), odom_p_.z());
        }
        if (new_goal_flag_) {
            new_goal_flag_ = false;
            replan_flag_ = false;
            PathReplan(true);
            event_bits_ |= EV_NEW_GOAL;
        }
        if (new_goal_flag_ == false && replan_flag_) {
            replan_flag_ = false;
            PathReplan(false);
            event_bits_ |= EV_REPLAN;
        }
        log_times_[1] = (ros::Time::now() - t_start).toSec() * 1000.0;

        // ★ 到点判定：无人机已到达路径末点（= 目标）附近 → 显式清掉路径，本拍/下一拍走
        //   下面的悬停分支（每拍以实测位置重建走廊、参考点固定为 goal_p_）。
        //   原先只靠"路径没清空 + 参考点=末点"隐式悬停，一旦判定/状态有偏差，就会继续
        //   朝参考推进（实测：到最后一个目标后不悬停、继续飞撞墙）。末点必须确实等于当前
        //   目标（<0.3 m），避免 A* 末点被顶到地图边界时误判到点。
        // 2026-09-28 撞边事故修复：到点判定加速度门限——|v| 高于 goal_reach_speed_（0=关）时
        // 不清路径、不转悬停，留在路径分支继续朝目标减速（防“高速到点”→刹车窗口不足）。
        bool goal_reach_speed_ok = (goal_reach_speed_ <= 0.0) || (odom_v_.norm() < goal_reach_speed_);
        if (goal_reach_speed_ok && !follow_path_.empty() && (odom_p_ - follow_path_.back()).norm() < goal_reach_dis_ &&
            (follow_path_.back() - goal_p_).norm() < 0.30) {
            ROS_INFO_THROTTLE(1.0, "\033[1;32m[MPC FSM]: goal reached (%.2f %.2f %.2f) -> HOLD at goal\033[0m",
                              goal_p_.x(), goal_p_.y(), goal_p_.z());
            follow_path_.clear();
            astar_index_ = 0;
            replan_flag_ = false;
            new_goal_flag_ = false;
        }

        ros::Time sfc_start = ros::Time::now();
        if (follow_path_.size() > 0) { // follow A* path
            double min_dis = 10000.0;
            for (int i = 0; i < follow_path_.size(); i++) { // find the nearest point
                double dis = (odom_p_ - follow_path_[i]).norm();
                if (dis < min_dis) {
                    min_dis = dis;
                    astar_index_ = i;
                }
            }

            // ---- 实验日志：导航段与路径参考点（离线用 e_ref = 实际位置 - ref 标定 r_track）----
            nav_flag_ = true;
            ref_p_ = follow_path_[astar_index_];
            // 2026-11-13 口径修正（详见下方 p_opt_log_ 处）：
            //   e_track_ = 实测位置 − 参考路径最近点，即"偏离参考路径多少"。
            // 与 bodyrate 分支的 state.p − r.p 同义（实测 − 参考），只是这里的参考是
            // 空间参数化的 A* 路径（最近**顶点**，故比到折线的真实距离最多高估
            // path_dis/2），而 bodyrate 分支有 mode2 控制器给出的时变参考。
            e_track_ = odom_p_ - ref_p_;

            // ---- r_tube 在线监控（e_ref 连续超界 → 执行侧异常）----
            // e_ref = 实际位置 - 路径最近参考点。连续 N 周期 > r_track 说明执行
            // 误差已超出安全管假设 → 置 R_CTRL_ABNORMAL 禁止复用（下周期起），
            // 直至连续 M 周期回界内解除（滞回）。先只做禁止复用 + 标记，降级
            // 逻辑（限速等）留后续。
            // 2026-10-08 消融解耦：诊断记录（EV_TUBE_OVER 标记与阈值）仅需 r_track>0，
            // 所有消融组都记录；“禁复用”决策由 tube_monitor_en_（独立开关）控制。
            // 历史等价性：历史 r_track>0 的 run 中 monitor 均开，且无 r_track>0 且 monitor 关的组，
            // 故旧配置行为不变；新消融的 B/A 组可在 monitor 关时仅记录诊断。
            if (tube_r_track_ > 0.0) {
                // 与日志列 ex/ey/ez 同源，避免两处各算一次而口径漂移。
                const double e_ref_norm = e_track_.norm();
                // 修复：速度自适应阈值——偏差预算含延迟/带宽项 ∝ v，
                // kv 由剂量实验定标（手册 §7.1）；kv=0 退化为原固定阈值
                const double r_track_eff = revision_budget_?revision_current_budget_.monitor_threshold:(tube_r_track_ + tube_r_track_kv_ * odom_v_.norm());
                thr_now_ = r_track_eff;
                if (e_ref_norm > r_track_eff) {
                    event_bits_ |= EV_TUBE_OVER;
                    if (tube_monitor_en_) {
                        tube_ok_cnt_ = 0;
                        if (tube_over_cnt_ < 1000000) tube_over_cnt_++;
                        if (tube_over_cnt_ >= tube_monitor_n_) ctrl_abnormal_ = true;
                    }
                } else {
                    if (tube_monitor_en_) {
                        tube_over_cnt_ = 0;
                        if (ctrl_abnormal_ && ++tube_ok_cnt_ >= tube_monitor_ok_n_) {
                            ctrl_abnormal_ = false;
                            tube_ok_cnt_ = 0;
                        }
                    }
                }
            }
            if (task_safety_enabled_ && tube_monitor_en_ && ctrl_abnormal_) {
                TaskFault("tube tracking budget exceeded");
                cycle_lock.unlock();
                return;
            }

            int goal_in_sfc = astar_index_;
            if (follow_path_.size() - astar_index_ <= ref_dis_) { // near the end, find the sfc at current point
                goal_in_sfc = follow_path_.size();
                if (sfc_cache_) sfc_cache_->invalidate(sfc_cache::R_NONE);   // 近终点：不复用、清空缓存
                Eigen::Matrix<double, Eigen::Dynamic, 4> planes;
                GenerateAPolytope(odom_p_, odom_p_, planes, 0);
                // 几何收缩（r_tube），与缓存口径一致
                sfc_cache::PlaneMatrix planes_shrunk = sfc_cache::shrinkPlanes(planes, r_tube_);
                for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                    SetPlanningCorridor(m3_enabled_?planes:planes_shrunk, i, !m3_enabled_);
                }
            } else { // find the biggest and the longest sfc
                // ================== 阶段1：SFC 缓存复用检查 ==================
                bool sfc_reused = false;
                // 路径长度下限：只要求“非近终点”（近终点分支已单独处理
                // size-astar<=ref_dis）；复用的可行性由 tryAssign 逐点判定，
                // 失败即回退重建。旧条件 size > ref_dis*HORIZON 在 ref_dis 较大
                // （如 param_avoid: ref_dis=42×path_dis=0.02）时会整段禁用复用。
                if (sfc_cache_enabled_ && sfc_cache_ && follow_path_.size() > (size_t)(ref_dis_ * 2)) {
                    if (ctrl_abnormal_) {
                        // 执行侧异常（e_ref 连续超 r_track）→ 本周期禁止复用
                        invalid_reason_ = (int)sfc_cache::R_CTRL_ABNORMAL;
                    } else if (map_check_ && map_intruded_) {
                        // 新点云已侵入缓存走廊（如突发障碍扫入）→ 本周期禁止复用。
                        // tryAssign 被跳过，流程回到重建分支（直接回退重建），
                        // 重建后 update() 会用避开障碍的新走廊刷新缓存。
                        invalid_reason_ = (int)sfc_cache::R_MAP_INTRUSION;
                    } else {
                    std::vector<Eigen::Vector3d> step_refs(mpc_->MPC_HORIZON);
                    for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                        int idx = astar_index_ + i * ref_dis_;
                        if (idx >= (int)follow_path_.size()) idx = follow_path_.size() - 1;
                        step_refs[i] = follow_path_[idx];
                    }
                    std::vector<int> step_cover;
                    sfc_cache::InvalidReason reason = sfc_cache::R_NONE;
                    ros::Time reuse_t0 = ros::Time::now();
                    sfc_reused = sfc_cache_->tryAssign(odom_p_, step_refs, path_version_, step_cover, reason, ros::Time::now().toSec());
                    cache_check_ms_ += (ros::Time::now() - reuse_t0).toSec() * 1000.0;
                    if (sfc_reused) {
                        for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                            SetPlanningCorridor(const_cast<Eigen::Matrix<double, Eigen::Dynamic, 4>&>(m3_enabled_?sfc_cache_->rawCorridorPlanes(step_cover[i]):sfc_cache_->corridorPlanes(step_cover[i])), i, !m3_enabled_);
                        }
                        sfc_reuse_steps_ = mpc_->MPC_HORIZON;
                        int last_cover_idx = std::min((int)follow_path_.size() - 1, astar_index_ + (mpc_->MPC_HORIZON - 1) * ref_dis_);
                        goal_in_sfc = last_cover_idx + 1;
                    } else {
                        invalid_reason_ = (int)reason;
                    }
                    } // end of map-check else（侵入时整个 tryAssign 块被跳过）
                }
                if (!sfc_reused) {
                // ================== 重建分支（原逻辑） ==================
                Eigen::Matrix<double, Eigen::Dynamic, 4> planes, last_planes;
                Eigen::Matrix<double, Eigen::Dynamic, 4> long_planes_keep;   // 阶段1：缓存用长走廊副本
                // ⚠ 近段走廊（steps [init_num, mpc_goal_index]）的种子点必须用**当前实测位置**，
                //   不能用最近路径点，否则会周期性 Primal Infeasible：
                //   约束作用在 t+(k+1)·0.1s 的位置上，而 0.1s 内位置几乎是弹道的
                //   （p1 = p0 + 0.1v0 + 0.005a0 + 1.67e-4·u0，|u0|≤7.3 → 输入对位置只有 ~1 mm
                //   权限）。v=0.45 时飞机 0.1s 前移 4.5 cm 是**改不动**的，所以只要飞机距
                //   走廊任一面 < 4.5 cm（实飞中 CF 位置环会跑到 0.5+ m/s，必然如此），第一步
                //   位置约束就无解且无法自救 → 持续无解 → （旧逻辑）回放开环 → 飘走。
                // EMVP already shrinks by sfc_dis; that number is not a
                // remaining distance from the seed to every face. Additional
                // tube shrink can exclude the seed, so feasibility must be
                // checked against the actual shrunk corridor and dynamics.
                GenerateAPolytope(odom_p_, odom_p_, planes, 0); 
                last_planes = planes;
                sfc_cache::PlaneMatrix membership_planes=sfc_shrunk_membership_?
                    sfc_cache::shrinkPlanes(planes,r_tube_+(m3_enabled_?m3_epsilon_:0.)):planes;
                int init_num = 0;
                if (mpc_->IsInFSC(odom_p_, planes) == false) { // if odom is not in initial sfc
                    double sfc_offset = (odom_p_ - follow_path_[astar_index_]).norm();
                    init_num = sfc_offset / path_dis_ / ref_dis_;
                    // ⚠ init_num 的单位是「MPC 步」：离最近路径点的距离 / (path_dis·ref_dis)。
                    //   原代码在 init_num >= MPC_HORIZON 时，下面两个 SetFSC 循环全都不执行
                    //   → mpc_.T 为空 → MPCPlannerClass::Run() 里 add_sfc_flag=false →
                    //   这一拍 MPC 完全没有走廊约束（自由飞行，会穿障 / 飞出走廊，
                    //   日志就是刷屏的 "UAV is out sfc! init num is 16"）。
                    //   所以先 clamp 到 horizon-1，再用「以当前实测位置为中心」的走廊兜底。
                    int init_num_raw = init_num;
                    if (init_num > mpc_->MPC_HORIZON - 1) init_num = mpc_->MPC_HORIZON - 1;
                    ROS_WARN_THROTTLE(1.0, "\033[35m UAV is out sfc! offset %.2f m, init num %d (clamped to %d/%d) \033[0m",
                                      sfc_offset, init_num_raw, init_num, mpc_->MPC_HORIZON);
                    event_bits_ |= EV_OUT_SFC;   // 研究版：出界事件位（保留）
                }
                int first_id = astar_index_, mpc_goal_index = 0;
                for (int i = first_id+1; i < follow_path_.size(); i++) { // find last pos in first sfc
                    if (mpc_->IsInFSC(follow_path_[i], membership_planes)) {
                        first_id = i;
                        goal_in_sfc = i;
                    } else {
                        first_id -= 0.2 / path_dis_;
                        if (first_id < astar_index_) first_id = astar_index_;
                        break;
                    }
                }
                mpc_goal_index = (first_id - astar_index_) / ref_dis_ + init_num + 1;
                assert(first_id >= astar_index_);
                // 几何收缩（r_tube）——约束层面把走廊内推 r_tube
                sfc_cache::PlaneMatrix planes_shrunk = sfc_cache::shrinkPlanes(planes, r_tube_);
                for (int i = init_num; i <= mpc_goal_index && i < mpc_->MPC_HORIZON; i++) {
                    SetPlanningCorridor(m3_enabled_?planes:planes_shrunk, i, !m3_enabled_);
                }
                int end_index = first_id + (mpc_->MPC_HORIZON-mpc_goal_index) * ref_dis_;
                if (end_index >= follow_path_.size()) end_index = follow_path_.size() - 1;
                for (int i = end_index; i >= first_id && mpc_goal_index < mpc_->MPC_HORIZON - 1; i--) {
                    if (local_astar_->CheckPoint(follow_path_[i]) == false) continue;
                    if (local_astar_->CheckLineObstacleFree(follow_path_[first_id], follow_path_[i]) == false) continue;
                    i = i - 0.2 / path_dis_;
                    if (i <= first_id) break;
                    Eigen::Matrix<double, Eigen::Dynamic, 4> long_planes;
                    GenerateAPolytope(follow_path_[first_id], follow_path_[i], long_planes, 1);
                    if (long_planes.rows() > 0) {
                        const auto long_membership=sfc_shrunk_membership_?
                            sfc_cache::shrinkPlanes(long_planes,r_tube_+(m3_enabled_?m3_epsilon_:0.)):long_planes;
                        if(sfc_shrunk_membership_ && !mpc_->IsInFSC(follow_path_[first_id],long_membership))continue;
                        long_planes_keep = long_planes;   // 阶段1：保存副本供缓存（原始平面，缓存内部收缩）
                        sfc_cache::PlaneMatrix long_planes_shrunk = sfc_cache::shrinkPlanes(long_planes, r_tube_);
                        for (int j = mpc_goal_index+1; j < mpc_->MPC_HORIZON; j++) {
                            SetPlanningCorridor(m3_enabled_?long_planes:long_planes_shrunk, j, !m3_enabled_);
                        }
                        mpc_goal_index = mpc_->MPC_HORIZON;
                        for (int k = first_id; k < follow_path_.size(); k++) {
                            if (mpc_->IsInFSC(follow_path_[k], long_membership)) goal_in_sfc = k;
                            else break;
                        }
                        // ROS_INFO("\033[43;37m long sfc : %d \033[0m", goal_in_sfc);
                        break;
                    }
                }
                sfc_cache::PlaneMatrix last_planes_shrunk = sfc_cache::shrinkPlanes(last_planes, r_tube_);
                for (int i = mpc_goal_index+1; i < mpc_->MPC_HORIZON; i++) {
                    if (last_planes.rows() > 0) SetPlanningCorridor(m3_enabled_?last_planes:last_planes_shrunk, i, !m3_enabled_);
                }

                // ---- 阶段1：重建完成后更新缓存 ----
                if (sfc_cache_ && sfc_cache_enabled_) {
                    std::vector<Eigen::Matrix<double, Eigen::Dynamic, 4>> new_corridors;
                    if (planes.rows() > 0) new_corridors.push_back(planes);
                    if (long_planes_keep.rows() > 0) new_corridors.push_back(long_planes_keep);
                    sfc_cache_->update(new_corridors, path_version_, ros::Time::now().toSec());
                    cache_stamp_ = ros::Time::now();   // 2026-10-08：缓存生成时刻（时间戳日志）
                }
                // 兜底（实飞补丁八/十一）：前 init_num 步（原设计视作「自由段」，等于没有走廊
                // 约束）改用以当前实测位置为中心的自由走廊 —— 既保证任何一拍都不会出现「零走廊
                // 约束」，又允许无人机在这个小范围内向路径收敛。index=2 不发布可视化，避免刷 RViz。
                // 注：该兜底走廊不做 r_tube 收缩（种子点即实测位置，收缩会把它挤出可行域）。
                if (init_num > 0) {
                    Eigen::Matrix<double, Eigen::Dynamic, 4> odom_planes;
                    GenerateAPolytope(odom_p_, odom_p_, odom_planes, 2);
                    for (int i = 0; i < init_num && i < mpc_->MPC_HORIZON; i++) {
                        SetPlanningCorridor(odom_planes, i);
                    }
                }
                } // end of rebuild branch
            }

            // MPC set goal
            mpc_goals_.clear();
            Eigen::Vector3d last_p_ref;
            for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                int index = astar_index_ + i * ref_dis_;
                if (index >= goal_in_sfc) index = goal_in_sfc;
                if (index >= follow_path_.size()) index = follow_path_.size() - 1;
                Eigen::Vector3d v_r(0, 0, 0);
                if (i == 0) v_r = (follow_path_[index] - odom_p_) / mpc_->MPC_STEP;
                else if (i == mpc_->MPC_HORIZON) v_r.setZero();
                else v_r = (follow_path_[index] - last_p_ref) / mpc_->MPC_STEP;
                last_p_ref = follow_path_[index];
                
                mpc_->SetGoal(follow_path_[index], v_r, Eigen::Vector3d::Zero(), i);
                // std::cout << "mpc goal " << i << ": " << follow_path_[index].transpose() << " v: " << v_r.transpose() << std::endl;
                mpc_goals_.push_back(follow_path_[index]);
            }
            AstarPublish(mpc_goals_, 3, 0.1);

            // yaw control
            if (!(task_state_enabled_ && task_fixed_heading_) && astar_index_ < follow_path_.size() - 0.3 / path_dis_) {
                yaw_r_ = std::atan2(follow_path_.back().y()-odom_p_.y(), follow_path_.back().x()-odom_p_.x());
                // yaw_r_ = std::atan2(follow_path_[astar_index_+ref_dis_].y()-odom_p_.y(), follow_path_[astar_index_+ref_dis_].x()-odom_p_.x());
            }
        } else { // stay at initial position（进入 Command 尚无目标、或路径被清空）
            // 用当前实测位置重建一段自由走廊并写满 MPC 全程，覆盖求解器里残留的上一段走廊；
            // 否则悬停点落在旧走廊之外时 QP 每拍不可行，会一直回放上一拍“朝旧目标满加速”的解 → 漂移
            Eigen::Matrix<double, Eigen::Dynamic, 4> hold_planes;
            GenerateAPolytope(odom_p_, odom_p_, hold_planes, 0);
            for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                SetPlanningCorridor(hold_planes, i);
            }
            yaw_r_ = task_state_enabled_ && task_fixed_heading_?task_fixed_yaw_:yaw_;
            for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
                mpc_->SetGoal(goal_p_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), i);
            }
        }
        log_times_[2] = (ros::Time::now() - sfc_start).toSec() * 1000.0;
    }
    if (mode_ == Hover) {
        // 与 Command 悬停同理：重建当前点自由走廊，避免旧走廊导致 MPC 不可行而回放旧解
        Eigen::Matrix<double, Eigen::Dynamic, 4> hold_planes;
        GenerateAPolytope(odom_p_, odom_p_, hold_planes, 0);
        for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
            SetPlanningCorridor(hold_planes, i);
            mpc_->SetGoal(goal_p_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), i);
        }
    }
    
    if(m3_enabled_ && !M3Assemble()) {
        m3_published_=false;
        cycle_total_ms_=(ros::Time::now()-t_start).toSec()*1000.;
        WriteLogTime();cycle_lock.unlock();return;
    }
    if(revision_budget_) {
        revision_window_margin_=std::numeric_limits<double>::infinity();
        for(int k=0;k<mpc_->MPC_HORIZON;++k) {
            const double margin=our_ipc::referenceMargin(revision_corridors_[k],mpc_->X_r_.segment<3>(9*k));
            revision_window_margin_=std::min(revision_window_margin_,margin);
        }
        // Reference membership is diagnostic, NOT a proof of QP feasibility.
        // Do not bypass tightened constraints if a reference lies outside them.
        revision_window_covered_=std::isfinite(revision_window_margin_) && revision_window_margin_>=0;
    }
    Eigen::Vector3d u_optimal, p_optimal, v_optimal, a_optimal, u_predict;
    if (task_recovery_enabled_) {
        if (!TaskRecoveryCommand(p_optimal,v_optimal,a_optimal,u_optimal)) {
            WriteLogTime(); cycle_lock.unlock(); return;
        }
        CmdPublish(p_optimal,v_optimal,a_optimal,u_optimal,false,false);
    } else {
    // calculate model predict control algorithm
    ros::Time mpc_start = ros::Time::now();
    {
        // X_0 and its source timestamp must describe the same accepted frame.
        std::lock_guard<std::mutex> lock(odom_mutex_);
        mpc_->SetStatus(odom_p_, odom_v_, odom_a_);
        mpc_state_stamp_ = odom_time_;
        acc_model_log_ = acc_model_estimate_;
    }
    mpc_ref_valid_ = false;
    mpc_ref_delay_ = 0.0;
    mpc_ref_stamp_ = ros::Time(0);
    // ★ 进入 HOLD 直通后不再每拍求解，改为每 10 拍试一次。
    //   原因：失败时 OsqpEigen 库自己那行 + mpc.cpp 的状态行都是未限流的，实测
    //   ~200 行/s 持续几十秒；同刻 land_watchdog 报 `pos_cmd 断流 1.35 s`（疑 stdout
    //   阻塞了定时器线程）。若这种断流发生在 TRACKING，bridge 的
    //   command_timeout=0.25 s 会直接 HOLD 并 1 s 后降落。
    bool skip_solve = false;
    if (mpc_fail_hold_ticks_ > 0 && mpc_fail_count_ >= mpc_fail_hold_ticks_) {
        mpc_hold_skip_++;
        skip_solve = (mpc_hold_skip_ % 10) != 0;
    }
    if (task_safety_enabled_ && !TaskMayPublish()) { cycle_lock.unlock(); return; }
    bool success_flag = skip_solve ? false : mpc_->Run();
    log_times_[3] = (ros::Time::now() - mpc_start).toSec() * 1000.0;
    mpc_ok_ = success_flag;
    if(m3_enabled_ && !success_flag) {
        M3Fault("qp_solver_rejected");
        WriteLogTime();cycle_lock.unlock();return;
    }
    if (!success_flag) {
        event_bits_ |= EV_MPC_INFEASIBLE;
        mpc_bad_total_++;
        if (task_safety_enabled_) {
            ++mpc_fail_count_;
            TaskFault("MPC QP invalid or failed");
            WriteLogTime();
            cycle_lock.unlock();
            return;  // Never read GetOptimCmd from the previous solution.
        }
    }

    Eigen::MatrixXd A1, B1;
    Eigen::VectorXd x_optimal = mpc_->X_0_;
    if(m3_enabled_ && success_flag && !M3CheckSolvedPlan()) {
        WriteLogTime();cycle_lock.unlock();return;
    }
    if (success_flag) {
        sim_braking_=false;
        mpc_bad_streak_ = 0;   // 连续失败计数复位
        last_mpc_time_ = ros::Time::now();
        mpc_fail_count_ = 0;   // 求解成功，复位无解计数（见下面 else 分支的 HOLD 保护）
        mpc_hold_skip_ = 0;    // 同时复位“跳拍试解”计数器
        // Historical look-ahead belongs only to the legacy MPC path.
        for (int i=0;i<=ctrl_delay_/mpc_->MPC_STEP;++i) {
            mpc_->GetOptimCmd(u_optimal,i);
            mpc_->SystemModel(A1,B1,mpc_->MPC_STEP);
            x_optimal=A1*x_optimal+B1*u_optimal;
        }
        mpc_ctrl_index_=ctrl_delay_/mpc_->MPC_STEP;

        p_optimal << x_optimal(0,0), x_optimal(1,0), x_optimal(2,0);
        v_optimal << x_optimal(3,0), x_optimal(4,0), x_optimal(5,0);
        a_optimal << x_optimal(6,0), x_optimal(7,0), x_optimal(8,0);
        // 发布口径：perfect_simu（理想跟随/实飞 cmd_publish_predicted）→ p_optimal；
        // 否则 → 实测位置 + v/a 前馈（林地/走廊动力学仿真的原行为）。
        if (!(perfect_simu_flag_ || cmd_publish_predicted_))
            CmdPublish(odom_p_, v_optimal, a_optimal, u_optimal);
        else
            CmdPublish(p_optimal, v_optimal, a_optimal, u_optimal);

        std::vector<Eigen::Vector3d> path;
        x_optimal = mpc_->X_0_;
        for (int i = 0; i < mpc_->MPC_HORIZON; i++) {
            mpc_->GetOptimCmd(u_predict, i);
            mpc_->SystemModel(A1, B1, mpc_->MPC_STEP);
            x_optimal = A1 * x_optimal + B1 * u_predict;
            path.push_back(Eigen::Vector3d(x_optimal(0,0), x_optimal(1,0), x_optimal(2,0)));
        }
        MPCPathPublish(path);
    } else if(sim_failure_brake_) {
        // Simulation-only bounded backup. Level attitude alone cannot remove
        // horizontal velocity. Keep the original mission goal and ask A* for
        // a fresh path while decelerating, rather than replaying stale jerk.
        const ros::Time now=ros::Time::now();
        const auto bounds=mpc_->MotionBounds();
        const Eigen::Vector3d a_low=bounds.a_min.cwiseMax(Eigen::Vector3d(-3.0,-3.0,-3.0));
        const Eigen::Vector3d a_upp=bounds.a_max.cwiseMin(Eigen::Vector3d(3.0,3.0,2.5));
        const Eigen::Vector3d u_low=bounds.j_min.cwiseMax(Eigen::Vector3d::Constant(-10.0));
        const Eigen::Vector3d u_upp=bounds.j_max.cwiseMin(Eigen::Vector3d::Constant(10.0));
        if(!sim_braking_) {
            sim_brake_acc_=mpc_->X_0_.tail<3>().cwiseMax(a_low).cwiseMin(a_upp);
            sim_brake_z_=std::max(0.5,odom_p_.z());
            sim_brake_at_=now-ros::Duration(dt_);
            sim_braking_=true;
        }
        const double brake_dt=std::max(.001,std::min(.03,(now-sim_brake_at_).toSec()));
        Eigen::Vector3d target=-2.0*odom_v_;
        if(sim_rejoin_gain_>0 && nav_flag_ && ref_p_.allFinite())
            target.head<2>()+=sim_rejoin_gain_*(ref_p_-odom_p_).head<2>();
        target.z()=2.0*(sim_brake_z_-odom_p_.z())-1.6*odom_v_.z();
        target=target.cwiseMax(a_low).cwiseMin(a_upp);
        const Eigen::Vector3d change=(target-sim_brake_acc_).cwiseMax(u_low*brake_dt)
                                                                .cwiseMin(u_upp*brake_dt);
        sim_brake_acc_+=change;
        sim_brake_at_=now;
        u_optimal=change/brake_dt;
        a_optimal=sim_brake_acc_;
        p_optimal=odom_p_;
        v_optimal=odom_v_;
        ++mpc_bad_streak_;
        event_bits_|=EV_MPC_BRAKE;
        if((now-sim_brake_replan_at_).toSec()>.15 && !follow_path_.empty()) {
            replan_flag_=true;
            sim_brake_replan_at_=now;
        }
        CmdPublish(p_optimal,v_optimal,a_optimal,u_optimal,false,false);
    } else {
        mpc_bad_streak_++;    // 连续失败计数（≥10 期切安全悬停，防“越落越没推力”正反馈）
        mpc_fail_count_++;    // 实飞补丁九：连续无解计数（≥mpc_fail_hold_ticks_ 切 HOLD；仿真默认 0=关）
        // ⚠ MPC 无解（QP Primal Infeasible）时的行为。原逻辑是"回放上一拍解的下一个 u"
        // （开环）：无人机既不会刹车、也不会朝走廊收敛，会沿旧解一直飞走 —— 实测"点第二个
        // 目标后飘走 / 飞出走廊"就是这个。所以连续无解超过 mpc_fail_hold_ticks_ 拍后改为
        // **位置保持直通**：位置指令 = 当前实测位置、v/a = 0，完全不经过 QP；同时清掉路径，
        // 让下一拍走悬停分支（每拍以实测位置重建走廊）。position 模式下 CF 会就地刹停。
        mpc_fail_count_++;
        if (mpc_fail_hold_ticks_ > 0 && mpc_fail_count_ >= mpc_fail_hold_ticks_) {
            if (mpc_fail_count_ == mpc_fail_hold_ticks_) {
                trajectory_id_++;  // 新轨迹新 id（bridge 处于 WAITING 时也能凭它完成接管）
                // ★ 锚点只在进入 HOLD 时取一次，之后**固定不动**。若每拍都取“当前实测位置”，
                //   position 模式下 setpoint 会跟着飞机跑 → 位置误差恒为 0 → 根本不会刹车
                //   （实测：切 HOLD 后飞机仍以 0.5~0.7 m/s 飘走）。固定锚点让位置误差随漂移
                //   增大，CF 位置环才会减速并把飞机拉回来。
                hold_anchor_ = odom_p_;
                // ★ HOLD 锚点不得低于围栏下限附近（实测降落时锚点落到 0.03，
                //   已在围栏下限 0.20 之下 —— our-IPC 会主动把点带到围栏以下）
                if (hold_anchor_.z() < anchor_z_min_) hold_anchor_.z() = anchor_z_min_;
                ROS_ERROR("\033[41;37m[MPC] infeasible for %d ticks -> HOLD at (%.2f %.2f %.2f) \033[0m",
                          mpc_fail_count_, hold_anchor_.x(), hold_anchor_.y(), hold_anchor_.z());
            }
            goal_p_ = hold_anchor_;   // 悬停分支（下一拍）也以这个锚点为目标
            yaw_r_ = yaw_;            // 保持当前航向
            follow_path_.clear();     // 下一拍转悬停分支（重建当前点走廊）
            astar_index_ = 0;
            new_goal_flag_ = false;
            replan_flag_ = false;
            Eigen::Vector3d zero3 = Eigen::Vector3d::Zero();
            u_optimal = zero3;
            a_optimal = zero3;
            // 同上：无解 HOLD 发固定锚点，本身就会刹车（实测「切 HOLD 后还在飘」就是因为
            // 以前锚点跟着实测位置跑）；v/a 不限速，要立刻发 0（补丁二十）。
            CmdPublish(hold_anchor_, zero3, zero3, zero3, false, false);
        } else {
            double delta_t = (ros::Time::now()-last_mpc_time_).toSec();
            if (delta_t >= mpc_->MPC_STEP) {
                mpc_ctrl_index_ += delta_t / mpc_->MPC_STEP;
                last_mpc_time_ = ros::Time::now();
            }
            mpc_->GetOptimCmd(u_optimal, mpc_ctrl_index_);
            // std::cout << "index: " << mpc_ctrl_index_ << " u_optimal:" << u_optimal.transpose() << std::endl;
            // std::cout << "x_0: " << mpc_->X_0_.transpose() << std::endl << std::endl;
            mpc_->SystemModel(A1, B1, mpc_->MPC_STEP);
            x_optimal = A1 * mpc_->X_0_ + B1 * u_optimal;
            // ---- 修复（研究版保留）：MPC 连续失败的安全悬停 ----
            // 失败外推继承 X_0（含实测加速度 odom_a）——下落时 odom_a≈-g，加 Gravity_
            // 后指令≈ 0 推力，形成“越落越没推力”正反馈（窄通道实测：若连续失败
            // 直接坠机/发散）。连续失败 ≥10 期（0.1 s）后把期望运动加速度项清零
            // （等价指令 = 重力补偿 → 水平悬停），直至求解恢复重入正常外推。
            if (mpc_bad_streak_ >= 10) {
                x_optimal(6, 0) = 0.0;
                x_optimal(7, 0) = 0.0;
                x_optimal(8, 0) = 0.0;
            }
            p_optimal << x_optimal(0,0), x_optimal(1,0), x_optimal(2,0);
            v_optimal << x_optimal(3,0), x_optimal(4,0), x_optimal(5,0);
            a_optimal << x_optimal(6,0), x_optimal(7,0), x_optimal(8,0);
            // 发布口径：perfect_simu（理想跟随/实飞 cmd_publish_predicted）→ p_optimal；
            // 否则 → 实测位置 + v/a 前馈（林地/走廊动力学仿真的原行为）。
            if (!(perfect_simu_flag_ || cmd_publish_predicted_))
                CmdPublish(odom_p_, v_optimal, a_optimal, u_optimal);
            else
                CmdPublish(p_optimal, v_optimal, a_optimal, u_optimal);
        }
    }
    
    } // legacy solver/output path

    // p_opt_log_ = MPC 一步最优位置（x_optimal 前三维）。它来自
    // A1*mpc_->X_0_ + B1*u_optimal，而 X_0_ 是由实测状态灌入的 ⇒
    // p_optimal ≈ odom_p_ + v·Δt + ½a·Δt²，只比实测多一个前向增量。
    // 因此它是「可行参考」，不是参考轨迹，不能拿它当跟踪基准。
    p_opt_log_ = p_optimal;

    // ---- 2026-11-13 口径修正：e_track_ 不再在这里赋值 ----
    // 旧实现 `e_track_ = odom_p_ - p_optimal;` 是拿实测状态减去它自己的一步外推，
    // 结果 ≈ −(v·Δt + ½a·Δt²)。实测（v6 架次 2，nav=1 的 1184 行）：
    //     |e_track_old| / |v| 中位 0.1035 s（p10 0.1014，p90 0.1054）
    //   而 MPC_STEP = 0.1 s（mpc.h:108）⇒ 这个量就是 **|v|·Δt**，多出的 ~3.5%
    //   正是 ½a·Δt²。也就是说它记录的是「指令速度」，不是「跟踪质量」：
    // 悬停时恒 0（MPC 无解分支更是直接 p_optimal = odom_p_ ⇒ 严格 0），
    //   巡航时随速度线性增长。量级恰好和真实跟踪误差同一数量级，所以才一直没人发现。
    // 后果有两个，且都是静默的：track_err_limit（默认 0.25 m，对应 2.5 m/s）
    // 永远不会触发；日志列 ex/ey/ez 也无法用来标定 r_track。
    // 现在的口径见上面的路径分支：e_track_ = odom_p_ - follow_path_[astar_index_]，
    // 悬停/无路径时为 NaN。P5-C/D 需要的「时变参考因果残差」另有其列：
    // same_time_ex/ey/ez（PublishedPlanHistory 的 observed − predicted，由
    // consistency/align_previous_plan 控制），与本列互不替代。
    dist_goal_ = (odom_p_ - goal_p_).norm();

    ros::Time df_start = ros::Time::now();
    if(!m3_enabled_) estimateThrustModel(imu_a_);
    applyTubeConservatism();
    a_optimal = a_optimal + Gravity_;
    if (tracking_ctrl_.params().protection_enabled && a_optimal.norm() < tc_acc_min_) {
        event_bits_ |= EV_PROTECT;
        if (task_safety_enabled_) {
            TaskFault("degenerate flatness acceleration");
            cycle_lock.unlock();
            return;
        }
    } else {
        ComputeThrust(a_optimal);
        ConvertCommand(a_optimal, u_optimal);
    }

    // ---- 执行侧诊断：记录发布前的原始指令并判定饱和（不改变原控制律）----
    thrust_log_ = thrust_;
    rate_max_log_ = rate_.cwiseAbs().maxCoeff();
    if (thrust_log_ < 0.08 || thrust_log_ > 0.9) {
        event_bits_ |= EV_THRUST_SAT;
        sat_total_++;
    }
    if (rate_max_log_ > rate_limit_) {
        event_bits_ |= EV_RATE_SAT;
        sat_total_++;
    }
    // e_track_ 无参考时为 NaN（NaN 比较恒假，这里显式写出来是为了让语义可读：
    // "没有参考"不等于"跟踪超限"）。
    if (nav_flag_ && e_track_.norm() > track_err_limit_) event_bits_ |= EV_TRACK_ERR;

    // ---- TrackingController（姿态反馈 + 限幅保护；开关全关时 bit 级透传）----
    our_ipc::TrackingOutput tc_out = tracking_ctrl_.compute(u_q_, rate_, odom_q_, thrust_);
    if (task_safety_enabled_ && (!u_q_.coeffs().allFinite() || !a_optimal.allFinite() ||
                                !rate_.allFinite() || !std::isfinite(thrust_))) {
        TaskFault("non-finite flatness output");
        cycle_lock.unlock();
        return;
    }
    if (tc_out.rate_clamped || tc_out.thrust_clamped) event_bits_ |= EV_PROTECT;

    ros::Time pub_now = ros::Time::now();
    const bool revision_published=BodyrateCtrlPub(tc_out.omega_cmd, tc_out.thrust_cmd, pub_now);
    m3_published_=revision_published;
    if(revision_published)
        timed_thrust_.push(std::pair<ros::Time, double>(pub_now, tc_out.thrust_cmd));
    if(revision_align_ && revision_published && mpc_ok_) {
        const auto plan=task_recovery_enabled_?task_published_plan_:mpc_->CopyPlan(0.,mpc_state_stamp_.toSec());
        revision_history_.add(plan,pub_now.toSec(),++revision_plan_id_);
    }
    while (timed_thrust_.size() > 100) {
        timed_thrust_.pop();
    }
    log_times_[4] = (ros::Time::now() - df_start).toSec() * 1000.0;

    // ---- 实验日志：本周期 TimerCallback 全程耗时（含五段分类之外的其余开销）----
    cycle_total_ms_ = (ros::Time::now() - t_start).toSec() * 1000.0;
    WriteLogTime();

    cycle_lock.unlock();
}

void PlannerClass::GenerateAPolytope(Eigen::Vector3d p1, Eigen::Vector3d p2, Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, uint8_t index)
{
    // 的走廊复用率由本计数与 sfc_reuse 列统计
    sfc_calls_cycle_++;
    sfc_total_++;
    // 精确统计多面体生成耗时（含可视化）：所有 return 路径经 RAII 自动累加
    const ros::Time sfc_gen_start = ros::Time::now();
    struct SfcGenGuard {
        const ros::Time& t0;
        double& acc;
        SfcGenGuard(const ros::Time& t, double& a) : t0(t), acc(a) {}
        ~SfcGenGuard() { acc += (ros::Time::now() - t0).toSec() * 1000.0; }
    } sfc_gen_guard(sfc_gen_start, sfc_gen_ms_);
    planes.resize(0, 4);
    ros::Time start_t = ros::Time::now();
    // SFC 边界盒（emvp 的 bd）：x/y 半边长相对走廊起点 p1，z 为绝对上下限。
    // ⚠ 点云为空时下面直接把这个盒当走廊返回（planes = 盒的 6 个面），所以默认
    //   ±10 m 在无点云时会画出巨大的走廊，同时等于把 MPC 的可行域放到 ±10 m。
    //   参数见 param_real.yaml 的 sfc_box_*（小场地 调小）。
    //   ⚠ 注意 bd 还要求种子线段两端都在盒内（否则 emvp 返回 false → 走廊为空），
    //   所以 x/y 半边长必须大于种子的最大长度（≈ MPC_HORIZON*ref_dis*path_dis）。
    Eigen::Vector3d box_max(sfc_box_xy_, sfc_box_xy_, sfc_box_z_max_), box_min(-sfc_box_xy_, -sfc_box_xy_, sfc_box_z_min_);

    Eigen::Matrix<double, 6, 4> bd;
    bd.setZero();
    bd(0, 0) = 1.0;
    bd(1, 0) = -1.0;
    bd(2, 1) = 1.0;
    bd(3, 1) = -1.0;
    bd(4, 2) = 1.0;
    bd(5, 2) = -1.0;
    bd(0, 3) = -p1.x()-box_max.x();
    bd(1, 3) =  p1.x()+box_min.x();
    bd(2, 3) = -p1.y()-box_max.y();
    bd(3, 3) =  p1.y()+box_min.y();
    bd(4, 3) = -box_max.z();
    bd(5, 3) = +box_min.z();

    Polytope p;
    // sfc_box_* 围成的方块（Ax + By + Cz + D = 0）。两种用途：
    //   ① 点云为空 —— 盒本身就是走廊；
    //   ② emvp 失败 —— 兜底，避免返回空走廊（空走廊 = mpc_.T 为空 = 这一拍没有走廊约束）
    auto box_planes = [&]() {
        planes.resize(6, 4);
        planes.row(0) <<  1,  0,  0, -p1.x()-box_max.x();
        planes.row(1) <<  0,  1,  0, -p1.y()-box_max.y();
        planes.row(2) <<  0,  0,  1, -box_max.z();
        planes.row(3) << -1,  0,  0,  p1.x()+box_min.x();
        planes.row(4) <<  0, -1,  0,  p1.y()+box_min.y();
        planes.row(5) <<  0,  0, -1,  box_min.z();
    };
    if (local_pc_.empty()) { // 障碍物点云为空：直接返回 sfc_box_* 围成的方块当走廊
        box_planes();
        return ; 
    }
    Eigen::Map<const Eigen::Matrix<double, 3, -1, Eigen::ColMajor>> pp(local_pc_[0].data(), 3, local_pc_.size());

    bool success = emvp::emvp(bd, pp, p1, p2, p, sfc_dis_, false, 1);
    if (success) {
        sfc_fault_.fired(false,TaskSteadyNow());
        // index 0 = 当前段走廊（带 DELETEALL 清屏后重画）；index 1 = 覆盖 horizon 远段的
        // 长走廊（叠加显示）；index >= 2 = 只给 MPC 用的兜底走廊，不发布可视化
        if (index == 0) p.Visualize(sfc_pub_, "emvp", true);
        else if (index == 1) p.Visualize(sfc_pub_, "emvp", false);
        planes = p.GetPlanes();
    } else {
        if (index == 1) {
            // ⚠ 远段长走廊（index==1）失败必须**保持空**：调用方那段重试循环靠
            // `long_planes.rows() > 0` 判断，空 → 继续试更短的种子（上游设计）。
            // 若这里返回盒，循环会提前 break，把"可能够不到的远段盒"当成走廊 → QP 更容易不可行。
            ROS_WARN_THROTTLE(1.0, "\033[33m[SFC] emvp failed (long sfc), keep empty to retry shorter seed \033[0m");
            planes.resize(0, 4);
        } else {
            // index 0 / >=2（走廊原点 = 实测位置或最近路径点）：失败时返回盒本身。
            // 原代码 p.Reset() 后 planes 为空 → SetFSC 加 0 行 → mpc_.T 为空 →
            // Run() 里 add_sfc_flag=false → 这一拍 MPC 完全没有走廊约束（自由飞行）。
            // 盒以实测位置为中心，必然包含飞机与 horizon 参考点，比"无约束"安全得多。
            ROS_WARN_THROTTLE(1.0, "\033[33m[SFC] emvp failed (%.2f %.2f %.2f)->(%.2f %.2f %.2f), fall back to sfc_box \033[0m",
                              p1.x(), p1.y(), p1.z(), p2.x(), p2.y(), p2.z());
            if (task_safety_enabled_ && sfc_fault_.fired(true,TaskSteadyNow()))
                TaskFault("SFC generation failed with obstacles");
            box_planes();
        }
    }
}

void PlannerClass::PathReplan(bool extend)
{
    replan_total_++;
    trajectory_id_++;   // 实飞补丁 3.4：重规划 = 新轨迹 id（bridge 接管语义）
    astar_path_.clear();
    waypoints_.clear();
    follow_path_.clear();

    Eigen::Vector3d start_p, end_p;
    start_p = odom_p_;
    // start_p = odom_p_ + odom_v_ * 0.1;
    if (extend) {
        local_astar_->SetCenter(Eigen::Vector3d(odom_p_.x(), odom_p_.y(), 0.0));
    } else {
        // ROS_WARN("[MPC FSM]: Replan!");
    }
    local_astar_->setObsVector(local_pc_, expand_dyn_);

    bool add_goal_flag = false;
    end_p = goal_p_;
    double delta_x = goal_p_.x() - odom_p_.x();
    double delta_y = goal_p_.y() - odom_p_.y();
    if (std::fabs(delta_x) > map_upp_.x() || std::fabs(delta_y) > map_upp_.y()) {
        add_goal_flag = true;
        if (std::fabs(delta_x) > std::fabs(delta_y)) {
            end_p.x() = odom_p_.x() + (delta_x/std::fabs(delta_x)) * (map_upp_.x() - resolution_);
            end_p.y() = odom_p_.y() + ((map_upp_.x() - resolution_)/std::fabs(delta_x)) * delta_y;
        } else {
            end_p.x() = odom_p_.x() + ((map_upp_.y() - resolution_)/std::fabs(delta_y)) * delta_x;
            end_p.y() = odom_p_.y() + (delta_y/std::fabs(delta_y)) * (map_upp_.y() - resolution_);
        }
    }
    if(planar_navigation_)start_p.z()=end_p.z(); // Explicit fixed-height simulation navigation.
    // std::cout << "odom: " << odom_p_.transpose() << " end_p: " << end_p.transpose() << std::endl;

    int point_num = 8;
    double r = expand_fix_ / 2;
    if (local_astar_->CheckStartEnd(start_p) == false) {
        ROS_INFO("\033[41;37m start point in obstacle \033[0m");
        while (true) {
            bool flag = false;
            for(int i = 0; i < point_num; i++) {
                Eigen::Vector3d pt;
                pt << start_p.x() + r*sin(M_PI*2*i/point_num), start_p.y() + r*cos(M_PI*2*i/point_num), start_p.z();
                double dis_min = 10000.0;
                double dis = (odom_p_ - pt).norm();
                if(local_astar_->CheckStartEnd(pt) == true && dis < dis_min) {
                    dis_min = dis;
                    start_p = pt;
                    flag = true;
                }
            }
            if (flag) {
                ROS_INFO("\033[1;32m Change start goal! %f %f %f\033[0m", start_p.x(), start_p.y(), start_p.z());
                break;
            }
            r += expand_fix_ / 2;
        }
    }
    r = expand_fix_ / 2;
    if (local_astar_->CheckStartEnd(end_p) == false) {
        ROS_INFO("\033[41;37m end point in obstacle \033[0m");
        while (true) {
            bool flag = false;
            for(int i = 0; i < point_num; i++) {
                Eigen::Vector3d pt;
                pt << end_p.x() + r*sin(M_PI*2*i/point_num), end_p.y() + r*cos(M_PI*2*i/point_num), end_p.z();
                double dis_min = 10000.0;
                double dis = (odom_p_ - pt).norm();
                if(local_astar_->CheckStartEnd(pt) == true && dis < dis_min) {
                    dis_min = dis;
                    end_p = pt;
                    flag = true;
                }
            }
            if (flag) {
                ROS_INFO("\033[1;32m Change end goal! %f %f %f\033[0m", end_p.x(), end_p.y(), end_p.z());
                break;
            }
            r += expand_fix_ / 2;
        }
    }

    bool search_flag = local_astar_->SearchPath(start_p, end_p);
    if (search_flag) {
        local_astar_->GetPath(astar_path_);
        if(planar_navigation_)for(auto& p:astar_path_)p.z()=end_p.z();
        AstarPublish(astar_path_, 0, 0.1);

        local_astar_->FloydHandle(astar_path_, waypoints_);
        // waypoints_.insert(waypoints_.begin(), odom_p_);
        // ⚠ 目标超出 A* 地图（|Δ| > map_upp → add_goal_flag）时，A* 只能搜到地图边界，这里补
        //   一段"边界点 → 真实目标"的直线。原代码只查端点 free、**不查这条直线是否穿障**
        //   （墙在无人机 ±3.5 m 内是看得见的）→ 可能直接穿墙飞过去撞墙。现在重查，穿障就
        //   把目标改判为 A* 可达的边界点（飞机停在边界点悬停，并在日志里说明）。
        // ⚠ A* 返回的 waypoints_ 末端是**栅格节点**，不是 goal_p_。resolution=0.1 时末端残差
        //   上限 0.1/2*sqrt(2)=7.07 cm。目标落在地图内时 add_goal_flag 为 false，上面那套
        //   逻辑不会补最后一段 → 参考轨迹停在栅格节点上，末端位移被量化。三个 15 cm 目标
        //   架次实测 ref-goal 3.35/4.10/3.29 cm 正是该量化残差（见
        //   terminal planning error handling）。
        //   因此把"补真实目标点"从 add_goal_flag 门控里拿出来：只要 goal 自身 free、且
        //   A* 末端 → goal 的直线无障碍，就把真实目标接到末端；不满足时严格维持原行为
        //   （地图外则告警并停在边界点，地图内则与改动前一样停在栅格节点）。
        if (local_astar_->CheckPoint(goal_p_)) {
            const double tail_gap = (waypoints_.back() - goal_p_).norm();
            if (local_astar_->CheckLineObstacleFree(waypoints_.back(), goal_p_)) {
                if (tail_gap > 1e-6) {
                    waypoints_.push_back(goal_p_);
                    ROS_INFO("[Goal] appended exact goal %.3f %.3f %.3f after the A* node "
                             "(grid tail %.3f m, in_map=%d)",
                             goal_p_.x(), goal_p_.y(), goal_p_.z(), tail_gap,
                             add_goal_flag ? 0 : 1);
                }
            } else if (add_goal_flag) {
                ROS_WARN("\033[41;37m[Goal] %.2f %.2f %.2f is outside the A* map and the direct leg is "
                         "NOT obstacle-free -> hold at the A* end point (%.2f %.2f %.2f) instead\033[0m",
                         goal_p_.x(), goal_p_.y(), goal_p_.z(),
                         waypoints_.back().x(), waypoints_.back().y(), waypoints_.back().z());
                goal_p_ = waypoints_.back();
            }
        }
        AstarPublish(waypoints_, 1, 0.1);

        for (int i = 0; i < waypoints_.size()-1; i++) {
            Eigen::Vector3d vector = waypoints_[i+1] - waypoints_[i];
            int num = vector.norm() / path_dis_; // Insert a point every 0.1m (adjust)
            for (int j = 0; j < num; j++) {
                Eigen::Vector3d pt = waypoints_[i] + vector * j / num;
                follow_path_.push_back(pt);
            }
        }
        follow_path_.push_back(waypoints_.back());
        AstarPublish(follow_path_, 2, path_dis_);
    } else {
        ROS_INFO("\033[41;37m No path! Stay at current point! \033[0m");
        follow_path_.push_back(odom_p_);
    }

    geometry_msgs::PoseStamped msg;
    msg.header.frame_id = "world";
    msg.header.stamp = ros::Time::now();
    msg.pose.position.x = follow_path_.back().x();
    msg.pose.position.y = follow_path_.back().y();
    msg.pose.position.z = follow_path_.back().z();    
    goal_pub_.publish(msg);

    ros::Time now = ros::Time::now();
    local_astar_->Reset(); // reset astar data at the end
    // std::cout << "astar reset time is: " << (ros::Time::now() - now).toSec()*1000 << " ms. " << std::endl;

    // ---- 阶段1：任何重规划都使 SFC 缓存失效（路径版本号 +1）----
    path_version_++;
}

void PlannerClass::GoalCallback(const geometry_msgs::PoseStampedConstPtr& msg)
{
    std::unique_lock<std::mutex> task_timer_lock(timer_mutex_, std::defer_lock);
    if (task_safety_enabled_) {
        task_timer_lock.lock();
        if (!TaskMayPublish()) return;
        if(task_recovery_enabled_ && task_holding_) {
            ROS_WARN("[task recovery] goal rejected during fixed-anchor HOLD"); return;
        }
        {
            std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
            if (!task_safety_.acceptsGoal()) {
                ROS_WARN("[task CTBR] goal rejected: enter TRACKING or use SHADOW preview first"); return;
            }
        }
        const Eigen::Vector3d goal(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
        if (!goal.allFinite() || (msg->header.frame_id != "world" && msg->header.frame_id != "/world")) {
            ROS_WARN("[task CTBR] goal rejected: finite world coordinates required"); return;
        }
    }
    if (bodyrate_reference_) {
        std::lock_guard<std::mutex> timer_lock(timer_mutex_);
        std::string bridge_state;
        { std::lock_guard<std::mutex> lock(bridge_state_mutex_); bridge_state=bridge_state_last_; }
        if (mode_!=Command || (!simu_flag_ && bridge_state!="TRACKING")) {
            ROS_WARN("[mode2 P1] goal rejected: enter TRACKING first"); return;
        }
        if (msg->header.frame_id!="world" && msg->header.frame_id!="/world") {
            ROS_WARN("[mode2 P1] goal rejected: frame must be world"); return;
        }
        Eigen::Vector3d goal(msg->pose.position.x,msg->pose.position.y,msg->pose.position.z);
        // RViz ground clicks mean hold current reference altitude, not a hidden climb.
        if (goal.z()==0.0) goal.z()=mode2_controller_.reference().goal().z();
        std::vector<double> low,high;
        if (ros::param::get("/ego_crazyswarm_bridge/geofence_min",low) &&
            ros::param::get("/ego_crazyswarm_bridge/geofence_max",high) &&
            low.size()==3 && high.size()==3) {
            for(int i=0;i<3;++i) if(goal(i)<low[i]+.10 || goal(i)>high[i]-.10) {
                ROS_WARN("[mode2 P1] goal rejected: bridge geofence margin"); return;
            }
        }
        const auto state=Mode2StateSnapshot();
        const std::string reason=mode2_controller_.acceptGoal(goal,state,ros::Time::now().toSec());
        if (!reason.empty()) { ROS_WARN("[mode2 P1] goal rejected: %s",reason.c_str()); return; }
        goal_p_=goal;
        ++trajectory_id_;
        ROS_INFO("[mode2 P1] accepted smooth goal %.3f %.3f %.3f duration %.3f s",
                 goal.x(),goal.y(),goal.z(),mode2_controller_.reference().duration());
        return;
    }

    goal_mutex_.lock();

    static Eigen::Vector3d last_goal;
    static bool last_goal_valid = false;
    // 重新接管（进入 Command）后复位去重状态：否则点一个与上一段轨迹终点坐标
    // 完全相同的目标会被当作“重复目标”静默忽略（补丁 3.10）
    if (goal_dedup_reset_) {
        goal_dedup_reset_ = false;
        last_goal_valid = false;
    }
    Eigen::Vector3d new_goal(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

    if ((!last_goal_valid || last_goal != new_goal) && mode_ == Command) {
        // goal_p_ << msg->pose.position.x, msg->pose.position.y, goal_p_.z(); // 2d path searching
        goal_p_ << msg->pose.position.x, msg->pose.position.y, msg->pose.position.z;
        if (goal_p_.z() > map_upp_.z() - 0.5) goal_p_.z() = map_upp_.z() - 0.5;
        if (goal_p_.z() < 0.5) goal_p_.z() = 0.5;

        // ★ 围栏校验必须用**钳位后**的 goal_p_：RViz Goal3DTool 正常左键点击给的 z 就是 0
        //   （高度要“按住左键后再按住右键上下拖”，z_scale=50 px/m），而这里本来就把 z 钳到
        //   [0.5, map_z-0.5]。拿原始 z=0 去比围栏会把正常目标全部误拒。
        //   our-IPC 自己没有围栏：目标落在 bridge 电子围栏（绿框）外时 bridge 会 HOLDING →
        //   LAND_REQUESTED，所以在源头拦一下。围栏从 bridge 的 rosparam 读，bridge 未启动
        //   时读不到 → 跳过校验（台架不受影响）。
        //   另：日志一律用 ASCII —— 该终端显示不了中文，会用 ? 替代。
        bool outside = false;
        std::vector<double> gf_min, gf_max;
        if (ros::param::get("/ego_crazyswarm_bridge/geofence_min", gf_min) &&
            ros::param::get("/ego_crazyswarm_bridge/geofence_max", gf_max) &&
            gf_min.size() >= 3 && gf_max.size() >= 3) {
            const double m = 0.10;   // 留 10 cm 读数/跟踪余量
            outside = (goal_p_.x() < gf_min[0] + m || goal_p_.x() > gf_max[0] - m ||
                       goal_p_.y() < gf_min[1] + m || goal_p_.y() > gf_max[1] - m ||
                       goal_p_.z() < gf_min[2] + m || goal_p_.z() > gf_max[2] - m);
            if (outside) {
                ROS_ERROR("\033[41;37m[Goal] (%.2f %.2f %.2f) OUTSIDE bridge geofence "
                          "x[%.2f %.2f] y[%.2f %.2f] z[%.2f %.2f] -> REJECTED "
                          "(goal must be inside the green box in RViz)\033[0m",
                          goal_p_.x(), goal_p_.y(), goal_p_.z(),
                          gf_min[0], gf_max[0], gf_min[1], gf_max[1], gf_min[2], gf_max[2]);
            }
        }
        if (!outside) {
            task_goal_hold_entries_=0;
            new_goal_flag_ = true;
        }
    }
    last_goal = new_goal;
    last_goal_valid = true;

    goal_mutex_.unlock();
}

void PlannerClass::BridgeStateCallback(const std_msgs::StringConstPtr& msg)
{
    if (task_safety_enabled_) {
        std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
        task_safety_.bridgeState(msg->data, TaskSteadyNow());
        return;  // Task faults never enter the legacy position-only FREEZE.
    }
    // ★ 把 bridge 状态翻译成“冻结/恢复”请求，由 100 Hz 线程消费。
    //
    // 为什么需要：bridge 进入 `LAND_REQUESTED/LANDING/...`（或 HOLDING、SERVER_LOST）之后，
    // setpoint 出口就换成 bridge 自己的降落控制器了 —— rc 的 hover/command 都不再有权
    // 限。此时 our-IPC 若继续算 MPC，就是在追一架被 bridge 往下带的飞机：
    //   实测 p(-1.43 -2.75 0.08) v(0.02 0.04 -0.33) a(-0.69 0.37 0.63) —— 状态贴在
    //   v/a 限幅上 → QP 可行集退化 → Primal Infeasible → 20 拍后 HOLD，铺点取“当时
    //   实测位置” = z 0.03 m（已在围栏下限 0.20 之下）。
    // 冻结后只发一个安全锚点（v/a=0，z 钳到 anchor_z_min_），完全不算 MPC。
    const std::string s = msg->data;
    bool stop = false, resume = false;
    if (s.find("IDLE") != std::string::npos || s.find("TRACKING") != std::string::npos
        || s.find("WAITING") != std::string::npos) resume = true;          // 正常工况
    else if (s.find("LAND") != std::string::npos || s.find("TOUCHDOWN") != std::string::npos
             || s.find("MOTOR_STOP") != std::string::npos || s.find("HOLDING") != std::string::npos
             || s.find("EMERGENCY") != std::string::npos || s.find("SERVER_") != std::string::npos
             || s.find("APP_SHUTDOWN") != std::string::npos) stop = true;
    if (!stop && !resume) return;                                            // 其它状态不动
    bridge_state_mutex_.lock();
    bridge_state_last_ = s;
    bridge_stop_req_   = stop;
    bridge_state_mutex_.unlock();
}

void PlannerClass::BodyrateFeedbackCallback(const mavros_msgs::AttitudeTargetConstPtr& msg)
{
    // This is the bridge's downstream normalized command, after suppression
    // and clipping. Receipt is not proof of radio delivery or motor response.
    if (msg->type_mask != mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE) return;
    std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
    if (!bodyrate_thrust_history_.add(msg->header.stamp.toSec(), msg->thrust)) {
        ROS_WARN_THROTTLE(1.0, "[bodyrate model] invalid/out-of-order downstream thrust ignored");
    }
    else {
        if(!task_bodyrate_seen_) task_bodyrate_started_stamp_=msg->header.stamp.toSec();
        task_bodyrate_seen_=true;
    }
}

void PlannerClass::TaskHoverFeedbackCallback(const mavros_msgs::AttitudeTargetConstPtr& msg)
{
    const auto rejected=[this](const char* reason) {
        if(!task_preflight_diagnostics_) return;
        std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
        ++task_feedback_received_;++task_feedback_rejected_;task_feedback_reason_=reason;
    };
    if(msg->type_mask!=mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE ||
       !std::isfinite(msg->thrust) || msg->header.stamp.isZero()) { rejected("invalid_type_value_or_stamp");return; }
    const char* expected_frame=task_split_equilibrium_?"normalized_hover_input_receipt_time":"normalized_hover_observation_receipt_time";
    if(task_hover_equilibrium_init_ && msg->header.frame_id!=expected_frame) {
        rejected("wrong_observation_frame");return;
    }
    const double age=(ros::Time::now()-msg->header.stamp).toSec();
    if(age<0 || age>.35) { rejected("observation_age_out_of_bounds");return; }
    std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
    const bool accepted=!task_bodyrate_seen_ && task_hover_history_.add(msg->header.stamp.toSec(),msg->thrust);
    if(task_preflight_diagnostics_) {
        ++task_feedback_received_;
        if(accepted) { ++task_feedback_accepted_;task_feedback_last_stamp_=msg->header.stamp.toSec();task_feedback_reason_="accepted"; }
        else { ++task_feedback_rejected_;task_feedback_reason_=task_bodyrate_seen_?"bodyrate_already_seen":"invalid_or_out_of_order_history"; }
    }
}

void PlannerClass::TaskEquilibriumCallback(const mavros_msgs::AttitudeTargetConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
    ++task_equilibrium_received_;
    const double age=(ros::Time::now()-msg->header.stamp).toSec();
    if(msg->type_mask!=mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE ||
       msg->header.frame_id!="normalized_hover_equilibrium_window_mean_receipt_time" ||
       !std::isfinite(msg->thrust) || msg->header.stamp.isZero() || age<0 || age>.12 || task_bodyrate_seen_) return;
    if(task_equilibrium_history_.add(msg->header.stamp.toSec(),msg->thrust)) {
        ++task_equilibrium_accepted_;task_equilibrium_stamp_=msg->header.stamp.toSec();task_equilibrium_u_=msg->thrust;
    }
}

bool PlannerClass::TaskPrehoverInputsFresh(double now)
{
    if(!task_split_equilibrium_) return true; // Legacy path is unchanged.
    const double model_age=now-acc_model_estimate_.input.stamp_s;
    // A newly received raw packet must not refresh a model snapshot computed
    // from an older odometry/input pair. Gate the actual preview source too.
    if(!acc_model_estimate_.valid || model_age<0 || model_age>.12) return false;
    std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
    our_ipc::StampedThrust raw,mean;
    return !task_bodyrate_seen_ && task_hover_history_.atOrBefore(now,.12,raw)
        && task_equilibrium_history_.atOrBefore(now,.12,mean);
}

void PlannerClass::OdomCallback(const nav_msgs::OdometryConstPtr& msg)
{
    std::unique_lock<std::mutex> task_timer_lock(timer_mutex_, std::defer_lock);
    if (task_safety_enabled_ || revision_align_ || revision_budget_) task_timer_lock.lock();
    odom_mutex_.lock();
    // 位置合理性闸门（★ 2026-09-13 新增）：Nokov 刚体丢/误匹配标记时，位置会**成米级跳变**
    // （实测 0.3 s 内跳 0.8 m、odom_v 报 2.27 m/s、`[ODOM] jump 0.051 m in 0.010 s (5.12 m/s)`），
    // 而 position 模式下飞机物理上到不了这个速度。若照抄这种幻影状态，MPC 会全力朝幻影
    // 纠偏 → “飞机不受控制”（bridge 随后也会因 TF/odom 不一致而降落）。
    // 处理：跳跃超过阈值的帧**整帧丢弃**（保留上一帧好值），并置 odom_glitch_ 让 100 Hz 线程
    // 转一次“就地保持”。正常飞行 0.45 m/s → 单帧位移 4.5 mm ≪ odom_glitch_jump_min(0.02 m)，
    // 不会误触发；而 1 m/s 以上才判为跳变，留 2 倍以上余量。
    Eigen::Vector3d p_new(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    const Eigen::Vector3d v_new(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
                                msg->twist.twist.linear.z);
    const Eigen::Quaterniond odom_q_raw(
        msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    if ((bodyrate_reference_ || task_safety_enabled_) &&
        (!p_new.allFinite() || !v_new.allFinite() || !odom_q_raw.coeffs().allFinite() ||
         odom_q_raw.norm() < 0.90 || odom_q_raw.norm() > 1.10 ||
         msg->header.stamp.isZero() ||
         (odom_p_valid_ && msg->header.stamp <= odom_time_))) {
        ROS_WARN_THROTTLE(1.0, "[bodyrate model] invalid or non-increasing odometry frame dropped");
        odom_glitch_ = true;
        if (task_safety_enabled_ && odom_fault_.fired(true,TaskSteadyNow()))
            TaskFault("invalid or non-increasing odometry");
        odom_mutex_.unlock();
        return;
    }
    ros::Time odom_now = ros::Time::now();
    if (task_safety_enabled_) {
        const auto& limits = task_safety_.limits();
        const double age = (odom_now - msg->header.stamp).toSec();
        if ((msg->header.frame_id != "world" && msg->header.frame_id != "/world") ||
            age > limits.state_timeout || age < -limits.future_tolerance) {
            if(odom_fault_.fired(true,TaskSteadyNow()))
                TaskFault("odometry frame or timestamp invalid");
            odom_mutex_.unlock();
            return;
        }
    }
    if (std::fabs(p_new.x()) > 1000.0 || std::fabs(p_new.y()) > 1000.0 || std::fabs(p_new.z()) > 1000.0) {
        ROS_ERROR_THROTTLE(1.0, "\033[41;37m[ODOM] sentinel value %.1f %.1f %.1f (untracked rigid body) -> "
                                "frame DROPPED, HOLD at last good\033[0m",
                           p_new.x(), p_new.y(), p_new.z());
        odom_glitch_ = true;
        if (task_safety_enabled_ && odom_fault_.fired(true,TaskSteadyNow()))
            TaskFault("odometry sentinel value");
        odom_mutex_.unlock();
        return;
    }
    if (odom_p_valid_) {
        double dt = (odom_now - last_odom_wall_).toSec();
        // dt 下限 5 ms：Nokov 帧经 UDP 成批到达时回调间隔可能只有亚毫秒，直接用会
        // 把毫米级正常位移除成几十 m/s 的假速度（bridge 的旧差分版本踩过同一个坑）。
        double dt_eff = (dt > 0.005) ? dt : 0.005;
        double jump = (p_new - last_odom_p_).norm();
        double spd = jump / dt_eff;
        // ⚠ 跳变闸门只在实际飞行启用（动捕专有保护）：仿真速度 2~3 m/s 会超过 1 m/s
        //   阈值被误判成跳变 → 帧被丢弃 → 就地保持。实飞 param_real.yaml 置 true。
        if (odom_glitch_enable_ && jump > odom_glitch_jump_min_ && spd > odom_glitch_speed_max_) {
            ROS_ERROR_THROTTLE(1.0, "\033[41;37m[ODOM] IMPLAUSIBLE jump %.3f m in %.3f s (%.2f m/s) -> frame DROPPED, "
                                    "HOLD at last good (%.2f %.2f %.2f); check mocap rigid-body tracking\033[0m",
                               jump, dt, spd, odom_p_.x(), odom_p_.y(), odom_p_.z());
            odom_glitch_ = true;
            if (task_safety_enabled_ && odom_fault_.fired(true,TaskSteadyNow()))
                TaskFault("odometry position jump");
            odom_mutex_.unlock();
            return;                                  // 不更新 odom_p_/odom_v_/odom_time_
        }
        if (dt > 0.05) {                             // 只是断流（数值本身连续）
            ROS_WARN_THROTTLE(1.0, "\033[43;37m[ODOM] gap %.3f s (%.2f %.2f %.2f -> %.2f %.2f %.2f) "
                                   "- check odometry/mocap pose topic rate\033[0m",
                              dt, last_odom_p_.x(), last_odom_p_.y(), last_odom_p_.z(),
                              p_new.x(), p_new.y(), p_new.z());
        }
    }
    odom_fault_.fired(false,TaskSteadyNow());   // 这一帧过了全部检查，清计时
    last_odom_p_ = p_new;
    last_odom_wall_ = odom_now;
    odom_time_ = msg->header.stamp;  // Rejected frames must not refresh the state timestamp.
    odom_p_valid_ = true;
    odom_p_ = p_new;
    odom_v_ = v_new;
    // ★ S5（10-16）：动捕姿态 = 标记刚体姿态；右乘安装对齐修正得到机身姿态
    //   R_world_body = R_world_marker * C，默认 C=单位 = 不修正（行为同旧版）。
    //   修正值由地面多姿态加速度计数据拟合、官方工具全门限通过（见 takeover 文档 S5）。
    odom_q_ = (odom_q_raw * mocap_body_align_q_).normalized();
    if (bodyrate_reference_) {
        acc_model_estimate_ = our_ipc::BodyrateAccelerationEstimate();
        {
            std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
            acc_model_estimate_.valid = bodyrate_thrust_history_.atOrBefore(
                odom_time_.toSec(), bodyrate_model_max_age_, acc_model_estimate_.input);
        }
        if (acc_model_estimate_.valid) {
            acc_model_estimate_.age_s = odom_time_.toSec() - acc_model_estimate_.input.stamp_s;
            acc_model_estimate_.acceleration = bodyrate_thrust_model_.worldAcceleration(
                odom_q_, acc_model_estimate_.input.thrust);
        }
        // Before takeover, or with no fresh downstream input, use an explicit
        // unknown/zero prior. Future MPC tracking must gate on valid, not treat
        // this as a measured zero acceleration. The fixed-point loop does not
        // use odom_a_ for force/attitude control.
        odom_a_ = acc_model_estimate_.acceleration;
    } else if(task_state_enabled_) {
        const bool estimate_valid=task_velocity_acc_.add(odom_time_.toSec(),odom_v_,task_velocity_window_);
        if(estimate_valid) odom_a_=task_velocity_acc_.acceleration;
        else odom_a_.setZero();  // Unknown startup prior; task entry gates on valid.
        acc_model_estimate_=our_ipc::BodyrateAccelerationEstimate();
        acc_model_estimate_.valid=estimate_valid;
        acc_model_estimate_.acceleration=odom_a_;
        our_ipc::StampedThrust matched;
        bool stable=false,prehover_source=false;
        {
            std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
            const bool use_hover=task_hover_feedback_enabled_ && (!task_bodyrate_seen_ || odom_time_.toSec()<task_bodyrate_started_stamp_);
            prehover_source=use_hover;
            const auto& history=use_hover?task_hover_history_:bodyrate_thrust_history_;
            stable=history.stableBefore(odom_time_.toSec(),task_stable_window_,.002,matched,
                task_preflight_diagnostics_?&task_hover_history_check_:nullptr);
        }
        if(stable) {
            acc_model_estimate_.input=matched;
            acc_model_estimate_.age_s=odom_time_.toSec()-matched.stamp_s;
        }
        our_ipc::StampedThrust causal;
        bool causal_valid=false;
        our_ipc::StampedThrust equilibrium;
        bool equilibrium_valid=false;
        {
            std::lock_guard<std::mutex> lock(bodyrate_model_mutex_);
            const bool use_hover=task_hover_feedback_enabled_ && (!task_bodyrate_seen_ || odom_time_.toSec()<task_bodyrate_started_stamp_);
            const auto& history=use_hover?task_hover_history_:bodyrate_thrust_history_;
            causal_valid=history.atOrBefore(odom_time_.toSec(), .12, causal);
            if(task_split_equilibrium_)
                equilibrium_valid=task_equilibrium_history_.atOrBefore(odom_time_.toSec(),.12,equilibrium);
        }
        const bool initialization_input_valid=task_split_equilibrium_?(equilibrium_valid && causal_valid):stable;
        const our_ipc::StampedThrust& initialization_input=task_split_equilibrium_?equilibrium:matched;
        const Eigen::Vector3d axis=odom_q_*Eigen::Vector3d::UnitZ();
        const double stamp=odom_time_.toSec();
        const double elapsed=task_last_scale_stamp_>0?stamp-task_last_scale_stamp_:0;
        task_last_scale_stamp_=stamp;
        if(task_preflight_diagnostics_) {
            task_init_axis_z_=axis.z();task_init_speed_=odom_v_.norm();task_init_elapsed_=elapsed;
            task_init_reason_=!task_hover_equilibrium_init_?"hover_initialization_disabled":mode_!=Manual?"not_manual":
                !prehover_source?"not_prehover_source":!initialization_input_valid?
                    (task_split_equilibrium_?"fresh_equilibrium_or_raw_input_missing":task_hover_history_check_.reason):
                !(initialization_input.thrust>.2 && initialization_input.thrust<.7)?"thrust_out_of_range":!(axis.z()>.995)?"body_axis_tilt":
                !(odom_v_.norm()<.10)?"speed_over_limit":!(elapsed>0 && elapsed<.03)?"odom_update_interval":
                "observed_scale_out_of_range";
        }
        // The read-only observer certifies a >=2 s near-stationary airborne
        // window. Initialize the local equilibrium gain from gravity/input,
        // without differentiating noisy velocity. This is a hover assumption,
        // not a general in-flight acceleration observation or control loop.
        if(task_hover_equilibrium_init_ && mode_==Manual && prehover_source && initialization_input_valid &&
           initialization_input.thrust>.2 && initialization_input.thrust<.7 && axis.z()>.995 &&
           odom_v_.norm()<.10 && elapsed>0 && elapsed<.03) {
            const double observed=Gravity_.dot(axis)/initialization_input.thrust;
            const double nominal=9.81/hover_perc_;
            if(std::isfinite(observed) && observed>=.9*nominal && observed<=1.1*nominal) {
                thr2acc_+=(observed-thr2acc_)*(1-std::exp(-elapsed/task_scale_tau_));
                ++task_hover_init_updates_;++task_scale_updates_;task_scale_input_=initialization_input.thrust;
                if(task_preflight_diagnostics_) task_init_reason_="updated";
            }
        }
        if(task_preflight_diagnostics_) ++task_init_reason_counts_[task_init_reason_];
        // Pre-task equilibrium identification is deliberately allowed. It uses
        // observed forward commands and odom, never plant mass/efficiency.
        if(task_learn_scale_ && !(task_hover_equilibrium_init_ && mode_==Manual) && estimate_valid && stable && matched.thrust>.2 && matched.thrust<.7 &&
           axis.z()>.995 && odom_a_.head<2>().norm()<.25 && odom_a_.norm()<1.5 &&
           task_velocity_acc_.residual<.005 && elapsed>0 && elapsed<.03) {
            const double observed=(odom_a_+Gravity_).dot(axis)/matched.thrust;
            const double nominal=9.81/hover_perc_;
            if(std::isfinite(observed) && observed>=.9*nominal && observed<=1.1*nominal) {
                const double blend=1-std::exp(-elapsed/task_scale_tau_);
                thr2acc_+=(observed-thr2acc_)*blend;
                ++task_scale_updates_;task_scale_input_=matched.thrust;
            }
        }
        if(task_forwarded_model_) {
            acc_model_estimate_.valid=causal_valid;
            if(causal_valid) {
                acc_model_estimate_.input=causal;
                acc_model_estimate_.age_s=odom_time_.toSec()-causal.stamp_s;
                odom_a_=axis*(causal.thrust*thr2acc_)-Gravity_;
                acc_model_estimate_.acceleration=odom_a_;
            }
        }
    } else {
        odom_a_ = odom_q_ * Eigen::Vector3d(0, 0, 1) * (thrust_ * thr2acc_) - Gravity_;
    }
    if (perfect_simu_flag_) {
        odom_v_.setZero();
        // odom_a_.setZero();
    }
    // yaw 取修正后的机身姿态（公式与 tf::getYaw 等效，作用于 odom_q_）
    yaw_ = std::atan2(2.0 * (odom_q_.w() * odom_q_.z() + odom_q_.x() * odom_q_.y()),
                      1.0 - 2.0 * (odom_q_.y() * odom_q_.y() + odom_q_.z() * odom_q_.z()));
    has_odom_flag_ = true;
    if (task_safety_enabled_) {
        std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
        task_safety_.odometry(msg->header.stamp.toSec(), TaskSteadyNow());
    }
    odom_mutex_.unlock();
}

void PlannerClass::IMUCallback(const sensor_msgs::ImuConstPtr& msg)
{
    std::unique_lock<std::mutex> task_timer_lock(timer_mutex_, std::defer_lock);
    if (task_safety_enabled_ || revision_align_ || revision_budget_) task_timer_lock.lock();
    imu_mutex_.lock();
    imu_a_ << msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z; // body frame
    // Quadrotor simulator publishes body-frame specific force. Its z component is
    // the thrust-model observation; rotating it again corrupts tilted samples.
    if(!imu_specific_force_body_) {
        Eigen::Matrix3d Rotate = odom_q_.toRotationMatrix().inverse();
        imu_a_ = Rotate * imu_a_;
    }
    imu_mutex_.unlock();
}

void PlannerClass::LocalPcCallback(const sensor_msgs::PointCloud2ConstPtr& msg)
{
    std::unique_lock<std::mutex> task_timer_lock(timer_mutex_, std::defer_lock);
    if (task_safety_enabled_) {
        task_timer_lock.lock();
        const double age = (ros::Time::now() - msg->header.stamp).toSec();
        const auto& limits = task_safety_.limits();
        if (msg->header.stamp.isZero() || age > limits.map_timeout || age < -limits.future_tolerance ||
            (msg->header.frame_id != "world" && msg->header.frame_id != "/world")) {
            if(cloud_fault_.fired(true,TaskSteadyNow()))
                TaskFault("pointcloud frame or timestamp invalid");
            return;
        }
        bool layout_ok = msg->row_step >= static_cast<uint64_t>(msg->point_step)*msg->width &&
                         msg->data.size() >= static_cast<uint64_t>(msg->row_step)*msg->height;
        for (const char* axis : {"x", "y", "z"}) {
            bool found = false;
            for (const auto& field : msg->fields)
                if (field.name == axis && field.datatype == sensor_msgs::PointField::FLOAT32 &&
                    field.count == 1 && field.offset + sizeof(float) <= msg->point_step) found = true;
            layout_ok = layout_ok && found;
        }
        if (!layout_ok) { TaskFault("invalid pointcloud layout"); return; }
    }
    local_pc_mutex_.lock();
    cloud_time_ = msg->header.stamp;   // 2026-10-08：点云 header 时间戳（时间戳日志）

    ros::Time now = ros::Time::now();
    local_pc_.clear();
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);
    if (task_safety_enabled_) {
        for (const auto& point : cloud) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
                if(cloud_fault_.fired(true,TaskSteadyNow()))
                    TaskFault("non-finite pointcloud");
                local_pc_mutex_.unlock(); return;
            }
            // Check every current-frame point against the last MPC corridors,
            // even with caching off. A new obstacle invalidates that plan.
            for (const auto& planes : task_corridors_) {
                bool inside = planes.rows() > 0;
                for (int j = 0; inside && j < planes.rows(); ++j) {
                    const double norm = planes.row(j).head<3>().norm();
                    inside = planes(j,0)*point.x + planes(j,1)*point.y + planes(j,2)*point.z +
                             planes(j,3) < -map_inflate_*norm;
                }
                if (inside) { TaskFault("pointcloud intruded into active corridor"); break; }
            }
        }
    }

    // 这一帧点云过了全部检查，清计时。
    if (task_safety_enabled_) cloud_fault_.fired(false,TaskSteadyNow());
    vec_cloud_.push_back(cloud);
    if (vec_cloud_.size() > 10) vec_cloud_.pop_front();
    static_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>());
    for (int i = 0; i < vec_cloud_.size(); i++) *static_cloud_ += vec_cloud_[i];
    pcl::CropBox<pcl::PointXYZ> cb; // CropBox filter (delete unuseful points)
    cb.setMin(Eigen::Vector4f(odom_p_.x() - (map_upp_.x()-0.5), odom_p_.y() - (map_upp_.y()-0.5), 0.2, 1.0));
    cb.setMax(Eigen::Vector4f(odom_p_.x() + (map_upp_.x()-0.5), odom_p_.y() + (map_upp_.y()-0.5), map_upp_.z(), 1.0));
    cb.setInputCloud(static_cloud_);
    cb.filter(*static_cloud_);
    pcl::VoxelGrid<pcl::PointXYZ> vf;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cur_cloud_ds(new pcl::PointCloud<pcl::PointXYZ>());
    Eigen::Vector3f pos = odom_p_.cast<float>();
    vf.setLeafSize(0.2, 0.2, 0.2);
    vf.setInputCloud(static_cloud_);
    vf.filter(static_map_);
    for(auto &point: static_map_.points) {
        local_pc_.push_back(Eigen::Vector3d(point.x, point.y, point.z));
    }

    // update astar map
    static int obs_count = 0;
    local_astar_->SetCenter(Eigen::Vector3d(odom_p_.x(), odom_p_.y(), 0.0));
    local_astar_->setObsVector(local_pc_, expand_fix_);
    std::vector<Eigen::Vector3d> remain_path;
    // 修复：跨线程竞态防御——本回调与 TimerCallback 并发；follow_path_ 刚被
    // 重规划截短时 astar_index_ 可能仍是旧大值 → begin()+idx 越界 → insert 的长度
    // 参数下溢为巨大值 → std::length_error 崩溃（S5 冒烟实测复现）。
    const int idx_safe = std::max(0, std::min((int)follow_path_.size(), astar_index_));
    remain_path.insert(remain_path.begin(), follow_path_.begin() + idx_safe, follow_path_.end());
    if (local_astar_->CheckPathFree(remain_path) == false) replan_flag_ = true;
    // bool flag = local_astar_->CheckPathFree(follow_path_);     // check path is free or not
    // if (flag == false) obs_count++;
    // else obs_count = 0;
    // if (obs_count >= 2) {
    //     obs_count = 0;
    //     replan_flag_ = true;
    // }
    
    // publish the processed local map (crop + voxel, same points as local_pc_)
    // for offline data-flow verification and RViz display
    sensor_msgs::PointCloud2 map_msg;
    pcl::toROSMsg(static_map_, map_msg);
    map_msg.header.frame_id = "world";
    map_msg.header.stamp = now;
    gird_map_pub_.publish(map_msg);

    log_times_[0] = (ros::Time::now() - now).toSec() * 1000.0;

    // ---- 安全裕度诊断：当前位置到最近障碍点距离 ----
    // 放在 mapping 计时之后，不污染原有 mapping 统计；开销记入 log_extra 列
    ros::Time mm_start = ros::Time::now();
    if (local_pc_.empty()) {
        min_obs_dist_ = -1.0;
    } else {
        double d_min = 1e9;
        for (int i = 0; i < (int)local_pc_.size(); i++) {
            double d = (local_pc_[i] - odom_p_).norm();
            if (d < d_min) d_min = d;
        }
        min_obs_dist_ = d_min;
    }
    log_extra_ms_ = (ros::Time::now() - mm_start).toSec() * 1000.0;

    // ---- 缓存走廊地图侵入检测（每帧点云一次；stride 采样 + 首命中即停）----
    // 只用“当帧”点云（cloud），不用 10 帧累积的 local_pc_：后者含移动障碍的
    // 残影（约 1 s 窗口），会导致障碍离开后仍被误判为侵入、复用无法及时恢复。
    // 命中含义：当帧观测点“深入”缓存走廊内部超过 inflate（如障碍扫入路径
    // 区域）→ 本帧起禁止复用，直至重建的新走廊通过检测（重建会避开新点，
    // 但重建仍可能把新点留在浅层，此时不再触发）。
    if (map_check_ && sfc_cache_ && sfc_cache_->valid() && !cloud.empty()) {
        ros::Time ic_start = ros::Time::now();
        bool intruded = false;
        const int npts = (int)cloud.points.size();
        for (int i = 0; i < npts; i += map_check_stride_) {
            const auto& q = cloud.points[i];
            if (sfc_cache_->pointInInflated(Eigen::Vector3d(q.x, q.y, q.z), map_inflate_)) {
                intruded = true;
                break;
            }
        }
        cache_check_ms_ += (ros::Time::now() - ic_start).toSec() * 1000.0;
        map_intruded_ = intruded;
    } else {
        map_intruded_ = false;
    }

    if (task_safety_enabled_) {
        std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
        task_safety_.map(msg->header.stamp.toSec(), TaskSteadyNow());
    }
    local_pc_mutex_.unlock();
}

void PlannerClass::RCInCallback(const mavros_msgs::RCInConstPtr& msg)
{
    std::unique_lock<std::mutex> timer_lock(timer_mutex_,std::defer_lock);
    if (bodyrate_reference_ || task_safety_enabled_) timer_lock.lock();
    if (task_safety_enabled_) {
        std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
        if (task_safety_.latched()) return;
    }
    if (msg->channels.size()<11) { ROS_WARN_THROTTLE(1.0,"[RC] missing channels"); return; }

    rc_mutex_.lock();

    if (simu_flag_) {
        mode_ = Command;
    } else {
        static UAVMode_e mode_last = Manual;
        static uint16_t takeoff_ch_last = 0;
        if (msg->channels[4] > 1650 && msg->channels[4] < 1800 && mode_last != Command) {
            if(task_hover_equilibrium_init_ && (task_hover_init_updates_<40 || !acc_model_estimate_.valid ||
               !TaskPrehoverInputsFresh(ros::Time::now().toSec()))) {
                ROS_WARN_THROTTLE(1.0,"[task CTBR] Command rejected: gated hover initialization not ready");
                rc_mutex_.unlock();return;
            }
            if (task_safety_enabled_) {
                std::lock_guard<std::recursive_mutex> lock(task_safety_mutex_);
                task_safety_.activate(TaskSteadyNow());
            }
            mode_ = Command;
            task_goal_hold_entries_=0;
            goal_p_ = odom_p_;        // 进入 Command 先在当前位置悬停，等第一个目标
            yaw_r_ = yaw_;            // 保持当前航向
            task_fixed_yaw_=yaw_;
            last_yaw_cmd_ = yaw_;     // yaw 限速器从当前航向重新起步
            trajectory_id_++;         // 新轨迹新 id
            command_entry_reset_ = true; // 让 100Hz 定时器清掉上一段残留路径/走廊
            task_command_entry_hold_cycles_ = 10; // 100 ms high-level hover settling window
            goal_dedup_reset_ = true;    // 复位目标去重状态，避免“与上一段相同坐标的目标”被忽略
            cmd_pos_reset_ = true;       // 发布位置限速器重新起步（补丁 3.12）
            mode2_reset_ = true;
            ROS_INFO("\033[1;32m[MPC FSM]: Manual or Hover --> Command.\033[0m");
        }
        if (mode_ == Command && msg->channels[4] > 1850) {
            mode2_reset_ = true;
            mode_ = Hover;
            goal_p_ = odom_p_;
            yaw_r_ = yaw_;
            last_yaw_cmd_ = yaw_;
            trajectory_id_++;
            cmd_pos_reset_ = true;       // 发布位置限速器重新起步（补丁 3.12）
            ROS_INFO("\033[32m[MPC FSM]: Command --> Hover. Pos is: %f %f %f\033[32m", goal_p_.x(), goal_p_.y(), goal_p_.z());
        }
        if (mode_ == Hover && takeoff_ch_last < 1500 && msg->channels[10] > 1500) {
            goal_p_.z() = 0.0;
            ROS_WARN("[MPC FSM]: Land! Pos is: %f %f %f", goal_p_.x(), goal_p_.y(), goal_p_.z());
        }
        
        takeoff_ch_last = msg->channels[10];
        mode_last = mode_;
    }

    rc_mutex_.unlock();
}

void PlannerClass::RunBoundedBodyrate()
{
    const auto started=std::chrono::steady_clock::now();
    const ros::Time now=ros::Time::now();
    const auto state=Mode2StateSnapshot();
    mode2_state_log_=state;
    std::string bridge_state;
    { std::lock_guard<std::mutex> lock(bridge_state_mutex_); bridge_state=bridge_state_last_; }
    const bool active=simu_flag_ || bridge_state=="TRACKING";
    if (mode2_reset_) {
        mode2_controller_.reset(state,now.toSec()-dt_);
        mode2_reset_=false; mode2_land_requested_=false;
        goal_p_=state.p;
    }
    mode2_output_=mode2_controller_.update(state,now.toSec(),active);
    mpc_ref_valid_=false; mpc_ref_stamp_=ros::Time(0); mpc_ref_delay_=0.0;
    mpc_state_stamp_=ros::Time(state.stamp); mpc_ok_=false;
    if (mode2_output_.request_land && !mode2_land_requested_) {
        std_msgs::String request; request.data=mode2_output_.reason;
        bodyrate_safety_pub_.publish(request); mode2_land_requested_=true;
        ROS_ERROR("[mode2 P1] request guarded land: %s",request.data.c_str());
    }
    if (mode2_output_.valid) {
        const auto& r=mode2_output_.ref;
        quadrotor_msgs::PositionCommand msg;
        msg.header.frame_id="world"; msg.header.stamp=now;
        msg.position.x=r.p.x();msg.position.y=r.p.y();msg.position.z=r.p.z();
        msg.velocity.x=r.v.x();msg.velocity.y=r.v.y();msg.velocity.z=r.v.z();
        msg.acceleration.x=r.a.x();msg.acceleration.y=r.a.y();msg.acceleration.z=r.a.z();
        msg.jerk.x=r.j.x();msg.jerk.y=r.j.y();msg.jerk.z=r.j.z();
        msg.yaw=r.yaw;msg.yaw_dot=0;
        msg.trajectory_id=trajectory_id_;
        msg.trajectory_flag=quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
        cmd_pub_.publish(msg); cmd_pos_reset_=false;
        thrust_=mode2_output_.thrust; u_q_=mode2_output_.desired_q; rate_=mode2_output_.omega;
        BodyrateCtrlPub(mode2_output_.omega,thrust_,now);
        ref_p_=r.p; p_opt_log_=r.p; e_track_=state.p-r.p;
        thrust_log_=thrust_;rate_max_log_=mode2_output_.omega.cwiseAbs().maxCoeff();
        dist_goal_=(state.p-mode2_controller_.reference().goal()).norm();
        nav_flag_=r.moving;
        if(mode2_output_.force_limited || mode2_output_.rate_limited || mode2_output_.thrust_limited)
            event_bits_|=EV_PROTECT;
    } else {
        ROS_WARN_THROTTLE(1.0,"[mode2 P1] output withheld: %s",mode2_output_.reason.c_str());
    }
    cycle_total_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    WriteLogTime();
}
