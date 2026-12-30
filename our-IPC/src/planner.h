#ifndef PLANNER_H
#define PLANNER_H

#include <ros/ros.h>
#include <ros/package.h>
#include <ros/callback_queue.h>

#include <chrono>
#include <iomanip>
#include <ctime>
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <sstream>
#ifdef OUR_IPC_TASK_RECOVERY_TEST
#include <thread>
#endif
#include <sys/stat.h>
#include <tf/tf.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/RCIn.h>
#include <std_msgs/String.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/crop_box.h>

#include "../include/astar.h"
#include "../include/mpc.h"
#include "../include/simulation_budget_alignment.h"
#include "../include/simulation_feasibility_window.h"
#include "../include/local_astar.h"
#include "../include/sfc_cache.h"
#include "../include/tracking_controller.h"
#include "../include/bodyrate_reference_model.h"
#include "../include/mode2_controller.h"
#include "../include/task_ctbr_safety.h"
#include "../include/fault_sustain.h"
#include "../include/task_state_estimator.h"

enum UAVMode_e {
    Manual  = 0,
    Hover   = 1,
    Takeoff = 2,
    Land    = 3,
    Command = 4
};

// event 列的位定义（按位或，可同时置多位）
enum LogEvent_e {
    EV_NEW_GOAL       = 1 << 0,  // 收到新目标点
    EV_REPLAN         = 1 << 1,  // 剩余路径被障碍阻塞，触发重规划
    EV_MPC_INFEASIBLE = 1 << 2,  // MPC/QP 求解失败
    EV_THRUST_SAT     = 1 << 3,  // 推力指令超出 [0.08, 0.9]
    EV_RATE_SAT       = 1 << 4,  // 机体角速度指令超过 rate_limit
    EV_TRACK_ERR      = 1 << 5,  // 跟踪误差超过 track_err_limit
    EV_OUT_SFC        = 1 << 6,  // 当前位置不在已生成的安全走廊内
    EV_PROTECT        = 1 << 7,  // 执行保护触发（限幅/横轴奇异/加速度退化）
    EV_TUBE_OVER      = 1 << 8,  // e_ref 超 r_track（r_tube 在线监控）
    EV_RES_HIGH       = 1 << 9,  // 推力残差超正常阈值（三级保守化触发）
    EV_MPC_BRAKE      = 1 << 10 // Explicit simulation-only QP failure braking.
};

class PlannerClass {
public:
    // PlannerClass() {}
    PlannerClass(ros::NodeHandle &nh) {
        // load param
        double freq;
        nh.param("/our_ipc_node/simulation", simu_flag_, true);
        nh.param("/our_ipc_node/perfect_simu", perfect_simu_flag_, false);
        nh.param("/our_ipc_node/imu_specific_force_body",imu_specific_force_body_,false);
        // 实飞：发布 MPC 预测位置 p_optimal（bridge 必需）；仿真默认 false。
        // ⚠ 2026-09-28 修复：此前只声明了成员未读参数（永远 false）——实飞会退回 odom 口径。
        nh.param("/our_ipc_node/cmd_publish_predicted", cmd_publish_predicted_, false);
        nh.param("/our_ipc_node/frequency", freq, 100.0);
        // 发布侧限速（实飞发布限速）：默认 0 = 关闭（仿真保持原行为）；实飞 param_real.yaml 启用。
        nh.param("/our_ipc_node/yaw_rate_max", yaw_rate_max_, 0.0);          // rad/s，0=关（实飞 0.8）
        nh.param("/our_ipc_node/cmd_pos_rate_max", cmd_pos_rate_max_, 0.0);  // m/s，0=关（实飞 0.6）
        // ★ position 模式负前瞻刹车。
        //   position 模式下 setpoint = 实测位置 + ctrl_delay 前瞻，只要飞机在动它就永远领先
        //   飞机 → 等于永远在命令“前进”，MPC 想刹车也刹不住。当目标跑到速度方向后方时，
        //   把前瞻取负（setpoint 落到飞机后方）才能真正减速。0 = 关闭。
        nh.param("/our_ipc_node/cmd_lead_brake", cmd_lead_brake_, 0.0);   // s，负前瞻时长（∝|v|）；0=关（实飞 0.5）
        nh.param("/our_ipc_node/brake_v_enter", brake_v_enter_, 0.25);    // m/s，|v| 超此值才干预
        nh.param("/our_ipc_node/brake_goal_behind_min", brake_goal_behind_min_, 0.15);  // m，目标要真在后方多少米
        nh.param("/our_ipc_node/brake_a_dec", brake_a_dec_, 0.8);         // m/s²，刹车减速度估计（算刹车距离用）
        nh.param("/our_ipc_node/cmd_lead_brake_full_state", cmd_lead_brake_full_state_, true);  // full_state 下也启用前瞻封顶（2026-09-28 修复；默认开）
        // ★ velocity/acceleration 连续性限速（full_state 必需，position 无害）。
        //   full_state 下 bridge 会把 velocity/acceleration 直接下发给 CF，而 MPC 每拍重解
        //   会让这两个字段跳变（实测 |Δv| max 0.34 m/s/拍、|Δa| max 0.72 m/s²/拍）。
        nh.param("/our_ipc_node/cmd_vel_rate_max", cmd_vel_rate_max_, 0.0);  // m/s²，0 = 关（实飞 1.4）
        nh.param("/our_ipc_node/cmd_acc_rate_max", cmd_acc_rate_max_, 0.0);  // m/s³，0 = 关（实飞 5.0）
        // MPC 连续无解的拍数阈值：超过后不再"回放开环旧解"（会让无人机沿旧解飞走），
        // 改用以最新实测位置做位置保持（position 模式直通、不依赖 QP）。<=0 关闭该保护。
        nh.param("/our_ipc_node/mpc_fail_hold_ticks", mpc_fail_hold_ticks_, 0);   // 0=关（仿真）；实飞 20
        // 到点判定半径：离路径末点（= 目标）小于该距离时显式清路径 → 下一拍走悬停分支
        nh.param("/our_ipc_node/goal_reach_dis", goal_reach_dis_, 0.0);   // 0=关（仿真）；实飞 0.2
        nh.param("/our_ipc_node/goal_reach_speed", goal_reach_speed_, 0.0);  // 到点判定速度门限 m/s；0=关（2026-09-28 修复；实飞 0.3）
        // odom 合理性闸门：单帧位移 > jump_min 且隐含速度 > speed_max 就判为动捕解算跳变
        // （position 模式下飞机到不了 1 m/s，正常 0.45 m/s → 单帧 4.5 mm）。
        nh.param("/our_ipc_node/odom_glitch_enable", odom_glitch_enable_, false);  // 跳变闸门：仿真关、实飞开
        nh.param("/our_ipc_node/odom_glitch_speed_max", odom_glitch_speed_max_, 1.0);
        nh.param("/our_ipc_node/odom_glitch_jump_min", odom_glitch_jump_min_, 0.02);
        // HOLD/冻结锚点的最低高度（m）。实测降落时 HOLD 锚点落到 z=0.03，
        // 已在 bridge 围栏下限 0.20 之下；钳到 0.25 保证 our-IPC 永远不会主动把点带到围栏以下。
        nh.param("/our_ipc_node/anchor_z_min", anchor_z_min_, 0.25);
        dt_ = 1.0 / freq;
        nh.param("/our_ipc_node/ctrl_delay", ctrl_delay_, 0.1);
        // Reference-style bodyrate outer loop.  It is opt-in so existing
        // full_state/bodyrate runs keep their previous behavior.
        nh.param("/our_ipc_node/bodyrate/reference_outer_loop", bodyrate_reference_, false);
        nh.param("/our_ipc_node/task_safety/enabled", task_safety_enabled_, false);
        if (task_safety_enabled_ && bodyrate_reference_)
            throw std::invalid_argument("task safety requires the ordinary MPC CTBR branch");
        our_ipc::TaskCtbrSafetyLimits task_limits;
        nh.param("/our_ipc_node/task_safety/state_timeout", task_limits.state_timeout, 0.12);
        nh.param("/our_ipc_node/task_safety/command_timeout", task_limits.command_timeout, 0.12);
        nh.param("/our_ipc_node/task_safety/bridge_timeout", task_limits.bridge_timeout, 0.60);
        nh.param("/our_ipc_node/task_safety/map_timeout", task_limits.map_timeout, 0.50);
        nh.param("/our_ipc_node/task_safety/future_tolerance", task_limits.future_tolerance, 0.02);
        nh.param("/our_ipc_node/task_safety/require_map", task_limits.require_map, false);
        if (task_safety_enabled_) task_safety_.configure(task_limits);
        nh.param("/our_ipc_node/task_recovery/enabled", task_recovery_enabled_, false);
        nh.param("/our_ipc_node/task_recovery/max_reuse_age", task_reuse_age_, 0.20);
        nh.param("/our_ipc_node/task_recovery/hold_timeout", task_hold_timeout_, 5.0);
        nh.param("/our_ipc_node/task_recovery/settle_time", task_settle_time_, 0.5);
        nh.param("/our_ipc_node/task_recovery/hold_radius", task_hold_radius_, 0.35);
        nh.param("/our_ipc_node/task_recovery/corridor_margin", task_reuse_margin_, 0.0);
        nh.param("/our_ipc_node/task_recovery/max_hold_entries_per_goal",task_max_hold_entries_,0);
        if(task_recovery_enabled_ && (!task_safety_enabled_ || bodyrate_reference_ ||
           !std::isfinite(task_reuse_age_) || task_reuse_age_<=0 || task_reuse_age_>0.5 ||
           !std::isfinite(task_hold_timeout_) || task_hold_timeout_<=0 ||
           !std::isfinite(task_settle_time_) || task_settle_time_<=0 ||
           !std::isfinite(task_hold_radius_) || task_hold_radius_<=0 ||
           !std::isfinite(task_reuse_margin_) || task_reuse_margin_<0 || task_max_hold_entries_<0))
            throw std::invalid_argument("invalid task recovery configuration");
        nh.param("/our_ipc_node/task_state/enabled",task_state_enabled_,false);
        nh.param("/our_ipc_node/task_state/learn_thrust_scale",task_learn_scale_,false);
        nh.param("/our_ipc_node/task_state/velocity_window",task_velocity_window_,.04);
        // 2026-11-12：证据质量类判据的持久化窗口（见 fault persistence policy）。
        // 0.30 s = 30 个 100 Hz 控制周期；真正发散的证据会一直成立，不会被错过。
        nh.param("/our_ipc_node/task_state/fault_sustain_s",task_fault_sustain_s_,.30);
        if(!std::isfinite(task_fault_sustain_s_) || task_fault_sustain_s_<=0 || task_fault_sustain_s_>2)
            throw std::invalid_argument("invalid task fault sustain window");
        estimate_fault_.set_timeout(task_fault_sustain_s_);
        bounds_fault_.set_timeout(task_fault_sustain_s_);
        odom_fault_.set_timeout(task_fault_sustain_s_);
        cloud_fault_.set_timeout(task_fault_sustain_s_);
        sfc_fault_.set_timeout(task_fault_sustain_s_);
        nh.param("/our_ipc_node/task_state/stable_input_window",task_stable_window_,.18);
        nh.param("/our_ipc_node/task_state/scale_time_constant",task_scale_tau_,.15);
        nh.param("/our_ipc_node/task_state/fixed_heading",task_fixed_heading_,false);
        nh.param("/our_ipc_node/task_state/forwarded_model",task_forwarded_model_,false);
        nh.param("/our_ipc_node/task_state/hover_feedback",task_hover_feedback_enabled_,false);
        nh.param("/our_ipc_node/task_state/preflight_preview",task_preflight_preview_,false);
        nh.param("/our_ipc_node/task_state/hover_equilibrium_init",task_hover_equilibrium_init_,false);
        nh.param("/our_ipc_node/task_state/diagnostics",task_preflight_diagnostics_,false);
        nh.param("/our_ipc_node/task_state/split_equilibrium",task_split_equilibrium_,false);
        if(task_split_equilibrium_ && (!task_hover_equilibrium_init_ || !task_safety_enabled_ || !task_forwarded_model_))
            throw std::invalid_argument("split equilibrium requires task hover initialization, safety and forwarded model");
        if(task_preflight_diagnostics_ && (!task_safety_enabled_ || !task_state_enabled_))
            throw std::invalid_argument("preflight diagnostics require the ordinary task safety/state branch");
        if(task_hover_equilibrium_init_ && (!task_state_enabled_ || !task_hover_feedback_enabled_ || !task_learn_scale_))
            throw std::invalid_argument("hover equilibrium initialization requires gated hover feedback and scale learning");
        if(task_preflight_preview_ && (!task_state_enabled_ || !task_hover_feedback_enabled_))
            throw std::invalid_argument("preflight preview requires the gated hover observation model");
        if(task_state_enabled_ && (!task_recovery_enabled_ || !std::isfinite(task_velocity_window_) ||
           task_velocity_window_<.02 || task_velocity_window_>.1 || !std::isfinite(task_stable_window_) ||
           task_stable_window_<.1 || task_stable_window_>.5 || !std::isfinite(task_scale_tau_) || task_scale_tau_<=0))
            throw std::invalid_argument("invalid task state estimator configuration");
        nh.param("/our_ipc_node/bodyrate/ctrl_delay", bodyrate_ctrl_delay_, 0.0);
        nh.param("/our_ipc_node/bodyrate/mass_kg", bodyrate_mass_kg_, 0.0453);
        nh.param("/our_ipc_node/bodyrate/hover_u", bodyrate_hover_u_, 0.59914);
        nh.param("/our_ipc_node/bodyrate/model_command_max_age", bodyrate_model_max_age_, 0.15);
        nh.param("/our_ipc_node/bodyrate/integral_limit", bodyrate_integral_limit_, 0.20);
        nh.param("/our_ipc_node/bodyrate/kR", bodyrate_kR_, 3.5);
        std::vector<double> bodyrate_kp, bodyrate_kv, bodyrate_ki;
        nh.param("/our_ipc_node/bodyrate/kp", bodyrate_kp,
                 std::vector<double>{0.10, 0.10, 0.45});
        nh.param("/our_ipc_node/bodyrate/kv", bodyrate_kv,
                 std::vector<double>{0.12, 0.12, 0.35});
        nh.param("/our_ipc_node/bodyrate/ki", bodyrate_ki,
                 std::vector<double>{0.00, 0.00, 0.20});
        if (bodyrate_kp.size() == 3)
            bodyrate_kp_ = Eigen::Map<Eigen::Vector3d>(bodyrate_kp.data());
        if (bodyrate_kv.size() == 3)
            bodyrate_kv_ = Eigen::Map<Eigen::Vector3d>(bodyrate_kv.data());
        if (bodyrate_ki.size() == 3)
            bodyrate_ki_ = Eigen::Map<Eigen::Vector3d>(bodyrate_ki.data());
        if (!std::isfinite(bodyrate_mass_kg_) || bodyrate_mass_kg_ <= 0.0 ||
            !std::isfinite(bodyrate_hover_u_) || bodyrate_hover_u_ <= 0.0 ||
            bodyrate_hover_u_ >= 1.0 || !std::isfinite(bodyrate_ctrl_delay_) ||
            bodyrate_ctrl_delay_ < 0.0 || !std::isfinite(bodyrate_integral_limit_) ||
            bodyrate_integral_limit_ <= 0.0) {
            if (bodyrate_reference_) throw std::invalid_argument("invalid reference bodyrate parameters");
            ROS_WARN("[bodyrate] invalid unused reference parameters");
            bodyrate_reference_ = false;
        }
        if (bodyrate_reference_ &&
            (!std::isfinite(bodyrate_model_max_age_) || bodyrate_model_max_age_ <= 0.0)) {
            throw std::invalid_argument("bodyrate/model_command_max_age must be positive");
        }
        if (bodyrate_reference_) {
            bodyrate_thrust_model_ = our_ipc::BodyrateThrustModel(bodyrate_mass_kg_, bodyrate_hover_u_);
            ROS_INFO("[bodyrate reference] mass=%.4f hover_u=%.5f kR=%.3f "
                     "Kp=(%.3f %.3f %.3f) Kv=(%.3f %.3f %.3f) Ki=(%.3f %.3f %.3f)",
                     bodyrate_mass_kg_, bodyrate_hover_u_, bodyrate_kR_,
                     bodyrate_kp_.x(), bodyrate_kp_.y(), bodyrate_kp_.z(),
                     bodyrate_kv_.x(), bodyrate_kv_.y(), bodyrate_kv_.z(),
                     bodyrate_ki_.x(), bodyrate_ki_.y(), bodyrate_ki_.z());
        }
        // ★ S5（10-16）：动捕 marker→body 安装对齐修正（右乘、单变量、默认关）。
        //   R_world_body = R_world_marker * C；C 由地面多姿态加速度计数据拟合，
        //   官方工具全门限通过（候选 [2.77, 0.43, −8.91]°，见 takeover 文档 S5 记录七）。
        //   只作用于 OdomCallback 的姿态入口（odom_q_ / yaw_）；位置与速度路径不变。
        //   回退 = 参数改回 [0,0,0] 并重启。
        {
            std::vector<double> mocap_align_rpy;
            nh.param("/our_ipc_node/mocap/body_align_rpy_deg", mocap_align_rpy,
                     std::vector<double>{0.0, 0.0, 0.0});
            if (mocap_align_rpy.size() == 3 &&
                std::isfinite(mocap_align_rpy[0]) && std::isfinite(mocap_align_rpy[1]) &&
                std::isfinite(mocap_align_rpy[2])) {
                const double kDeg2Rad = M_PI / 180.0;
                mocap_body_align_q_ =
                    Eigen::Quaterniond(Eigen::AngleAxisd(
                        mocap_align_rpy[2] * kDeg2Rad, Eigen::Vector3d::UnitZ())) *
                    Eigen::Quaterniond(Eigen::AngleAxisd(
                        mocap_align_rpy[1] * kDeg2Rad, Eigen::Vector3d::UnitY())) *
                    Eigen::Quaterniond(Eigen::AngleAxisd(
                        mocap_align_rpy[0] * kDeg2Rad, Eigen::Vector3d::UnitX()));
                mocap_body_align_q_.normalize();
                ROS_INFO("[mocap] body align rpy=(%.4f %.4f %.4f) deg (right-multiply on odom_q_)",
                         mocap_align_rpy[0], mocap_align_rpy[1], mocap_align_rpy[2]);
            } else {
                ROS_WARN("[mocap] body_align_rpy_deg invalid (need 3 angles); use [0,0,0]");
            }
        }
        nh.param("/our_ipc_node/sfc_dis", sfc_dis_, 0.1);
        // SFC 边界盒（emvp 的 bd）。x/y 是相对走廊起点 p1 的半边长，z 是**绝对**上下限。
        // 点云为空时 GenerateAPolytope 直接把这个盒当走廊返回，所以它同时决定
        // "空场/开阔处走廊多大" 和 "MPC 可行域多大"（默认 ±10 m 等于几乎没有约束）。
        // 小场地 按需调小，见 param_real.yaml 的 sfc_box_*。
        nh.param("/our_ipc_node/sfc_box_xy", sfc_box_xy_, 10.0);
        nh.param("/our_ipc_node/sfc_box_z_min", sfc_box_z_min_, -0.5);
        nh.param("/our_ipc_node/sfc_box_z_max", sfc_box_z_max_, 3.0);
        nh.param("/our_ipc_node/thrust_limit", thrust_limit_, 0.5);
        nh.param("/our_ipc_node/hover_esti", hover_esti_flag_, true);
        if(task_state_enabled_ && hover_esti_flag_)
            throw std::invalid_argument("task state observer cannot share the legacy IMU thrust estimator");
        nh.param("/our_ipc_node/mpc_sim_failure_brake", sim_failure_brake_, false);
        nh.param("/our_ipc_node/mpc_sim_rejoin_gain", sim_rejoin_gain_, 0.0);
        if(!std::isfinite(sim_rejoin_gain_) || sim_rejoin_gain_<0 || sim_rejoin_gain_>3)
            throw std::invalid_argument("invalid simulation rejoin gain");
        nh.param("/our_ipc_node/sfc_use_shrunk_membership", sfc_shrunk_membership_, false);
        sim_failure_brake_=sim_failure_brake_ && simu_flag_;
        nh.param("/our_ipc_node/hover_perc", hover_perc_, 0.23);
        nh.param("/our_ipc_node/yaw_ctrl_flag", yaw_ctrl_flag_, false);
        nh.param("/our_ipc_node/yaw_gain", yaw_gain_, 0.1);
        // 实验日志参数
        std::string home = getenv("HOME") ? getenv("HOME") : std::string(".");
        nh.param<std::string>("/our_ipc_node/log_dir", log_dir_, home + "/.ros/our_ipc_logs");
        nh.param<std::string>("/our_ipc_node/run_tag", run_tag_, std::string("run"));
        nh.param("/our_ipc_node/rate_limit", rate_limit_, 3.0);
        nh.param("/our_ipc_node/track_err_limit", track_err_limit_, 0.25);
        nh.param("/our_ipc_node/goal_x", goal_p_.x(), 0.0);
        nh.param("/our_ipc_node/goal_y", goal_p_.y(), 0.0);
        nh.param("/our_ipc_node/goal_z", goal_p_.z(), 1.0);
        Eigen::Vector3d map_size, map_low, map_upp;
        nh.param("/our_ipc_node/astar/resolution", resolution_, 0.1);
        nh.param("/our_ipc_node/astar/map_x_size", map_size.x(), 10.0);
        nh.param("/our_ipc_node/astar/map_y_size", map_size.y(), 10.0);
        nh.param("/our_ipc_node/astar/map_z_size", map_size.z(), 5.0);
        nh.param("/our_ipc_node/astar/expand_dyn", expand_dyn_, 0.25);
        nh.param("/our_ipc_node/astar/expand_fix", expand_fix_, 0.25);
        map_low << -map_size.x()/2.0, -map_size.y()/2.0, 0;
        map_upp <<  map_size.x()/2.0,  map_size.y()/2.0, map_size.z();
        map_upp_ = map_upp;
        nh.param("/our_ipc_node/fsm/ref_dis", ref_dis_, 1);
        nh.param("/our_ipc_node/fsm/path_dis", path_dis_, 0.1);

        // ---- SFC 缓存参数----
        bool sfc_cache_enabled;
        double sfc_cache_ttl, sfc_cache_margin;
        nh.param("/our_ipc_node/sfc_cache/enabled", sfc_cache_enabled, false);
        nh.param("/our_ipc_node/sfc_cache/ttl", sfc_cache_ttl, 0.5);
        // 注：sfc_cache/shrink 已由阶段 4 的 tube/* 分项求和接管（yaml 字段保留兼容旧脚本）
        nh.param("/our_ipc_node/sfc_cache/margin", sfc_cache_margin, 0.15);
        // B5（2026-10-08）：固定周期强制刷新（0=关闭，默认行为不变）
        nh.param("/our_ipc_node/sfc_cache/force_period", sfc_cache_force_period_, 0.0);
        sfc_cache_enabled_ = sfc_cache_enabled;

        // ---- 地图侵入检测 ----
        nh.param("/our_ipc_node/sfc_cache/map_check", map_check_, false);
        nh.param("/our_ipc_node/sfc_cache/inflate", map_inflate_, 0.15);
        nh.param("/our_ipc_node/sfc_cache/check_stride", map_check_stride_, 4);

        // ---- r_tube 安全管（默认开启）----
        // r_tube = r_body + r_map + r_loc + r_delay + r_track（分项来源写入论文）
        {
            bool   tube_enabled = false;
            double tube_r_body = 0.15, tube_r_map = 0.05, tube_r_loc = 0.0;
            double tube_r_delay = 0.15, tube_r_track = 0.0;
            nh.param("/our_ipc_node/tube/enabled", tube_enabled, false);
            nh.param("/our_ipc_node/tube/r_body", tube_r_body, 0.15);
            nh.param("/our_ipc_node/tube/r_map", tube_r_map, 0.05);
            nh.param("/our_ipc_node/tube/r_loc", tube_r_loc, 0.0);
            nh.param("/our_ipc_node/tube/r_delay", tube_r_delay, 0.15);
            nh.param("/our_ipc_node/tube/r_track", tube_r_track, 0.0);
            nh.param("/our_ipc_node/tube/r_track_kv", tube_r_track_kv_, 0.0);
            nh.param("/our_ipc_node/tube/monitor_n", tube_monitor_n_, 5);
            nh.param("/our_ipc_node/tube/monitor_ok_n", tube_monitor_ok_n_, 15);
            // 2026-10-08：独立 monitor 开关（消融用）。-1 = 未设置 → 回退历史语义
            // （monitor = tube_enabled && r_track>0，保证旧配置行为完全不变）；
            // 显式 0/1 时 monitor 决策与 tube 解耦（r_track>0 仍为必要：阈值未标定不监控）。
            int tube_monitor_param = -1;
            nh.param("/our_ipc_node/tube/monitor", tube_monitor_param, -1);
            r_tube_ = tube_enabled
                          ? (tube_r_body + tube_r_map + tube_r_loc + tube_r_delay + tube_r_track)
                          : 0.0;
            revision_tube_enabled_ = tube_enabled;
            revision_other_budget_ = tube_r_body+tube_r_map+tube_r_loc+tube_r_delay;
            revision_delay_budget_ = tube_r_delay;
            tube_r_track_ = tube_r_track;
            tube_monitor_en_ = (tube_monitor_param < 0)
                                   ? (tube_enabled && tube_r_track > 0.0)
                                   : (tube_monitor_param != 0 && tube_r_track > 0.0);
        }

        // ---- TrackingController（姿态反馈 + 执行保护）----
        {
            our_ipc::TrackingParams tp;
            nh.param("/our_ipc_node/tracking/feedback", tp.feedback_enabled, false);
            nh.param("/our_ipc_node/tracking/protection", tp.protection_enabled, false);
            nh.param("/our_ipc_node/tracking/kR", tp.kR, 10.0);
            nh.param("/our_ipc_node/tracking/kYaw", tp.kYaw, 10.0);
            nh.param("/our_ipc_node/tracking/yaw_ref", tp.yaw_ref, 0.0);
            nh.param("/our_ipc_node/tracking/rate_limit_xy", tp.rate_limit_xy, 3.0);
            nh.param("/our_ipc_node/tracking/rate_limit_z", tp.rate_limit_z, 1.5);
            nh.param("/our_ipc_node/tracking/thrust_min", tp.thrust_min, 0.08);
            nh.param("/our_ipc_node/tracking/thrust_max", tp.thrust_max, 0.9);
            nh.param("/our_ipc_node/tracking/acc_min", tc_acc_min_, 0.5);
            nh.param("/our_ipc_node/tracking/axis_sin_min", tc_axis_sin_min_, 0.1);
            if (bodyrate_reference_) {
                tp.kR = bodyrate_kR_;
                // The desired rotation already contains the captured target
                // yaw; an additional legacy yaw P loop would create a second
                // heading controller.
                tp.kYaw = 0.0;
            }
            tracking_ctrl_.setParams(tp);
            if (bodyrate_reference_) {
                our_ipc::Mode2Limits lim;
                nh.param("/our_ipc_node/bodyrate/limits/goal_step", lim.goal_step, lim.goal_step);
                nh.param("/our_ipc_node/bodyrate/limits/goal_error", lim.goal_error, lim.goal_error);
                nh.param("/our_ipc_node/bodyrate/limits/goal_speed", lim.goal_speed, lim.goal_speed);
                nh.param("/our_ipc_node/bodyrate/limits/ref_speed", lim.ref_speed, lim.ref_speed);
                nh.param("/our_ipc_node/bodyrate/limits/ref_acc", lim.ref_acc, lim.ref_acc);
                nh.param("/our_ipc_node/bodyrate/limits/ref_jerk", lim.ref_jerk, lim.ref_jerk);
                nh.param("/our_ipc_node/bodyrate/limits/acc_xy", lim.acc_xy, lim.acc_xy);
                nh.param("/our_ipc_node/bodyrate/limits/acc_z", lim.acc_z, lim.acc_z);
                double tilt_deg = 8.0;
                nh.param("/our_ipc_node/bodyrate/limits/tilt_deg", tilt_deg, tilt_deg);
                lim.tilt_rad = tilt_deg*M_PI/180.0;
                nh.param("/our_ipc_node/bodyrate/limits/brake_speed", lim.brake_speed, lim.brake_speed);
                nh.param("/our_ipc_node/bodyrate/limits/brake_release", lim.brake_release, lim.brake_release);
                nh.param("/our_ipc_node/bodyrate/limits/brake_acc", lim.brake_acc, lim.brake_acc);
                nh.param("/our_ipc_node/bodyrate/limits/land_speed", lim.land_speed, lim.land_speed);
                nh.param("/our_ipc_node/bodyrate/limits/land_speed_duration", lim.land_speed_duration, lim.land_speed_duration);
                nh.param("/our_ipc_node/bodyrate/limits/brake_timeout", lim.brake_timeout, lim.brake_timeout);
                nh.param("/our_ipc_node/bodyrate/limits/state_timeout", lim.state_timeout, lim.state_timeout);
                nh.param("/our_ipc_node/bodyrate/limits/max_dt", lim.max_dt, lim.max_dt);
                lim.integral_limit = bodyrate_integral_limit_;
                std::vector<double> low, high;
                nh.param("/our_ipc_node/bodyrate/limits/fence_min", low, std::vector<double>{-3,-3,.30});
                nh.param("/our_ipc_node/bodyrate/limits/fence_max", high, std::vector<double>{3,3,2.40});
                if (low.size()!=3 || high.size()!=3) throw std::invalid_argument("mode2 fence needs three coordinates");
                lim.fence_min=Eigen::Map<Eigen::Vector3d>(low.data());
                lim.fence_max=Eigen::Map<Eigen::Vector3d>(high.data());
                // Use the actual publisher's final bounds inside anti-windup.
                tp.thrust_min=std::max(.08,tp.thrust_min);
                tp.thrust_max=std::min(thrust_limit_,tp.thrust_max);
                mode2_controller_.configure(bodyrate_mass_kg_,bodyrate_hover_u_,
                    bodyrate_kp_,bodyrate_kv_,bodyrate_ki_,tp,lim);
                ROS_INFO("[mode2 P1] shared bounded tracker; max goal %.2f m, ref v/a/j %.2f/%.2f/%.2f; MPC output disconnected",
                         lim.goal_step,lim.ref_speed,lim.ref_acc,lim.ref_jerk);
            }
        }

        // ---- 推力模型在线估计参数（默认与标准初始化一致）----
        nh.param("/our_ipc_node/thrust_est/p0", te_p0_, 100.0);
        nh.param("/our_ipc_node/thrust_est/r_obs", te_r_, 0.3);
        nh.param("/our_ipc_node/thrust_est/min_delay", te_min_delay_, 0.035);
        nh.param("/our_ipc_node/thrust_est/max_age", te_max_age_, 1.0);
        nh.param("/our_ipc_node/thrust_est/hover_min", te_hover_min_, 0.1);
        nh.param("/our_ipc_node/thrust_est/hover_max", te_hover_max_, 0.8);
        P_ = te_p0_;

        // ---- 三级闭环（推力残差 → 在线保守化；conservative 默认关）----
        nh.param("/our_ipc_node/thrust_est/res_win", te_res_win_, 200);
        nh.param("/our_ipc_node/thrust_est/res_base", te_res_base_, 1.0);
        nh.param("/our_ipc_node/thrust_est/res_ratio", te_res_ratio_, 1.5);
        nh.param("/our_ipc_node/thrust_est/res_gain", te_res_gain_, 0.2);
        nh.param("/our_ipc_node/thrust_est/res_extra_max", te_res_extra_max_, 0.3);
        nh.param("/our_ipc_node/thrust_est/coef_tol", te_coef_tol_, 0.05);
        nh.param("/our_ipc_node/thrust_est/coef_gain", te_coef_gain_, 2.0);
        nh.param("/our_ipc_node/thrust_est/coef_n", te_coef_n_, 100);
        nh.param("/our_ipc_node/tube/conservative", tube_conservative_en_, false);
        te_coef0_ = 9.81 / hover_perc_;   // 系数基准（启动标定值）

        // instantiation
        odom_p_ << 0, 0, 1;
        Gravity_ << 0, 0, 9.81;
        odom_v_.setZero();
        odom_a_.setZero();
        imu_a_.setZero();
        if (simu_flag_) {
            thrust_ = hover_perc_; // Same startup calibration as the selected plant.
            mode_ = Command;
        } else {
            thrust_ = hover_perc_;
            mode_ = Manual;
        }
        thr2acc_ = 9.81 / thrust_;
        if (bodyrate_reference_) {
            // One scale for force output, acceleration-state prediction and
            // diagnostics. Legacy hover_perc is not a second CF reference seed.
            thr2acc_ = bodyrate_thrust_model_.accelerationScale();
            te_coef0_ = thr2acc_;
            ROS_INFO("[bodyrate model] normalized hover_u=%.5f scale=%.5f m/s^2; "
                     "acceleration is a command-model estimate, not measured IMU",
                     bodyrate_hover_u_, thr2acc_);
        }

        mpc_   = std::make_shared<MPCPlannerClass>(nh);
        nh.param("/our_ipc_node/simulation_revision/align_previous_plan", revision_align_, false);
        nh.param("/our_ipc_node/tube/consistent_speed_budget", revision_budget_, false);
        nh.param("/our_ipc_node/simulation_revision/m3_enforced",m3_enabled_,false);
        nh.param("/our_ipc_node/consistency/align_previous_plan",revision_align_,revision_align_);
        nh.param("/our_ipc_node/tube/enforce_reference_window",m3_enabled_,m3_enabled_);
        nh.param("/our_ipc_node/tube/feasibility_epsilon",m3_epsilon_,.01);
        nh.param("/our_ipc_node/simulation_revision/test_extra",m3_test_extra_,-1.);
        nh.param("/our_ipc_node/simulation_revision/test_extra_after",m3_test_after_,2.);
        const char* harness=std::getenv("OUR_IPC_SIMULATION_TEST_MODE");
        const char* master=std::getenv("ROS_MASTER_URI");
        const std::string master_uri=master?master:"";
        task_offline_harness_=harness && std::string(harness)=="1" &&
            (master_uri.find("http://127.0.0.1:")==0 || master_uri.find("http://localhost:")==0) &&
            master_uri.find(":11311")==std::string::npos;
        if(m3_test_extra_>=0 && !simu_flag_ && !task_offline_harness_)
            throw std::invalid_argument("test_extra is simulation-only");
        if(m3_enabled_ && (!revision_budget_ ||
            !std::isfinite(m3_epsilon_) || m3_epsilon_<=0))
            throw std::invalid_argument("window checking requires consistent speed budget and positive epsilon");
        if(m3_enabled_) m3_fault_pub_=nh.advertise<std_msgs::String>("budget_gate",1,true);
        if (revision_align_ || revision_budget_) {
            if(bodyrate_reference_ || !mpc_->ZeroDragModel())
                throw std::invalid_argument("budget alignment requires ordinary zero-drag MPC");
            if(revision_budget_ && tube_conservative_en_ && !m3_enabled_)
                throw std::invalid_argument("M6 candidate requires independent fixed efficiency budget; conservative overlay not validated");
            std::string delay_scope;
            nh.param<std::string>("/our_ipc_node/tube/delay_accounting",delay_scope,"unattributed");
            if(revision_budget_ && revision_delay_budget_>0 && tube_r_track_kv_>0 && delay_scope!="residual")
                throw std::invalid_argument("declare separate residual delay budget before combining r_delay and speed term");
        }
        if(task_recovery_enabled_) {
            if(!mpc_->ZeroDragModel() || !std::isfinite(ctrl_delay_) || ctrl_delay_!=0.0)
                throw std::invalid_argument("task recovery requires zero drag and ctrl_delay=0");
            mpc_->SetStateSaturation(false);
            std::vector<double> low,high,bridge_low,bridge_high;
            nh.param("/our_ipc_node/task_recovery/fence_min",low,std::vector<double>{-3,-3,.3});
            nh.param("/our_ipc_node/task_recovery/fence_max",high,std::vector<double>{3,3,2.4});
            const bool bridge_fence=nh.getParam("/ego_crazyswarm_bridge/geofence_min",bridge_low) &&
                                    nh.getParam("/ego_crazyswarm_bridge/geofence_max",bridge_high);
            if(low.size()!=3 || high.size()!=3 || (bridge_fence && (bridge_low.size()!=3 || bridge_high.size()!=3)))
                throw std::invalid_argument("invalid task recovery fence");
            task_fence_.resize(6,4); task_fence_.setZero();
            for(int axis=0;axis<3;++axis) {
                if(bridge_fence) { low[axis]=std::max(low[axis],bridge_low[axis]); high[axis]=std::min(high[axis],bridge_high[axis]); }
                if(!std::isfinite(low[axis]) || !std::isfinite(high[axis]) || low[axis]>=high[axis])
                    throw std::invalid_argument("invalid task recovery fence bounds");
                task_fence_(2*axis,axis)=1; task_fence_(2*axis,3)=-high[axis];
                task_fence_(2*axis+1,axis)=-1; task_fence_(2*axis+1,3)=low[axis];
            }
        }
        local_astar_ = std::make_shared<LoaclAstarClass>();
        local_astar_->InitMap(resolution_, map_low, map_upp);
        nh.param("/our_ipc_node/astar/planar", planar_navigation_, false);
        bool spherical_inflation=false;
        nh.param("/our_ipc_node/astar/spherical_inflation",spherical_inflation,false);
        local_astar_->SetPlanar(planar_navigation_);
        local_astar_->SetSphericalInflation(spherical_inflation);
        sfc_cache_ = std::make_shared<sfc_cache::SFCCache>();
        sfc_cache_->setParams(sfc_cache_enabled_, sfc_cache_ttl, r_tube_, sfc_cache_margin);
        sfc_cache_->setForcePeriod(sfc_cache_force_period_);   // B5：固定周期刷新（0=关）
        // local_astar_->InitMap(resolution_, Eigen::Vector3d(-5, -5, 0), Eigen::Vector3d(5, 5, 3));

        // ros topic
        astar_pub_ = nh.advertise<visualization_msgs::Marker>("astar_path", 1);
        gird_map_pub_ = nh.advertise<sensor_msgs::PointCloud2>("grid_map", 1);
        cmd_pub_ = nh.advertise<quadrotor_msgs::PositionCommand>("cmd", 1);
        mpc_path_pub_ = nh.advertise<nav_msgs::Path>("mpc_path", 1);
        sfc_pub_ = nh.advertise<visualization_msgs::MarkerArray>("sfc", 1);
        px4ctrl_pub_ = nh.advertise<mavros_msgs::AttitudeTarget>("px4ctrl", 1);
        goal_pub_ = nh.advertise<geometry_msgs::PoseStamped>("goal_pub", 1);
        bodyrate_safety_pub_ = nh.advertise<std_msgs::String>("bodyrate_safety", 1, !task_safety_enabled_);
        if (task_safety_enabled_) {
            task_status_pub_ = nh.advertise<std_msgs::String>("task_ctbr_status", 1, true);
            bridge_status_sub_ = nh.subscribe<std_msgs::String>("bridge_status", 1,
                &PlannerClass::BridgeStatusCallback, this, ros::TransportHints().tcpNoDelay());
        }
        if(task_preflight_diagnostics_)
            task_preflight_status_pub_=nh.advertise<std_msgs::String>("task_preflight_status",1,true);
#ifdef OUR_IPC_TASK_RECOVERY_TEST
        nh.param("/our_ipc_node/simulation_tests/enabled",task_test_enabled_,false);
        if(task_test_enabled_ && !simu_flag_ && !task_offline_harness_) throw std::invalid_argument("fault injection requires an explicitly marked private simulation harness");
        if(task_test_enabled_) task_test_sub_=nh.subscribe<std_msgs::String>("task_recovery_test",1,
            &PlannerClass::TestRecoveryCallback,this);
#endif

        local_pc_sub_ = nh.subscribe<sensor_msgs::PointCloud2>("local_pc", 1, &PlannerClass::LocalPcCallback, this, ros::TransportHints().tcpNoDelay());
        odom_sub_ = nh.subscribe<nav_msgs::Odometry>("odom", 1, &PlannerClass::OdomCallback, this, ros::TransportHints().tcpNoDelay());
        goal_sub_ = nh.subscribe<geometry_msgs::PoseStamped>("goal", 1, &PlannerClass::GoalCallback, this, ros::TransportHints().tcpNoDelay());
        imu_sub_ = nh.subscribe<sensor_msgs::Imu>("imu", 1, &PlannerClass::IMUCallback, this, ros::TransportHints().tcpNoDelay());
        rc_sub_ = nh.subscribe<mavros_msgs::RCIn>("rc_in", 1, &PlannerClass::RCInCallback, this, ros::TransportHints().tcpNoDelay());
        // ★ 监听 bridge 状态（topic 由 our-ipc_real.launch remap 到
        //   /ego_crazyswarm_bridge/state）。bridge 一旦进入降落/终态就冻结本节点输出，
        //   避免“bridge 接管降落 + our-IPC 仍在算”两个控制器同时在线（详见回调里的说明）。
        bridge_state_sub_ = nh.subscribe<std_msgs::String>("bridge_state", 1, &PlannerClass::BridgeStateCallback, this, ros::TransportHints().tcpNoDelay());
        if (bodyrate_reference_ || task_state_enabled_) {
            bodyrate_feedback_sub_ = nh.subscribe<mavros_msgs::AttitudeTarget>(
                "bodyrate_feedback", 128, &PlannerClass::BodyrateFeedbackCallback,
                this, ros::TransportHints().tcpNoDelay());
        }
        if(task_state_enabled_ && task_hover_feedback_enabled_)
            task_hover_sub_=nh.subscribe<mavros_msgs::AttitudeTarget>("task_hover_feedback",32,
                &PlannerClass::TaskHoverFeedbackCallback,this,ros::TransportHints().tcpNoDelay());
        if(task_split_equilibrium_)
            task_equilibrium_sub_=nh.subscribe<mavros_msgs::AttitudeTarget>("task_hover_equilibrium",32,
                &PlannerClass::TaskEquilibriumCallback,this,ros::TransportHints().tcpNoDelay());

        timer_ = nh.createTimer(ros::Duration(1.0/freq), &PlannerClass::TimerCallback, this, false, true);

        // ---- 日志：每次运行写独立文件，避免历史数据被 trunc 覆盖 ----
        mkdir(log_dir_.c_str(), 0755);   // 已存在时返回 EEXIST，直接忽略
        log_path_ = log_dir_ + "/" + run_tag_ + "_" + TimeStamp() + ".csv";
        write_time_.open(log_path_.c_str(), std::ios::out | std::ios::trunc);
        if (!write_time_.is_open()) {
            ROS_ERROR("[OUR-IPC LOG] cannot open %s", log_path_.c_str());
        }
        ROS_INFO("\033[1;36m[OUR-IPC LOG] time_consuming -> %s\033[0m", log_path_.c_str());
        log_times_.resize(5, 1);
        start_mono_ = std::chrono::steady_clock::now();   // 2026-10-08：monotonic 起点
        WriteLogHeader();
        if (task_safety_enabled_) {
            ros::NodeHandle watchdog_nh(nh);
            watchdog_nh.setCallbackQueue(&task_watchdog_queue_);
            task_watchdog_ = watchdog_nh.createWallTimer(ros::WallDuration(0.01),
                &PlannerClass::TaskWatchdogCallback, this);
            task_watchdog_spinner_.reset(new ros::AsyncSpinner(1, &task_watchdog_queue_));
            task_watchdog_spinner_->start();
        }
    }
    ~PlannerClass() {
        task_watchdog_.stop();
        if (task_watchdog_spinner_) task_watchdog_spinner_->stop();
    }

private:
    void AstarPublish(std::vector<Eigen::Vector3d>& nodes, uint8_t type, double scale) {
        visualization_msgs::Marker node_vis; 
        node_vis.header.frame_id = "world";
        node_vis.header.stamp = ros::Time::now();

        if (type == 0) {
            node_vis.ns = "astar_path";
            node_vis.color.a = 1.0;
            node_vis.color.r = 0.0;
            node_vis.color.g = 0.0;
            node_vis.color.b = 0.0;
        } else if (type == 1) {
            node_vis.ns = "floyd_path";
            node_vis.color.a = 1.0;
            node_vis.color.r = 1.0;
            node_vis.color.g = 0.0;
            node_vis.color.b = 0.0;
        } else if (type == 2) {
            node_vis.ns = "short_path";
            node_vis.color.a = 1.0;
            node_vis.color.r = 0.0;
            node_vis.color.g = 0.0;
            node_vis.color.b = 1.0;
        } else if (type == 3) {
            node_vis.ns = "set_points";
            node_vis.color.a = 1.0;
            node_vis.color.r = 0.0;
            node_vis.color.g = 1.0;
            node_vis.color.b = 0.0;
        }

        node_vis.type = visualization_msgs::Marker::CUBE_LIST;
        node_vis.action = visualization_msgs::Marker::ADD;
        node_vis.id = 0;
        node_vis.pose.orientation.x = 0.0;
        node_vis.pose.orientation.y = 0.0;
        node_vis.pose.orientation.z = 0.0;
        node_vis.pose.orientation.w = 1.0;
        
        node_vis.scale.x = scale;
        node_vis.scale.y = scale;
        node_vis.scale.z = scale;

        geometry_msgs::Point pt;
        for (int i = 0; i < int(nodes.size()); i++) {
            Eigen::Vector3d coord = nodes[i];
            pt.x = coord(0);
            pt.y = coord(1);
            pt.z = coord(2);
            node_vis.points.push_back(pt);
        }
        astar_pub_.publish(node_vis);
    }
    void CmdPublish(Eigen::Vector3d p_r, Eigen::Vector3d v_r, Eigen::Vector3d a_r, Eigen::Vector3d j_r,
                    bool allow_brake = true, bool smooth_cmd = true) {
        std::unique_lock<std::recursive_mutex> safety_lock(task_safety_mutex_, std::defer_lock);
        if (task_safety_enabled_) {
            safety_lock.lock();
            if (!p_r.allFinite() || !v_r.allFinite() || !a_r.allFinite() || !j_r.allFinite())
                TaskFault("non-finite MPC reference");
            if (!TaskMayPublish()) return;
            if(task_recovery_enabled_ && TaskSteadyNow()>task_output_deadline_) {
                TaskFault("MPC plan expired before reference publication"); return;
            }
        }
        // 补丁 3.12：发布出去的位置限速。
        // CF 链路的 bridge 是 position 模式，把本字段原样当位置指令；而它是 MPC 从实测
        // 状态外推 ctrl_delay 秒的轨迹点（当前 0.4 s）。换目标/重规划时前视向量方向突变，
        // 逐 tick 变化可达 ~0.58 m（实测 max_jump=0.534 m），会触发 bridge 的
        // maximum_command_jump 检查；而 bridge 进 HOLDING 后不会回 TRACKING，1 s 后即
        // 自动降落（实测 2026-09-10）。所以在源头限速，而不是不停放宽 bridge 阈值。
        const bool takeover_reset = cmd_pos_reset_;
        if (cmd_pos_reset_) {            // 刚进 Command/Hover：重新起步，不做限速
            cmd_pos_reset_ = false;
            cmd_pos_valid_ = false;
            cmd_vel_valid_ = false;      // 速度/加速度也从新命令重新起步
        }

        // ★ position 模式「刹不住车」→ 前瞻封顶（停不住就收窄/取负前瞻）。
        //   机理：position 模式下 CF 只会追 position 字段，而它是「实测位置 + ctrl_delay 前瞻」；
        //   只要飞机在动、前瞻为正，这个点就永远领先飞机 → CF 一直往前追 → MPC 想刹车也
        //   刹不住。实测（2026-09-15 flight_0915_1705）：最后一个目标在飞机后方 2 m，飞机
        //   以 ~0.45 m/s 一路滑到 x=3.89（越过围栏 3.8）被 bridge 强制降落。
        //   修法（连续量，没有开关状态，避免“刹停→释放→再冲”的极限环）：
        //     沿速度方向的前瞻 along 不允许超过「到目标还剩的沿程距离 − 刹车距离」：
        //         along_max = d_along − |v|²/(2·a_dec)
        //     目标在正前方且还远 → along_max 很大 → 完全不影响正常巡航（实测不变）；
        //     快到目标（d_along 接近刹车距离）→ along_max 收窄 → 自动减速，不再冲过头；
        //     目标在后方（d_along<0）→ along_max 为负 → setpoint 落到飞机后方 → 真刹车；
        //     负前瞻量封底在 −cmd_lead_brake_·|v|（避免变成“全速倒飞”）。
        //   横向/纵向分量都保留，只改沿速度方向的分量；v→0 时整个修正自然归零。
        //   ⚠ 只在 |v| > brake_v_enter_ 时生效：悬停时 v_hat 是噪声方向，且 ctrl_delay 前瞻里的
        //     “+½·ctrl_delay²·a” 项是防下沉偏置（见 param_real.yaml 的 ctrl_delay 说明），
        //     不能被动到。
        if (cmd_lead_brake_ > 0.0 && allow_brake) {
            static ros::Time mode_stamp(0);      // bridge 是 position 还是 full_state（1 Hz 重读）
            if ((ros::Time::now() - mode_stamp).toSec() > 1.0) {
                mode_stamp = ros::Time::now();
                std::string bridge_mode;
                // full_state 下改由 cmd_lead_brake_full_state 控制（2026-09-28 撞边事故修复）；bridge 未起 → 保持启用
                bool bridge_is_full = ros::param::get("/ego_crazyswarm_bridge/mode", bridge_mode) &&
                                   bridge_mode.find("full") != std::string::npos;
                full_state_brake_ = bridge_is_full;
                // 2026-09-28 撞边事故修复：full_state 不再自动停用前瞻封顶（原假设"速度前馈足够
                // 刹车"被实飞证伪：高速越点后形成自持巡航平衡）。改由参数控制，默认开。
                brake_enabled_ = bridge_is_full ? cmd_lead_brake_full_state_ : true;
            }
            double v_norm = odom_v_.norm();
            if (brake_enabled_ && v_norm > brake_v_enter_) {
                Eigen::Vector3d v_hat = odom_v_ / v_norm;
                Eigen::Vector3d to_goal = goal_p_ - odom_p_;
                double dist_goal = to_goal.norm();
                double d_along = to_goal.dot(v_hat);                  // 负 = 目标在速度后方
                double d_stop = v_norm * v_norm / (2.0 * brake_a_dec_);
                double along_max = d_along - d_stop;
                Eigen::Vector3d lead = p_r - odom_p_;
                double along = lead.dot(v_hat);
                // 只在「目标基本在正前方（±60°）」或「目标确实在后方（≥ behind_min）」时干预：
                // 侧后方目标（RViz 点到斜后 1 m 外）不该被这里限速，交给 MPC 正常绕。
                bool relevant = (d_along > 0.5 * dist_goal) || (-d_along > brake_goal_behind_min_);
                if (relevant && along > along_max) {
                    double along_cmd = std::max(along_max, -(cmd_lead_brake_ * v_norm));
                    p_r = odom_p_ + (lead - along * v_hat) + along_cmd * v_hat;
                    // 2026-09-28 修复（full_state 刹车段）：真刹车（along_cmd<0，目标已在
                    // 制动距离内/后方）时不许 v/a 沿程继续巡航——否则「位置说刹、速度说
                    // 巡航」在 CF 的 a = a_ff + kp·Δp + kd·Δv 回路里形成自持巡航平衡
                    // （实飞锁定 0.55 m/s）。沿 v̂ 分量清零，刹车交给 kp/kd 修正完成。
                    if (full_state_brake_ && along_cmd < 0.0) {
                        double s_v = v_r.dot(v_hat);
                        if (s_v > 0.0) v_r = v_r - s_v * v_hat;
                        double s_a = a_r.dot(v_hat);
                        if (s_a > 0.0) a_r = a_r - s_a * v_hat;
                    }
                    static ros::Time log_stamp(0);
                    if ((ros::Time::now() - log_stamp).toSec() > 1.0) {
                        log_stamp = ros::Time::now();
                        ROS_WARN("\033[45;37m[CMD] lead capped: d_goal=%.2f (along %+.2f, need stop %.2f) "
                                 "|v|=%.2f -> lead %+.2f m (was %+.2f)\033[0m",
                                 dist_goal, d_along, d_stop, v_norm, along_cmd, along);
                    }
                }
            }
        }

        // 接管第一拍必须锚在当前实测状态。ctrl_delay 前瞻点可能在起飞后的
        // 速度/加速度估计下偏离飞机，bridge 会按 takeover_max_position_error
        // 拒绝这条轨迹。第一拍只建立当前位置、零速度、零加速度的安全轨迹，
        // 下一拍再由 MPC 前瞻和 tracking controller 接管。
        if (takeover_reset && mode_ == Command) {
            p_r = odom_p_;
            v_r.setZero();
            a_r.setZero();
            j_r.setZero();
        }

        // ★ 速度/加速度连续性限速（full_state 模式必需，position 模式无害）。
        //   机理：position 下 our-IPC 的 velocity/acceleration **被 CF 丢掉**（bridge 只发
        //   Position，固件解码前又 memset），所以它们怎么跳都无所谓；full_state 下这两个
        //   字段会被**直接执行** —— 而 MPC 每拍重解会让 v(t+ctrl_delay) 跟着跳。
        //   实测（2026-09-16 隔离台架，2 2000 拍）：|Δv| p99 = 0.052 m/s/拍（≈5 m/s²）、
        //   max = 0.34 m/s/拍（≈34 m/s²）；|Δa| max = 0.72 m/s²/拍（≈72 m/s³）；
        //   7.7% 的拍超过 2·a_max。bridge 只查 |v|≤0.85 / |a|≤1.30 绝对上限，**不查 jerk**。
        //   取值：v 取 2×a_max = 1.4 m/s² —— 规划自身的加减速 ≤a_max=0.7 不会被削顶
        //   （刹车能力不变），只削「重解跳变」；a 取 5 m/s³（≈ 实测 p99）。
        //   ⚠ 冻结/HOLD 分支传 smooth_cmd=false：那时要的是立刻发 0（CF 立即停），不要斜坡。
        if (smooth_cmd && cmd_vel_valid_) {
            if (cmd_vel_rate_max_ > 0.0) {
                Eigen::Vector3d dv = v_r - last_cmd_vel_;
                double dvn = dv.norm();
                double dv_max = cmd_vel_rate_max_ * dt_;
                if (dvn > dv_max && dvn > 1e-9) v_r = last_cmd_vel_ + dv * (dv_max / dvn);
            }
            if (cmd_acc_rate_max_ > 0.0) {
                Eigen::Vector3d da = a_r - last_cmd_acc_;
                double dan = da.norm();
                double da_max = cmd_acc_rate_max_ * dt_;
                if (dan > da_max && dan > 1e-9) a_r = last_cmd_acc_ + da * (da_max / dan);
            }
        }
        last_cmd_vel_ = v_r;
        last_cmd_acc_ = a_r;
        cmd_vel_valid_ = true;

        if (!task_recovery_enabled_ && cmd_pos_rate_max_ > 0.0 && cmd_pos_valid_) {
            Eigen::Vector3d delta = p_r - last_cmd_pos_;
            double dist = delta.norm();
            double max_step = cmd_pos_rate_max_ * dt_;
            if (dist > max_step && dist > 1e-9) p_r = last_cmd_pos_ + delta * (max_step / dist);
        }

        // ★ 把指令位置钳进 bridge 电子围栏（留 10 cm）：our-IPC 自己没有围栏，而 position 模式下
        //   无人机带着位置环滞后 + 惯性会“过冲”—— 实测目标点在框内，飞机却冲到 x=3.94 >
        //   围栏 3.8 撞到场地边界，同时指令越界会让 bridge 进 HOLDING（终态，只能降落）。
        //   在源头钳住后，指令永不越界，飞机最多贴到绿框内沿。
        //   围栏值从 bridge 的 rosparam 读（1 Hz 限流重读；bridge 未启动 → 不钳）。
        static ros::Time fence_stamp(0);
        static bool fence_valid = false;
        static Eigen::Vector3d fence_min = Eigen::Vector3d::Zero();
        static Eigen::Vector3d fence_max = Eigen::Vector3d::Zero();
        if ((ros::Time::now() - fence_stamp).toSec() > 1.0) {
            fence_stamp = ros::Time::now();
            std::vector<double> gmin, gmax;
            fence_valid = ros::param::get("/ego_crazyswarm_bridge/geofence_min", gmin) &&
                          ros::param::get("/ego_crazyswarm_bridge/geofence_max", gmax) &&
                          gmin.size() >= 3 && gmax.size() >= 3;
            if (fence_valid) {
                fence_min << gmin[0], gmin[1], gmin[2];
                fence_max << gmax[0], gmax[1], gmax[2];
            }
        }
        if (fence_valid && !task_recovery_enabled_) {
            const double m = 0.10;
            if (p_r.x() < fence_min.x()+m) p_r.x() = fence_min.x()+m;
            if (p_r.x() > fence_max.x()-m) p_r.x() = fence_max.x()-m;
            if (p_r.y() < fence_min.y()+m) p_r.y() = fence_min.y()+m;
            if (p_r.y() > fence_max.y()-m) p_r.y() = fence_max.y()-m;
            if (p_r.z() < fence_min.z()+m) p_r.z() = fence_min.z()+m;
            if (p_r.z() > fence_max.z()-m) p_r.z() = fence_max.z()-m;
        }

        last_cmd_pos_ = p_r;
        cmd_pos_valid_ = true;

        quadrotor_msgs::PositionCommand msg;
        msg.header.frame_id = "world";
        msg.header.stamp    = ros::Time::now();
        msg.position.x      = p_r.x();
        msg.position.y      = p_r.y();
        msg.position.z      = p_r.z();
        msg.velocity.x      = v_r.x();
        msg.velocity.y      = v_r.y();
        msg.velocity.z      = v_r.z();
        msg.acceleration.x  = a_r.x();
        msg.acceleration.y  = a_r.y();
        msg.acceleration.z  = a_r.z();
        msg.jerk.x          = j_r.x();
        msg.jerk.y          = j_r.y();
        msg.jerk.z          = j_r.z();
        if (yaw_ctrl_flag_) {
            double yaw_error = yaw_r_ - yaw_;
            if (yaw_error >  M_PI) yaw_error -= M_PI * 2;
            if (yaw_error < -M_PI) yaw_error += M_PI * 2;
            double yaw_cmd = yaw_ + yaw_error * 0.1;
            // 实飞补丁 3.2：相邻两帧 yaw 指令限速（避免 100 Hz 下等效 ~10 rad/s 的转速）。
            // yaw_rate_max_ <= 0 时关闭（仿真保持原行为）；实飞 param_real.yaml = 0.8。
            if (yaw_rate_max_ > 0.0) {
                double step = yaw_cmd - last_yaw_cmd_;
                if (step >  M_PI) step -= M_PI * 2;
                if (step < -M_PI) step += M_PI * 2;
                double max_step = yaw_rate_max_ * dt_;
                if (step >  max_step) step =  max_step;
                if (step < -max_step) step = -max_step;
                yaw_cmd = last_yaw_cmd_ + step;
                if (yaw_cmd >  M_PI) yaw_cmd -= M_PI * 2;
                if (yaw_cmd < -M_PI) yaw_cmd += M_PI * 2;
            }
            last_yaw_cmd_ = yaw_cmd;
            msg.yaw     = yaw_cmd;
            msg.yaw_dot = 0;
        } else {
            msg.yaw     = 0;
            msg.yaw_dot = 0;
            last_yaw_cmd_ = 0;
        }
        msg.trajectory_id   = trajectory_id_;
        msg.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
        if (task_safety_enabled_ && (!std::isfinite(msg.yaw) || !std::isfinite(msg.yaw_dot))) {
            TaskFault("non-finite yaw reference"); return;
        }
        cmd_pub_.publish(msg);
    }
    void MPCPathPublish(std::vector<Eigen::Vector3d> &pt) {
        nav_msgs::Path msg;
        msg.header.frame_id = "world";
        msg.header.stamp = ros::Time::now();
        for (int i = 0; i < pt.size(); i++) {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = pt[i].x();
            pose.pose.position.y = pt[i].y();
            pose.pose.position.z = pt[i].z();
            msg.poses.push_back(pose);
            // std::cout << "mpc path " << i << ": " << pt[i].transpose() << std::endl;
        }
        mpc_path_pub_.publish(msg);
    }
    static std::string TimeStamp(void) {
        char buf[32];
        std::time_t t = std::time(nullptr);
        std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&t));
        return std::string(buf);
    }
    void WriteLogHeader(void) {
        write_time_ << "mapping, replan, sfc, mpc, df, "
                    << "mpc_ok, sfc_calls, sfc_reuse, ex, ey, ez, min_obs, "
                    << "thrust_cmd, rate_max, dist_goal, event, "
                    << "sfc_total, replan_total, mpc_bad_total, sat_total, "
                    << "log_extra, cycle_total, nav, mode, rebuild, invalid_reason, "
                    << "cache_check, r_tube, sfc_gen, px, py, pz, vx, vy, vz, "
                    << "ref_x, ref_y, ref_z, te_res_p95, te_coef, tube_extra, "
                    << "cycle_id, t_mono_s, t_wall_s, odom_stamp_s, cloud_stamp_s, "
                    << "plan_stamp_s, cache_stamp_s, ref_index, ref_kind, "
                    << "p_opt_x, p_opt_y, p_opt_z, pub_stamp_s, corridor_gen, "
                    << "monitor_en, ctrl_abn, thr_now, "
                    << "bodyrate_hover_u, acc_model_valid, acc_model_u, acc_model_input_stamp_s, "
                    << "acc_model_age_s, acc_model_ax, acc_model_ay, acc_model_az, "
                    << "mpc_ref_stamp_s, mpc_ref_delay_s, mpc_ref_valid, mpc_state_stamp_s, "
                    << "p1_mode, p1_valid, p1_land, p1_force_sat, p1_rate_sat, p1_thrust_sat, p1_i_frozen, "
                    << "p1_ref_x, p1_ref_y, p1_ref_z, p1_ref_vx, p1_ref_vy, p1_ref_vz, "
                    << "p1_ref_ax, p1_ref_ay, p1_ref_az, p1_ref_jx, p1_ref_jy, p1_ref_jz, "
                    << "p1_fx, p1_fy, p1_fz, p1_ix, p1_iy, p1_iz, "
                    << "p1_wx, p1_wy, p1_wz, p1_tilt_rad, p1_ref_stamp_s, p1_u, p1_force_n, "
                    << "p1_qx, p1_qy, p1_qz, p1_qw, p1_qdx, p1_qdy, p1_qdz, p1_qdw, "
                    << "p1_raw_fx, p1_raw_fy, p1_raw_fz, task_recovery, task_plan_age_s, task_reuse_total, task_hold_total, task_ax, task_ay, task_az, task_acc_fit_valid, task_acc_fit_residual, task_scale_updates, task_scale_input, task_heading_ref, task_model_valid, task_hover_init_updates, "
                    << "same_time_valid, same_time_reason, same_time_ex, same_time_ey, same_time_ez, "
                    << "same_time_odom_stamp_s, prior_plan_source_s, prior_plan_publish_s, prior_plan_age_s, prior_plan_id, "
                    << "same_time_px, same_time_py, same_time_pz, prior_pred_x, prior_pred_y, prior_pred_z, "
                    << "budget_consistent, budget_speed_upper, budget_track_reserved, budget_monitor_threshold, "
                    << "budget_ref_margin, budget_ref_covered, budget_cache_invalidated, "
                    << "m3_enabled, m3_gate, m3_base, m3_extra, m3_effective_radius, m3_cache_radius, "
                    << "m3_raw_margin, m3_effective_margin, m3_epsilon, m3_radius_error, m3_ref_repairs, "
                    << "m3_qp_predicted_margin, m3_published" << std::endl;
    }
    void WriteLogTime(void) {
        // 2026-10-08：大时间戳（~1.79e9）在默认 6 位有效数字下会写成 1.79143e+09，
        // 丢失亚秒精度 → 统一 fixed(6)：所有浮点列 1µs 分辨率（数值语义不变）。
        write_time_ << std::fixed << std::setprecision(6);
        const Eigen::Vector3d log_p=bodyrate_reference_?mode2_state_log_.p:odom_p_;
        const Eigen::Vector3d log_v=bodyrate_reference_?mode2_state_log_.v:odom_v_;
        for (int i = 0; i < log_times_.size(); i++) {
            write_time_ << log_times_[i] << ", ";
            log_times_[i] = 0.0;
        }
        write_time_ << (mpc_ok_ ? 1 : 0) << ", "
                    << sfc_calls_cycle_ << ", "
                    << sfc_reuse_steps_ << ", "
                    << e_track_.x() << ", " << e_track_.y() << ", " << e_track_.z() << ", "
                    << min_obs_dist_ << ", "
                    << thrust_log_ << ", "
                    << rate_max_log_ << ", "
                    << dist_goal_ << ", "
                    << event_bits_ << ", "
                    << sfc_total_ << ", " << replan_total_ << ", "
                    << mpc_bad_total_ << ", " << sat_total_ << ", "
                    << log_extra_ms_ << ", "
                    << cycle_total_ms_ << ", "
                    << (nav_flag_ ? 1 : 0) << ", "
                    << (int)mode_ << ", "
                    << (sfc_calls_cycle_ > 0 ? 1 : 0) << ", "
                    << invalid_reason_ << ", "
                    << cache_check_ms_ << ", "
                    << r_tube_ << ", "
                    << sfc_gen_ms_ << ", "
                    << log_p.x() << ", " << log_p.y() << ", " << log_p.z() << ", "
                    << log_v.x() << ", " << log_v.y() << ", " << log_v.z() << ", "
                    << ref_p_.x() << ", " << ref_p_.y() << ", " << ref_p_.z() << ", "
                    << te_res_p95_log_ << ", " << thr2acc_ << ", " << tube_extra_ << ", "
                    // ---- 2026-10-08：时间对齐与诊断字段（追加列；旧列序不变）----
                    << cycle_id_++ << ", "
                    << std::chrono::duration<double>(std::chrono::steady_clock::now() - start_mono_).count() << ", "
                    << ros::Time::now().toSec() << ", "
                    << (bodyrate_reference_?mode2_state_log_.stamp:odom_time_.toSec()) << ", "
                    << cloud_time_.toSec() << ", "
                    << last_mpc_time_.toSec() << ", "
                    << cache_stamp_.toSec() << ", "
                    << astar_index_ << ", "
                    // ref_kind：ex/ey/ez 用的是哪种参考。
                    //   0 = MPC 一步外推（2026-11-13 之前的旧口径；实测就是 |v|·MPC_STEP，
                    //       记录的是指令速度而不是跟踪质量，见 planner.cpp 的说明）
                    //   1 = 最近的离散路径点（当前口径；e_track_ = odom_p_ - ref_p_）
                    << 1 << ", "
                    << p_opt_log_.x() << ", " << p_opt_log_.y() << ", " << p_opt_log_.z() << ", "
                    << pub_stamp_.toSec() << ", "
                    << sfc_total_ << ", "
                    << (tube_monitor_en_ ? 1 : 0) << ", "
                    << (ctrl_abnormal_ ? 1 : 0) << ", "
                    << thr_now_ << ", "
                    << (bodyrate_reference_ ? bodyrate_hover_u_ : 0.0) << ", "
                    << (acc_model_log_.valid ? 1 : 0) << ", "
                    << acc_model_log_.input.thrust << ", " << acc_model_log_.input.stamp_s << ", "
                    << acc_model_log_.age_s << ", "
                    << acc_model_log_.acceleration.x() << ", "
                    << acc_model_log_.acceleration.y() << ", "
                    << acc_model_log_.acceleration.z() << ", "
                    << mpc_ref_stamp_.toSec() << ", " << mpc_ref_delay_ << ", "
                    << (mpc_ref_valid_ ? 1 : 0) << ", " << mpc_state_stamp_.toSec()
                    << ", " << mode2_output_.mode << ", " << mode2_output_.valid
                    << ", " << mode2_output_.request_land << ", " << mode2_output_.force_limited
                    << ", " << mode2_output_.rate_limited << ", " << mode2_output_.thrust_limited
                    << ", " << mode2_output_.integral_frozen
                    << ", " << mode2_output_.ref.p.x() << ", " << mode2_output_.ref.p.y() << ", " << mode2_output_.ref.p.z()
                    << ", " << mode2_output_.ref.v.x() << ", " << mode2_output_.ref.v.y() << ", " << mode2_output_.ref.v.z()
                    << ", " << mode2_output_.ref.a.x() << ", " << mode2_output_.ref.a.y() << ", " << mode2_output_.ref.a.z()
                    << ", " << mode2_output_.ref.j.x() << ", " << mode2_output_.ref.j.y() << ", " << mode2_output_.ref.j.z()
                    << ", " << mode2_output_.force.x() << ", " << mode2_output_.force.y() << ", " << mode2_output_.force.z()
                    << ", " << mode2_output_.integral.x() << ", " << mode2_output_.integral.y() << ", " << mode2_output_.integral.z()
                    << ", " << mode2_output_.omega.x() << ", " << mode2_output_.omega.y() << ", " << mode2_output_.omega.z()
                    << ", " << mode2_output_.tilt_rad << ", " << mode2_output_.ref.stamp
                    << ", " << mode2_output_.thrust << ", " << mode2_output_.body_force_n
                    << ", " << mode2_state_log_.q.x() << ", " << mode2_state_log_.q.y()
                    << ", " << mode2_state_log_.q.z() << ", " << mode2_state_log_.q.w()
                    << ", " << mode2_output_.desired_q.x() << ", " << mode2_output_.desired_q.y()
                    << ", " << mode2_output_.desired_q.z() << ", " << mode2_output_.desired_q.w()
                    << ", " << mode2_output_.force_raw.x() << ", " << mode2_output_.force_raw.y()
                    << ", " << mode2_output_.force_raw.z()
                    << ", " << (task_recovery_enabled_?task_recovery_state_:"DISABLED")
                    << ", " << task_plan_age_log_ << ", " << task_reuse_total_ << ", " << task_hold_total_
                    << ", " << odom_a_.x() << ", " << odom_a_.y() << ", " << odom_a_.z()
                    << ", " << task_velocity_acc_.valid << ", " << task_velocity_acc_.residual
                    << ", " << task_scale_updates_ << ", " << task_scale_input_ << ", " << yaw_r_
                    << ", " << acc_model_estimate_.valid
                    << ", " << task_hover_init_updates_
                    << ", " << revision_residual_.valid << ", " << revision_residual_.reason
                    << ", " << revision_residual_.error.x() << ", " << revision_residual_.error.y() << ", " << revision_residual_.error.z()
                    << ", " << revision_residual_.observation_stamp << ", " << revision_residual_.source_stamp
                    << ", " << revision_residual_.publication_stamp << ", " << revision_residual_.age << ", " << revision_residual_.plan_id
                    << ", " << revision_residual_.observed.x() << ", " << revision_residual_.observed.y() << ", " << revision_residual_.observed.z()
                    << ", " << revision_residual_.predicted.x() << ", " << revision_residual_.predicted.y() << ", " << revision_residual_.predicted.z()
                    << ", " << revision_budget_ << ", " << revision_current_budget_.window_speed_upper
                    << ", " << revision_current_budget_.reserved_tracking << ", " << revision_current_budget_.monitor_threshold
                    << ", " << revision_window_margin_ << ", " << revision_window_covered_ << ", " << revision_cache_invalidated_
                    << ", " << m3_enabled_ << ", " << m3_gate_ << ", " << m3_base_ << ", " << m3_extra_
                    << ", " << r_tube_ << ", " << (sfc_cache_?sfc_cache_->shrink():0.)
                    << ", " << m3_raw_margin_ << ", " << m3_effective_margin_ << ", " << m3_epsilon_
                    << ", " << m3_radius_error_ << ", " << m3_repair_ << ", " << m3_qp_min_ << ", " << m3_published_
                    << std::endl;
        // 每周期量清零（min_obs / 累计量 / 状态量保留）
        sfc_calls_cycle_ = 0;
        event_bits_ = 0;
        mpc_ok_ = true;
        log_extra_ms_ = 0.0;
        sfc_gen_ms_ = 0.0;
        sfc_reuse_steps_ = 0;
        cache_check_ms_ = 0.0;
        invalid_reason_ = 0;
    }
    
    void RunBoundedBodyrate();
    our_ipc::Mode2State Mode2StateSnapshot() {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        our_ipc::Mode2State state;
        state.p=odom_p_; state.v=odom_v_; state.q=odom_q_; state.stamp=odom_time_.toSec();
        acc_model_log_=acc_model_estimate_;
        return state;
    }

    void ComputeThrust(Eigen::Vector3d acc) {
        const Eigen::Vector3d zB = odom_q_ * Eigen::Vector3d::UnitZ();
        double des_acc_norm = acc.dot(zB);
        thrust_ = des_acc_norm / thr2acc_;
    }
    void ConvertCommand(Eigen::Vector3d acc, Eigen::Vector3d jerk) {
        Eigen::Vector3d xB, yB, zB, xC;
        if (yaw_ctrl_flag_) {
            double yaw_error = yaw_r_ - yaw_;
            if (yaw_error >  M_PI) yaw_error -= M_PI * 2;
            if (yaw_error < -M_PI) yaw_error += M_PI * 2;
            yaw_dot_r_ = yaw_error * yaw_gain_;
        } else {
            yaw_dot_r_ = (0 - yaw_) * yaw_gain_;
        }
        // 2026-11-02 修复：期望姿态的水平参考轴必须用【期望 yaw】构造。
        // 原实现用实测 yaw_：ZYX 欧拉角在 roll/pitch != 0 时会把机体滚转计入
        // yaw，使 xC 跟着实测姿态一起转 -> Rd 水平轴随之偏转 -> e_R 出现与
        // 漂移同向的恒定分量 -> 姿态反馈持续输出同向角速度，构成正反馈。
        // 20261102_172145 实测：roll 0.79°->3.47° 期间 yaw_ 同时漂 -2.51°->+0.09°，
        // 由 br_x=0.1638 反推 e_R_x=-2.681°，与 yaw 漂移 2.60° 几乎相等；
        // 构造加速度随之涨到 0.763 越过 ±0.60 触发 raw state 退出。
        // 注意：yaw 通道仍由 yaw_dot_r_(yaw_gain) 与 kYaw 独立负责，kR 只作用 roll/pitch。
        const double yaw_h_ref = yaw_ctrl_flag_ ? yaw_r_ : 0.0;
        xC << std::cos(yaw_h_ref), std::sin(yaw_h_ref), 0;

        zB = acc.normalized();
        // ---- 阶段 3 保护②：横轴奇异（|zB×xC| → 0，大倾角时 cross 退化）----
        // 替代轴：用上一周期期望 xB 在当前 zB 垂直面上的投影方向构造 yB
        Eigen::Vector3d yB_raw = zB.cross(xC);
        if (tracking_ctrl_.params().protection_enabled && yB_raw.norm() < tc_axis_sin_min_) {
            Eigen::Vector3d xB_prev = u_q_.toRotationMatrix().col(0);
            Eigen::Vector3d yB_alt  = zB.cross(xB_prev);
            if (yB_alt.norm() < 1e-3) yB_alt = zB.cross(Eigen::Vector3d::UnitY());  // 兜底
            yB = yB_alt.normalized();
            event_bits_ |= EV_PROTECT;
        } else {
            yB = yB_raw.normalized();
        }
        xB = yB.cross(zB);
        Eigen::Matrix3d R;
        R << xB, yB, zB;
        u_q_ = R;

        Eigen::Vector3d hw = (jerk - (zB.dot(jerk) * zB)) / acc.norm();
        rate_.x() = -hw.dot(yB);
        rate_.y() = hw.dot(xB);
        rate_.z() = yaw_dot_r_ * zB.dot(Eigen::Vector3d(0, 0, 1));
    }
    bool estimateThrustModel(const Eigen::Vector3d &est_a)
    {
        if (hover_esti_flag_ == false) {
            if(task_state_enabled_ && task_learn_scale_) return true;
            thr2acc_ = 9.81 / hover_perc_;
            return true;
        }
        if (mode_ != Command) {
            P_ = te_p0_;
            thr2acc_ = 9.81 / hover_perc_;
            return true;
        }
        ros::Time t_now = ros::Time::now();
        if (timed_thrust_.size() == 0) return false;

        while (timed_thrust_.size() >= 1) {
            // ---- 一级修复：每轮重新读队首 ----
            // 旧实现 t_t 在循环外只取一次：超龄分支 pop 后仍用旧 t_t 判断 →
            // 一次调用会把整个队列（含新鲜样本）全部清空。改为每轮读 front。
            const std::pair<ros::Time, double> t_t = timed_thrust_.front();
            double delta_t = (t_now - t_t.first).toSec();
            if (delta_t > te_max_age_) {
                timed_thrust_.pop();
                continue;
            } 
            if (delta_t < te_min_delay_) {
                return false;
            }

            /* Recursive least squares algorithm with vanishing memory */
            double thr = t_t.second;
            timed_thrust_.pop();
            /* Model: est_a(2) = thr2acc * thr */
            double R = te_r_; // using Kalman filter
            double K = P_ / (P_ + R);
            // ---- 三级闭环：残差 = 更新前模型的预测误差（推力→加速度，m/s²）----
            const double te_res_now = est_a(2) - thr * thr2acc_;
            thr2acc_ = thr2acc_ + K * (est_a(2) - thr * thr2acc_);
            P_ = (1 - K * thr) * P_;
            if (te_res_win_ > 0) {
                te_res_.push_back(te_res_now);
                while (static_cast<int>(te_res_.size()) > te_res_win_) te_res_.pop_front();
            }
            double hover_percentage = 9.81 / thr2acc_;
            if (hover_percentage > te_hover_max_ || hover_percentage < te_hover_min_) {
                // ROS_INFO_THROTTLE(1, "Estimated hover_percentage >0.8 or <0.1! Perhaps the accel vibration is too high!");
                thr2acc_ = hover_percentage > te_hover_max_ ? 9.81 / te_hover_max_ : thr2acc_;
                thr2acc_ = hover_percentage < te_hover_min_ ? 9.81 / te_hover_min_ : thr2acc_;
            }
            // ROS_WARN("[PX4CTRL] hover_percentage = %f", hover_percentage);
            return true;
        }
        return false;
    }

    // ---- 三级闭环：推力残差统计 + 在线保守化（手册 §6.5）----
    // 统计总在跑（日志 te_res_p95）；动作（setShrink / invalidate）由
    // tube_conservative_en_ 控制（默认关，行为与之前完全一致）。
    // 触发：|res| p95 > base×ratio → 收缩扩充 extra = min(max, gain×(p95−base))，
    // 立即 setShrink(r_tube+extra) 并 invalidate（下周期重建即用新半径）；
    // 恢复：p95 < trigger×0.7 回落（滞回）。
    void applyTubeConservatism() {
        if(m3_enabled_) return; // handled before corridor assembly, never after publication
        if (te_res_.empty()) return;
        std::vector<double> aabs;
        aabs.reserve(te_res_.size());
        double sum = 0.0;
        for (double v : te_res_) { const double av = std::fabs(v); aabs.push_back(av); sum += av; }
        te_res_mean_ = sum / aabs.size();
        const size_t k = static_cast<size_t>(0.95 * (aabs.size() - 1));
        std::nth_element(aabs.begin(), aabs.begin() + k, aabs.end());
        te_res_p95_log_ = aabs[k];
        if (!tube_conservative_en_ || r_tube_ <= 0.0 || !sfc_cache_) return;
        // ---- 触发判据（定稿）：推力系数偏移为主 ----
        // 残差 p95 尖峰在正常机动段同样常见（实测背景 ~1.2~1.5，特异性差）；
        // 系数 thr2acc 相对基准的偏移是“执行侧效率失配”的持续观测量
        // （hover_thrust 注入 0.77 实测 −11%，正常飞行 ±1%）。
        const double coef_dev = te_coef0_ > 1e-6 ? std::fabs(thr2acc_ - te_coef0_) / te_coef0_ : 0.0;
        // 冷启动/瞬态保护：dev 超容差需连续 te_coef_n_ 周期（默认 1 s）才动作——
        // RLS 起始与起飞瞬态的系数超调不应触发（实测脏场景 t=2 s 误触发）。
        if (coef_dev > te_coef_tol_) {
            if (coef_hi_cnt_ < 1000000) coef_hi_cnt_++;
        } else {
            coef_hi_cnt_ = 0;
        }
        double extra_target = 0.0;
        if (coef_hi_cnt_ >= te_coef_n_) {
            extra_target = std::min(te_res_extra_max_, te_coef_gain_ * (coef_dev - te_coef_tol_));
        }
        if (extra_target > tube_extra_ + 0.01) {
            tube_extra_ = extra_target;
            sfc_cache_->setShrink(r_tube_ + tube_extra_);
            sfc_cache_->invalidate(sfc_cache::R_CTRL_ABNORMAL);  // 立即生效
            event_bits_ |= EV_RES_HIGH;
        } else if (tube_extra_ > 0.0 && coef_dev < te_coef_tol_ * 0.7) {
            tube_extra_ = 0.0;
            sfc_cache_->setShrink(r_tube_);
        }
    }
    void AttitudeCtrlPub(const Eigen::Quaterniond &q, const double thrust, const ros::Time &stamp) {
        mavros_msgs::AttitudeTarget msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = std::string("FCU");
        msg.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ROLL_RATE |
                        mavros_msgs::AttitudeTarget::IGNORE_PITCH_RATE |
                        mavros_msgs::AttitudeTarget::IGNORE_YAW_RATE;
        msg.orientation.x = q.x();
        msg.orientation.y = q.y();
        msg.orientation.z = q.z();
        msg.orientation.w = q.w();
        msg.thrust = thrust;
        if (msg.thrust < 0.1) msg.thrust = 0.1;
        if (msg.thrust > 0.9) msg.thrust = 0.9;
        if (mode_ == Manual) msg.thrust = 0.05;
        if (!simu_flag_ && msg.thrust > thrust_limit_) msg.thrust = thrust_limit_;
        px4ctrl_pub_.publish(msg);
    }
    bool BodyrateCtrlPub(const Eigen::Vector3d &rate, const double thrust, const ros::Time &stamp) {
#ifdef OUR_IPC_TASK_RECOVERY_TEST
        if(task_test_publish_delay_>0) {
            const double delay=task_test_publish_delay_; task_test_publish_delay_=0;
            std::this_thread::sleep_for(std::chrono::duration<double>(delay));
        }
#endif
        std::unique_lock<std::recursive_mutex> safety_lock(task_safety_mutex_, std::defer_lock);
        if (task_safety_enabled_) {
            safety_lock.lock();
            if (!rate.allFinite() || !std::isfinite(thrust)) TaskFault("non-finite CTBR output");
            if (!TaskMayPublish()) return false;
            if(task_recovery_enabled_ && TaskSteadyNow()>task_output_deadline_) {
                TaskFault("MPC plan expired before CTBR publication"); return false;
            }
        }
        if(!rate.allFinite() || !std::isfinite(thrust)) {
            ROS_ERROR_THROTTLE(1.,"[CTBR] invalid rate/thrust withheld");
            return false;
        }
        mavros_msgs::AttitudeTarget msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = std::string("FCU");
        msg.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE;
        msg.body_rate.x = rate.x();
        msg.body_rate.y = rate.y();
        msg.body_rate.z = rate.z();
        msg.thrust = thrust;
        if (msg.thrust < 0.08) msg.thrust = 0.08;
        if (msg.thrust > 0.9) msg.thrust = 0.9;
        if (mode_ == Manual) msg.thrust = 0.05;
        if (!simu_flag_ && msg.thrust > thrust_limit_) msg.thrust = thrust_limit_;
        px4ctrl_pub_.publish(msg);
        if (task_safety_enabled_) task_safety_.output(TaskSteadyNow());
        pub_stamp_=stamp;
        return true;
    }

    void OdomCallback(const nav_msgs::OdometryConstPtr& msg);
    void GoalCallback(const geometry_msgs::PoseStampedConstPtr& msg);
    void IMUCallback(const sensor_msgs::ImuConstPtr& msg);
    void LocalPcCallback(const sensor_msgs::PointCloud2ConstPtr& msg);
    void RCInCallback(const mavros_msgs::RCInConstPtr& msg);
    void BridgeStateCallback(const std_msgs::StringConstPtr& msg);   // 补丁 3.18
    void BodyrateFeedbackCallback(const mavros_msgs::AttitudeTargetConstPtr& msg);
    void TaskHoverFeedbackCallback(const mavros_msgs::AttitudeTargetConstPtr& msg);
    void TaskEquilibriumCallback(const mavros_msgs::AttitudeTargetConstPtr& msg);
    bool TaskPrehoverInputsFresh(double now);
    void TaskPreflightDiagnostics();
    void BridgeStatusCallback(const std_msgs::StringConstPtr& msg);
    void TaskWatchdogCallback(const ros::WallTimerEvent&);
    static double TaskSteadyNow() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    void TaskFault(const std::string& reason, bool request_land = true);
    bool TaskMayPublish();
    void SetPlanningCorridor(Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, int step, bool already_shrunk=false);
    bool TaskRecoveryCommand(Eigen::Vector3d& p,Eigen::Vector3d& v,Eigen::Vector3d& a,Eigen::Vector3d& j);
    void TaskRecoveryReport(const std::string& state,const std::string& reason,double age=0);

    void TimerCallback(const ros::TimerEvent &);

    void PathReplan(bool extend);
    void GeneratePolyOnPath();
    void GenerateAPolytope(Eigen::Vector3d p1, Eigen::Vector3d p2, Eigen::Matrix<double, Eigen::Dynamic, 4>& planes, uint8_t index);

    ros::Timer      timer_;
    ros::Subscriber odom_sub_, goal_sub_, imu_sub_, local_pc_sub_, rc_sub_, bridge_state_sub_;
    ros::Subscriber bodyrate_feedback_sub_;
    ros::Publisher  gird_map_pub_, astar_pub_, cmd_pub_, sfc_pub_, mpc_path_pub_, px4ctrl_pub_, goal_pub_;
    ros::Time       odom_time_, last_mpc_time_;
    std::mutex  odom_mutex_, goal_mutex_, cloud_mutex_, timer_mutex_, imu_mutex_, 
                local_pc_mutex_, rc_mutex_, bridge_state_mutex_;

    UAVMode_e mode_;

    bool simu_flag_, perfect_simu_flag_, pc_ctrl_flag_, hover_esti_flag_, yaw_ctrl_flag_;
    bool cmd_publish_predicted_{false};   // 实飞：发布 p_optimal（bridge 必需）；仿真默认 false
    bool has_map_flag_{false}, has_odom_flag_{false}, replan_flag_{false}, new_goal_flag_{false};
    bool planar_navigation_{false};
    bool imu_specific_force_body_{false};
    double resolution_;
    double ctrl_delay_;
    double thrust_limit_, hover_perc_;
    double sfc_dis_, path_dis_, expand_dyn_, expand_fix_;
    double sfc_box_xy_, sfc_box_z_min_, sfc_box_z_max_;
    int mpc_fail_hold_ticks_{0}, mpc_fail_count_{0};    // 补丁九：无解 ≥N 拍转 HOLD；0=关（仿真）
    // 进入 HOLD 直通后不再每拍求解（每 10 拍试一次），避免无解日志刷屏拖住 100 Hz 线程
    int mpc_hold_skip_{0};
    double goal_reach_speed_{0.0};           // 到点判定速度门限 m/s；0=关（2026-09-28 修复；实飞 0.3）
    double goal_reach_dis_{0.0};              // 补丁十：到点判定半径；0=关（仿真；实飞另配 goal_reach_speed 速度门限）
    double anchor_z_min_{0.25};               // HOLD/冻结锚点最低高度（补丁 3.18）
    // bridge 状态 → 冻结请求（回调线程写，100 Hz 线程消费）
    bool   bridge_stop_req_{false};
    bool   bridge_stopped_{false};
    std::string bridge_state_last_;
    bool   odom_glitch_enable_{false};        // 跳变闸门开关（实飞开、仿真关）
    double odom_glitch_speed_max_{1.0}, odom_glitch_jump_min_{0.02};
    bool   odom_glitch_{false};              // odom 跳变 → 100Hz 线程消费，转就地保持
    Eigen::Vector3d hold_anchor_{0, 0, 0};   // MPC 无解转 HOLD 时的固定锚点（见 TimerCallback）
    Eigen::Vector3d last_odom_p_{0, 0, 0};   // odom 跳变监测（诊断）
    ros::Time last_odom_wall_;
    bool odom_p_valid_{false};
    int ref_dis_;
    int mpc_ctrl_index_;
    std::vector<Eigen::Vector3d> remain_nodes_;

    std::ofstream write_time_;
    std::vector<double> log_times_;

    // ---- 实验日志状态 ----
    std::string log_dir_, run_tag_, log_path_;
    double rate_limit_{3.0}, track_err_limit_{0.25};
    // Optional cf-control-style geometric bodyrate outer loop.
    bool bodyrate_reference_{false};
    double bodyrate_ctrl_delay_{0.0};
    double bodyrate_mass_kg_{0.0453};
    double bodyrate_hover_u_{0.59914};
    our_ipc::BodyrateThrustModel bodyrate_thrust_model_;
    our_ipc::Mode2Controller mode2_controller_;
    our_ipc::Mode2Output mode2_output_;
    our_ipc::Mode2State mode2_state_log_;
    bool mode2_reset_{true}, mode2_land_requested_{false};
    ros::Publisher bodyrate_safety_pub_;
    bool task_safety_enabled_{false};
    our_ipc::TaskCtbrSafety task_safety_;
    std::recursive_mutex task_safety_mutex_;
    ros::Subscriber bridge_status_sub_;
    ros::Publisher task_status_pub_;
    ros::CallbackQueue task_watchdog_queue_;
    std::unique_ptr<ros::AsyncSpinner> task_watchdog_spinner_;
    ros::WallTimer task_watchdog_;
    double task_last_report_{0};
    std::vector<Eigen::Matrix<double, Eigen::Dynamic, 4>> task_corridors_;
    bool task_recovery_enabled_{false}, task_holding_{false};
    bool task_state_enabled_{false},task_learn_scale_{false},task_fixed_heading_{false},task_forwarded_model_{false};
    double task_velocity_window_{.04},task_stable_window_{.18},task_scale_tau_{.15};
    double task_fault_sustain_s_{.30};
    our_ipc::TaskVelocityAcceleration task_velocity_acc_;
    // 2026-11-12：证据质量类判据的持久化门限（分类表见
    // fault persistence policy）。0.30 s = 30 个 100 Hz 控制周期。
    // 实测依据：`task_acc_fit_valid` 最长连续无效 6–7 拍、动捕单帧跳变 1–2 拍，
    // 都在这个窗口内；而真正发散的证据会一直成立，不会被错过。
    our_ipc::FaultSustain estimate_fault_{.30};   // 加速度估计暂不可用
    our_ipc::FaultSustain bounds_fault_{.30};     // 实测 v/a 超出恢复门限
    our_ipc::FaultSustain odom_fault_{.30};       // 单帧动捕数据不可用
    our_ipc::FaultSustain cloud_fault_{.30};      // 单帧点云不可用
    our_ipc::FaultSustain sfc_fault_{.30};        // EMVP 单帧失败（已有 sfc_box 兜底）
    long task_scale_updates_{0};
    double task_scale_input_{0},task_fixed_yaw_{0},task_last_scale_stamp_{0};
    our_ipc::MpcPlan task_plan_,task_published_plan_;
    double task_reuse_age_{.20}, task_hold_timeout_{5}, task_settle_time_{.5}, task_hold_radius_{.35};
    double task_reuse_margin_{0}, task_hold_started_{0}, task_settle_started_{0}, task_recovery_report_at_{0};
    Eigen::Vector3d task_hold_anchor_{Eigen::Vector3d::Zero()}, task_mission_goal_{Eigen::Vector3d::Zero()};
    std::string task_recovery_state_{"NORMAL"};
    long task_reuse_total_{0}, task_hold_total_{0};
    int task_max_hold_entries_{0},task_goal_hold_entries_{0};
    double task_plan_age_log_{0};
    double task_output_deadline_{0};
    our_ipc::Corridor task_fence_;
#ifdef OUR_IPC_TASK_RECOVERY_TEST
    void TestRecoveryCallback(const std_msgs::StringConstPtr& msg) {
        std::lock_guard<std::mutex> lock(timer_mutex_);
        if(!task_test_enabled_ || (!simu_flag_ && !task_offline_harness_)) return;
        if(msg->data.find("delay:")==0) task_test_publish_delay_=std::stod(msg->data.substr(6));
        else task_test_failure_=msg->data;
    }
    bool task_test_enabled_{false};
    ros::Subscriber task_test_sub_;
    std::string task_test_failure_;
    double task_test_publish_delay_{0};
#endif

    our_ipc::BodyrateThrustHistory bodyrate_thrust_history_;
    our_ipc::BodyrateThrustHistory task_hover_history_;
    our_ipc::BodyrateThrustHistory task_equilibrium_history_;
    ros::Subscriber task_equilibrium_sub_;
    bool task_split_equilibrium_{false};
    long task_equilibrium_received_{0},task_equilibrium_accepted_{0};
    double task_equilibrium_stamp_{0},task_equilibrium_u_{0};
    ros::Subscriber task_hover_sub_;
    bool task_hover_feedback_enabled_{false},task_bodyrate_seen_{false};
    bool task_preflight_preview_{false};
    bool task_hover_equilibrium_init_{false};
    int task_hover_init_updates_{0};
    bool task_preflight_diagnostics_{false};
    ros::Publisher task_preflight_status_pub_;
    double task_preflight_report_at_{0};
    our_ipc::ThrustHistoryCheck task_hover_history_check_;
    std::string task_init_reason_{"waiting_for_odometry"},task_feedback_reason_{"no_feedback"};
    std::map<std::string,long> task_init_reason_counts_;
    long task_feedback_received_{0},task_feedback_accepted_{0},task_feedback_rejected_{0},task_preview_count_{0};
    double task_feedback_last_stamp_{0},task_init_axis_z_{0},task_init_speed_{0},task_init_elapsed_{0};
    double task_bodyrate_started_stamp_{0};
    std::mutex bodyrate_model_mutex_;
    double bodyrate_model_max_age_{0.15};
    our_ipc::BodyrateAccelerationEstimate acc_model_estimate_, acc_model_log_;
    bool mpc_ref_valid_{false};
    double mpc_ref_delay_{0.0};
    ros::Time mpc_ref_stamp_, mpc_state_stamp_;
    double bodyrate_integral_limit_{0.20};
    double bodyrate_kR_{3.5};
    Eigen::Vector3d bodyrate_kp_{0.10, 0.10, 0.45};
    Eigen::Vector3d bodyrate_kv_{0.12, 0.12, 0.35};
    Eigen::Vector3d bodyrate_ki_{0.00, 0.00, 0.20};
    bool   mpc_ok_{true};
    int    sfc_calls_cycle_{0}, event_bits_{0};
    long   sfc_total_{0}, replan_total_{0}, mpc_bad_total_{0}, sat_total_{0};
    double min_obs_dist_{-1.0};
    double thrust_log_{0.0}, rate_max_log_{0.0}, dist_goal_{0.0}, log_extra_ms_{0.0};
    // 日志列 ex/ey/ez。2026-11-13 起口径为「实测位置 − 参考路径最近点」
    // （与 bodyrate 分支的 state.p − r.p 同义：实测 − 参考）。悬停/无路径时为 NaN。
    // 注意与 same_time_ex/ey/ez 的区别：后者是已发布计划在观测时刻的因果残差
    // （observed − predicted），由 consistency/align_previous_plan 控制，两列不互相替代。
    Eigen::Vector3d e_track_{Eigen::Vector3d::Zero()};
    // Isolated simulation revision. Legacy columns retain their historical meaning.
    bool task_offline_harness_{false};
    bool revision_align_{false}, revision_budget_{false}, revision_tube_enabled_{false};
    bool m3_enabled_{false},m3_latched_{false},m3_published_{false};
    double m3_epsilon_{.01},m3_test_extra_{-1},m3_test_after_{2};
    double m3_base_{0},m3_extra_{0},m3_raw_margin_{0},m3_effective_margin_{0};
    double m3_radius_error_{0},m3_qp_min_{0};
    int m3_gate_{0},m3_repair_{0};
    ros::Publisher m3_fault_pub_;
    std::ofstream m3_constraints_;
    std::vector<our_ipc::Corridor> m3_raw_;
    bool M3Assemble();
    bool M3CheckSolvedPlan();
    void M3Fault(const std::string& reason);
    double revision_other_budget_{0}, revision_delay_budget_{0};
    double revision_cache_radius_{std::numeric_limits<double>::quiet_NaN()};
    double revision_window_margin_{std::numeric_limits<double>::quiet_NaN()};
    bool revision_window_covered_{false}, revision_cache_invalidated_{false};
    our_ipc::ConsistentTubeBudget revision_current_budget_;
    std::vector<our_ipc::Corridor> revision_corridors_;
    our_ipc::PublishedPlanHistory revision_history_;
    our_ipc::PriorPlanResidual revision_residual_;
    long revision_plan_id_{0};

    // ---- 实验日志（阶段 0 增补）----
    // nav：本周期是否处于导航段（Command 且有 follow_path_）
    // sfc_reuse_steps：本周期复用覆盖的预测步数（阶段 1 起有效，当前恒 0）
    // invalid_reason：走廊缓存失效原因枚举（阶段 1 起有效，0=无）
    // cache_check：缓存有效性检查耗时 ms（阶段 1 起有效）
    // r_tube：本周期生效的安全管半径 m（阶段 4 起有效）
    // cycle_total：TimerCallback 全程耗时 ms
    // sfc_gen：GenerateAPolytope 内部累计耗时 ms（含所有调用与可视化）
    bool   nav_flag_{false};
    int    sfc_reuse_steps_{0}, invalid_reason_{0};
    double cache_check_ms_{0.0}, r_tube_{0.0}, cycle_total_ms_{0.0}, sfc_gen_ms_{0.0};
    Eigen::Vector3d ref_p_{Eigen::Vector3d::Zero()};

    // ---- 地图侵入检测 ----
    bool   map_check_{false};        // 开关（/our_ipc_node/sfc_cache/map_check）
    double map_inflate_{0.15};       // 侵入深度阈值 [m]（点深入走廊超过该值才算侵入）
    int    map_check_stride_{4};     // 点云采样步长（控制检查开销）
    bool   map_intruded_{false};     // 最近一帧点云的侵入判定（回调写、控制周期读）

    // ---- TrackingController（姿态反馈 + 执行保护）----
    our_ipc::TrackingController tracking_ctrl_;
    double tc_axis_sin_min_{0.1};    // 保护②横轴奇异阈值：|zB×xC| 低于此值用替代轴
    double tc_acc_min_{0.5};         // 保护①加速度范数下界：低于此值沿用上周期指令

    // ---- r_tube 在线监控状态 ----
    bool   tube_monitor_en_{false};   // 监控决策开关（-1 未设置时回退 tube_enabled && r_track>0；2026-10-08 起可独立配置）
    double tube_r_track_{0.0};        // [m] 超界阈值基数（= 标定 r_track）
    double tube_r_track_kv_{0.0};     // [s] 阈值速度增益：thr = r_track + kv·|v|
    int    tube_monitor_n_{5};        // 连续超界 N 周期 → R_CTRL_ABNORMAL
    int    tube_monitor_ok_n_{15};    // 异常后连续回界 N 周期 → 解除
    int    tube_over_cnt_{0};         // 当前连续超界计数
    int    tube_ok_cnt_{0};           // 异常后连续回界计数
    bool   ctrl_abnormal_{false};     // 执行侧异常：禁复用（滞回状态）
    int    mpc_bad_streak_{0};        // MPC 连续失败计数（≥10 切安全悬停）
    bool sim_failure_brake_{false}, sim_braking_{false};
    bool sfc_shrunk_membership_{false};
    Eigen::Vector3d sim_brake_acc_{Eigen::Vector3d::Zero()};
    double sim_brake_z_{1.0};
    double sim_rejoin_gain_{0.0};
    ros::Time sim_brake_at_, sim_brake_replan_at_;

    // ---- 2026-10-08：时间对齐与诊断字段（指南 §7；“时间戳批次”）----
    std::chrono::steady_clock::time_point start_mono_{};   // 运行起点（onInit 记）
    long   cycle_id_{0};                                   // 逐周期序号（写日志后自增）
    ros::Time cloud_time_;                                 // 最近点云 header stamp
    ros::Time cache_stamp_;                                // 当前走廊缓存生成时刻（重建时刷新）
    ros::Time pub_stamp_;                                  // 最近一次体速率/推力发布时刻
    double thr_now_{0.0};                                  // 本周期监视阈值（r_track=0 → 0）
    Eigen::Vector3d p_opt_log_{Eigen::Vector3d::Zero()};   // 最近 MPC 可行参考（ctrl_delay 外推点）

    // ---- 推力模型在线估计参数（阶段3.5：参数化，默认=原硬编码）----
    double te_p0_{100.0};        // 初始协方差 P
    double te_r_{0.3};           // 观测噪声 R
    double te_min_delay_{0.035}; // [s] 样本最小年龄（避开链路延迟）
    double te_max_age_{1.0};     // [s] 样本最大年龄（超龄丢弃）
    double te_hover_min_{0.1};   // 悬停占比夹紧下限
    double te_hover_max_{0.8};   // 悬停占比夹紧上限

    // ---- 三级闭环状态（推力残差 → 在线保守化）----
    std::deque<double> te_res_;          // 推力模型残差滑动窗（m/s²）
    int    te_res_win_{200};             // 窗长（样本数；100 Hz 下 2 s）
    double te_res_base_{1.0};            // 正常工况残差参考值（正常工况 |res| p95）
    double te_res_ratio_{1.5};           // 触发倍数（p95 > base×ratio → 保守化）
    double te_res_gain_{0.2};            // [m/(m/s²)] 超出量 → 收缩扩充增益
    double te_res_extra_max_{0.3};       // [m] 收缩扩充上限
    bool   tube_conservative_en_{false}; // 保守化开关（默认关=行为不变）
    double tube_extra_{0.0};             // 当前收缩扩充量（生效半径 = r_tube_ + tube_extra_）
    double te_res_p95_log_{0.0};         // 日志：|res| 的 p95
    double te_res_mean_{0.0};            // |res| 均值（内部）
    double te_coef0_{9.81 / 0.7};        // 系数基准（=9.81/hover_perc_，构造时设）
    double te_coef_tol_{0.05};           // 系数偏移容差（超过则保守化）
    double te_coef_gain_{2.0};           // [m / 单位比例偏差] 扩充增益
    int    te_coef_n_{100};              // 连续超容差周期数（持续异常判定）
    int    coef_hi_cnt_{0};              // 当前连续超容差计数

    Eigen::Vector3d goal_p_, map_upp_;
    Eigen::Vector3d odom_p_, odom_v_, odom_a_, imu_a_;
    Eigen::Quaterniond odom_q_, u_q_;
    // S5：动捕 marker→body 安装对齐修正（右乘）；默认单位四元数 = 不修正
    Eigen::Quaterniond mocap_body_align_q_{1.0, 0.0, 0.0, 0.0};
    Eigen::Vector3d rate_;
    double yaw_{0}, yaw_r_{0}, yaw_dot_r_{0}, yaw_gain_;

    uint32_t trajectory_id_{0};
    double yaw_rate_max_{0.0};                 // 补丁 3.2：yaw 指令限速（0=关）；实飞 0.8
    double last_yaw_cmd_{0.0};
    double dt_{0.01};
    bool command_entry_reset_{false}; // RC 线程置位，100Hz 定时器消费：进入 Command 时丢弃旧路径/旧走廊
    int task_command_entry_hold_cycles_{0}; // Keep high-level hover for 100 ms after RC Command transition.
    bool goal_dedup_reset_{false};    // RC 线程置位，GoalCallback 消费：进入 Command 时复位目标去重状态，
                                      // 否则重新接管后点“与上一段相同坐标”的目标会被静默忽略
    // 补丁 3.12：发布位置限速（避免 setpoint 突跳触发 bridge 的 maximum_command_jump）
    double cmd_pos_rate_max_{0.0};    // m/s，0 表示不限速（实飞 0.6）
    Eigen::Vector3d last_cmd_pos_{0, 0, 0};
    bool cmd_pos_valid_{false};
    bool cmd_pos_reset_{false};       // RC 线程置位，CmdPublish 消费：重新接管时重新起步

    // ★ velocity/acceleration 连续性限速（full_state 下这两个字段会被直接执行）
    double cmd_vel_rate_max_{0.0};    // m/s²，限 |Δv|/dt；0=关（实飞 1.4）
    double cmd_acc_rate_max_{0.0};    // m/s³，限 |Δa|/dt；0=关（实飞 5.0）
    Eigen::Vector3d last_cmd_vel_{0, 0, 0};
    Eigen::Vector3d last_cmd_acc_{0, 0, 0};
    bool cmd_vel_valid_{false};

    // ★ position 模式「刹不住车」→ 前瞻封顶（详见 CmdPublish）
    double cmd_lead_brake_{0.0};      // 负前瞻封底：setpoint 最多落到飞机后方 cmd_lead_brake_·|v| 处；0=关（实飞 0.5）
    double brake_v_enter_{0.25};      // m/s，|v| 超过该值才干预（悬停不动，保护防下沉偏置）
    double brake_goal_behind_min_{0.15};  // m，目标“真在后方”多少米才算需要刹车（防瞬态误触发）
    double brake_a_dec_{0.8};         // m/s²，估算刹车能力的减速度（略大于 MPC 的 a_max 0.7）
    bool   cmd_lead_brake_full_state_{true};  // full_state 下也启用前瞻封顶（2026-09-28 撞边事故修复；默认开）
    bool   full_state_brake_{false};          // bridge 当前是否 full_state（真刹车段清 v/a 沿程分量）
    bool   brake_enabled_{true};      // full_state 由 cmd_lead_brake_full_state_ 控制（2026-09-28 修复）

    int astar_index_{0};
    std::vector<Eigen::Vector3d> astar_path_;
    std::vector<Eigen::Vector3d> waypoints_;
    std::vector<Eigen::Vector3d> follow_path_;
    std::vector<Eigen::Vector3d> replan_path_;
    std::vector<Eigen::Vector3d> local_pc_;
    std::vector<Eigen::Vector3d> local_pc_buffer_[10];
    std::vector<Eigen::Vector3d> mpc_goals_;

    double thr2acc_;
    double thrust_;
    double P_{100.0};
    Eigen::Vector3d Gravity_;
    std::queue<std::pair<ros::Time, double>> timed_thrust_;

    std::deque<pcl::PointCloud<pcl::PointXYZ>> vec_cloud_;
    pcl::PointCloud<pcl::PointXYZ> static_map_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr static_cloud_;

    std::shared_ptr<LoaclAstarClass> local_astar_;
    std::shared_ptr<MPCPlannerClass> mpc_;

    // ---- SFC 缓存----
    std::shared_ptr<sfc_cache::SFCCache> sfc_cache_;
    bool sfc_cache_enabled_{false};
    double sfc_cache_force_period_{0.0};   // B5：固定周期强制刷新 [s]（0=关）
    int  path_version_{0};   // PathReplan 每次调用后 +1，用于缓存失效判定
};

#endif
