#ifndef TRACKING_CONTROLLER_H
#define TRACKING_CONTROLLER_H

#include <Eigen/Eigen>
#include <cmath>

// ---------------------------------------------------------------
// TrackingController —— 姿态反馈 + 执行保护
//
// 数据流：MPC -> 微分平坦（planner）-> [本类] -> AttitudeTarget -> rate 内环桥
//
// 姿态反馈（feedback_enabled）：
//   e_R       = 0.5 * vee(Rd^T R - R^T Rd)        （当前机体系姿态误差，Lee 惯用式）
//   omega_cmd = R^T Rd * omega_ff - K_R * e_R
//   说明：omega_ff（our-IPC 的 rate_）由 jerk 投影在【期望机体系】下得到；
//   R^T Rd 把它转到当前机体系后再叠加反馈项。
//   反馈关闭时输出 omega_ff 原值（直接透传角速度前馈）。
//
// 执行保护（protection_enabled）：
//   ③ 角速度发布限幅：|wx,wy| <= rate_limit_xy、|wz| <= rate_limit_z
//   ④ 推力统一限幅：[thrust_min, thrust_max]（发布/timed_thrust_ 用同一值）
//   （① 加速度范数下界 ② 横轴奇异保护在 planner 侧实现——
//     ① 必须发生在 acc.normalized() 之前、② 在 ConvertCommand 内部）
//
// 两个开关全关时 compute() 直接透传输入（可审计的 bit 级兼容路径）。
// ---------------------------------------------------------------

namespace our_ipc {

struct TrackingParams {
    bool   feedback_enabled   = false;
    bool   protection_enabled = false;
    double kR                 = 2.0;    // 姿态反馈增益 (1/s)，三轴共用
    double kYaw               = 10.0;   // yaw 通道反馈增益 (1/s)（修复 e_R_yaw≡0 缺口）
    double yaw_ref            = 0.0;    // yaw 期望（rad，世界系；默认 0 = 对齐 x 轴）
    double rate_limit_xy      = 3.0;    // roll/pitch 发布限幅 (rad/s)
    double rate_limit_z       = 1.5;    // yaw 发布限幅 (rad/s)
    double thrust_min         = 0.08;   // 归一化推力下限（与 BodyrateCtrlPub 原 clamp 一致）
    double thrust_max         = 0.9;    // 归一化推力上限
};

struct TrackingOutput {
    Eigen::Vector3d omega_cmd  = Eigen::Vector3d::Zero();
    double thrust_cmd          = 0.0;
    bool   rate_clamped        = false;  // 角速度限幅触发（本周期）
    bool   thrust_clamped      = false;  // 推力限幅触发（本周期）
};

class TrackingController {
public:
    void setParams(const TrackingParams &p) { params_ = p; }
    const TrackingParams &params() const { return params_; }

    // 姿态误差（当前机体系），静态以便单元测试复用
    static Eigen::Vector3d attitudeError(const Eigen::Matrix3d &Rd,
                                         const Eigen::Matrix3d &R) {
        const Eigen::Matrix3d E = Rd.transpose() * R - R.transpose() * Rd;
        return 0.5 * Eigen::Vector3d(E(2, 1), E(0, 2), E(1, 0));
    }

    // 主计算（每控制周期一次；无状态，可重复调用）
    TrackingOutput compute(const Eigen::Quaterniond &Rd,
                           const Eigen::Vector3d  &omega_ff,
                           const Eigen::Quaterniond &R,
                           double thrust_in) const {
        TrackingOutput out;
        out.omega_cmd  = omega_ff;      // 透传基准（两开关关闭时输出 = 输入）
        out.thrust_cmd = thrust_in;

        if (!params_.feedback_enabled && !params_.protection_enabled) {
            return out;
        }

        if (params_.feedback_enabled) {
            const Eigen::Matrix3d Rd_m = Rd.toRotationMatrix();
            const Eigen::Matrix3d R_m  = R.toRotationMatrix();
            Eigen::Vector3d eR = attitudeError(Rd_m, R_m);
            // 2026-11-02：ConvertCommand 的水平参考轴改用期望 yaw 后，e_R 的 z
            // 分量不再恒 ≈ 0（原来 xC 跟实测 yaw，使 yaw 误差被抵消掉）。
            // 为保持「单一 yaw 回路」语义——yaw 只由 kYaw / yaw_gain 负责，
            // 避免此处再叠加一份 kR 级(3.5/s)的 heading 反馈——kR 仅作用于
            // roll/pitch，z 分量交回既有 yaw 回路。
            eR.z() = 0.0;
            const Eigen::Vector3d ff_cur = R_m.transpose() * Rd_m * omega_ff;
            out.omega_cmd = ff_cur - params_.kR * eR;

            // yaw 通道独立反馈（2026-09-24 改进）：实际系统中 ConvertCommand 的
            // 水平参考轴 xC 用【当前 yaw】构造 -> Rd 的 yaw 跟随 R -> e_R 的 yaw
            // 分量恒 ≈ 0（原反馈对 yaw 无效，yaw 回正只有 yaw_gain=0.1 的慢回路）。
            // 此处用独立 P 项补齐：ω_z += kYaw * wrap(yaw_ref − yaw)。
            const double yaw_cur = std::atan2(R_m(1, 0), R_m(0, 0));
            double yaw_err = params_.yaw_ref - yaw_cur;
            while (yaw_err >  M_PI) yaw_err -= 2.0 * M_PI;
            while (yaw_err < -M_PI) yaw_err += 2.0 * M_PI;
            out.omega_cmd.z() += params_.kYaw * yaw_err;
        }

        if (params_.protection_enabled) {
            // ③ 角速度限幅（分 roll/pitch 与 yaw）
            const double xy = params_.rate_limit_xy;
            const double z  = params_.rate_limit_z;
            if (out.omega_cmd.x() >  xy) { out.omega_cmd.x() =  xy; out.rate_clamped = true; }
            if (out.omega_cmd.x() < -xy) { out.omega_cmd.x() = -xy; out.rate_clamped = true; }
            if (out.omega_cmd.y() >  xy) { out.omega_cmd.y() =  xy; out.rate_clamped = true; }
            if (out.omega_cmd.y() < -xy) { out.omega_cmd.y() = -xy; out.rate_clamped = true; }
            if (out.omega_cmd.z() >  z)  { out.omega_cmd.z() =  z;  out.rate_clamped = true; }
            if (out.omega_cmd.z() < -z)  { out.omega_cmd.z() = -z;  out.rate_clamped = true; }

            // ④ 推力统一限幅
            if (out.thrust_cmd < params_.thrust_min) {
                out.thrust_cmd = params_.thrust_min; out.thrust_clamped = true;
            }
            if (out.thrust_cmd > params_.thrust_max) {
                out.thrust_cmd = params_.thrust_max; out.thrust_clamped = true;
            }
        }
        return out;
    }

private:
    TrackingParams params_;
};

}  // namespace our_ipc

#endif  // TRACKING_CONTROLLER_H
