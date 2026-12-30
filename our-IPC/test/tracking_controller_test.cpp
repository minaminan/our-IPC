// ---------------------------------------------------------------
// 阶段 3 符号验证（手册 §5.4 三步验证的数值版）
//
// 测试内容：
//   1) 姿态误差衰减：roll / pitch / yaw 各给 +0.05 rad 初始误差，
//      用反馈律生成的 omega_cmd 以 1 kHz 积分姿态（体系角速度右乘），
//      验证四元数夹角单调衰减（独立度量，不复用 e_R 公式）；
//   2) 增益扫描：kR = 1 / 2 / 5 的收敛时间（标定参考）；
//   3) 透传兼容：两开关关闭时输出与输入【逐位相等】（bit 级回归）；
//   4) 限幅保护：角速度/推力限幅与标志位。
//
// 编译运行（不依赖 ROS）：
//   g++ -O2 -std=c++14 -I include test/tracking_controller_test.cpp -o /tmp/tc_test \
//       && /tmp/tc_test
// ---------------------------------------------------------------
#include "tracking_controller.h"

#include <cstdio>
#include <cmath>

using namespace our_ipc;

static double quat_angle(const Eigen::Quaterniond &a, const Eigen::Quaterniond &b) {
    double d = std::fabs(a.dot(b));
    if (d > 1.0) d = 1.0;
    return 2.0 * std::acos(d);   // [0, pi]
}

int main() {
    int fails = 0;

    // ---------- 测试 1：三轴小角度误差衰减（符号验证）----------
    {
        TrackingParams p;
        p.feedback_enabled   = true;
        p.protection_enabled = true;
        p.kR = 2.0;
        TrackingController tc;
        tc.setParams(p);

        for (int axis = 0; axis < 3; ++axis) {
            const double delta = 0.05;                       // 初始姿态误差 (rad)
            const Eigen::Vector3d ax = Eigen::Vector3d::Unit(axis);
            const Eigen::Quaterniond Rd = Eigen::Quaterniond::Identity();
            Eigen::Quaterniond R = Rd * Eigen::Quaterniond(Eigen::AngleAxisd(delta, ax));

            const double dt    = 1e-3;                       // 1 kHz 积分（与桥仿真相称）
            const int    steps = 4000;                       // 4 s
            const double e0    = quat_angle(Rd, R);
            double prev = e0;
            int monotonic_violation = 0;
            for (int k = 0; k < steps; ++k) {
                TrackingOutput out = tc.compute(Rd, Eigen::Vector3d::Zero(), R, 0.7);
                Eigen::AngleAxisd aa(out.omega_cmd.norm() * dt,
                                     out.omega_cmd.norm() > 1e-12
                                         ? out.omega_cmd.normalized()
                                         : Eigen::Vector3d::UnitZ());
                R = R * Eigen::Quaterniond(aa);             // 体系角速度 -> 右乘
                const double e = quat_angle(Rd, R);
                if (e > prev + 1e-9) monotonic_violation++;
                prev = e;
            }
            const double e1 = quat_angle(Rd, R);
            const char *names[3] = {"roll ", "pitch", "yaw  "};
            printf("[axis %s] %.4f rad -> %.6f rad（单调违例 %d 次，kR=%.1f）",
                   names[axis], e0, e1, monotonic_violation, p.kR);
            if (e1 < 1e-3 && monotonic_violation == 0) {
                printf("  ✅ PASS\n");
            } else {
                printf("  ❌ FAIL（误差未衰减/非单调 -> 符号或增益方向错误）\n");
                fails++;
            }
        }
    }

    // ---------- 测试 1b：yaw 通道（复现机制缺口 -> 验证修复）----------
    // 实际系统中 ConvertCommand 的 xC 用【当前 yaw】构造 -> Rd 的 yaw 跟随 R，
    // e_R 的 yaw 分量恒 ≈ 0。这里模拟同一机制，对比 kYaw=0（旧行为）与 kYaw=10。
    {
        for (double KY : {0.0, 10.0}) {
            TrackingParams p;
            p.feedback_enabled   = true;
            p.protection_enabled = false;
            p.kR   = 10.0;
            p.kYaw = KY;
            p.yaw_ref = 0.0;
            TrackingController tc;
            tc.setParams(p);

            const double delta = 0.05;
            const double dt    = 1e-3;
            const int    steps = 3000;
            Eigen::Quaterniond R(Eigen::AngleAxisd(delta, Eigen::Vector3d::UnitZ()));
            for (int k = 0; k < steps; ++k) {
                // Rd：水平 + 与当前相同的 yaw（模拟 xC 用当前 yaw 的机制）
                const Eigen::Matrix3d Rm = R.toRotationMatrix();
                const double yc = std::atan2(Rm(1, 0), Rm(0, 0));
                const Eigen::Quaterniond Rd(Eigen::AngleAxisd(yc, Eigen::Vector3d::UnitZ()));
                TrackingOutput out = tc.compute(Rd, Eigen::Vector3d::Zero(), R, 0.7);
                Eigen::AngleAxisd aa(out.omega_cmd.norm() * dt,
                                     out.omega_cmd.norm() > 1e-12
                                         ? out.omega_cmd.normalized()
                                         : Eigen::Vector3d::UnitZ());
                R = R * Eigen::Quaterniond(aa);
            }
            const Eigen::Matrix3d Rm = R.toRotationMatrix();
            const double yaw1 = std::atan2(Rm(1, 0), Rm(0, 0));
            const bool ok = (KY == 0.0) ? (std::fabs(yaw1 - delta) < 1e-4)   // 旧行为：不回正
                                        : (std::fabs(yaw1) < 1e-3);          // 修复：3 s 内回正
            printf("[yaw  ] kYaw=%-4.0f %.4f -> %.6f rad  %s\n", KY, delta, yaw1,
                   ok ? "✅ PASS" : "❌ FAIL");
            if (!ok) fails++;
        }
    }

    // ---------- 测试 2：增益扫描（标定参考）----------
    {
        for (double K : {1.0, 2.0, 5.0, 10.0}) {
            TrackingParams pk;
            pk.feedback_enabled = true;
            pk.kR = K;
            TrackingController tck;
            tck.setParams(pk);
            Eigen::Quaterniond Rd = Eigen::Quaterniond::Identity();
            Eigen::Quaterniond R  = Rd * Eigen::Quaterniond(Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitX()));
            const double dt = 1e-3;
            double t_settle = -1.0;
            for (int k = 0; k < 8000; ++k) {
                TrackingOutput out = tck.compute(Rd, Eigen::Vector3d::Zero(), R, 0.7);
                Eigen::AngleAxisd aa(out.omega_cmd.norm() * dt,
                                     out.omega_cmd.norm() > 1e-12
                                         ? out.omega_cmd.normalized()
                                         : Eigen::Vector3d::UnitZ());
                R = R * Eigen::Quaterniond(aa);
                if (quat_angle(Rd, R) < 1e-3) { t_settle = k * dt; break; }
            }
            printf("[gain ] kR=%.1f -> 0.05 rad 衰减到 <1e-3 rad 用时 %.2f s\n", K, t_settle);
        }
    }

    // ---------- 测试 3：透传兼容（bit 级回归）----------
    {
        TrackingParams p0;                                    // 两开关全关
        TrackingController tc0;
        tc0.setParams(p0);
        const Eigen::Quaterniond Rd = Eigen::Quaterniond::Identity();
        const Eigen::Quaterniond R  = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()));
        const Eigen::Vector3d w(0.1, -0.2, 0.3);
        const double thr = 0.55;
        const TrackingOutput out = tc0.compute(Rd, w, R, thr);
        const bool ok = (out.omega_cmd == w) && (out.thrust_cmd == thr) &&
                        !out.rate_clamped && !out.thrust_clamped;
        printf("[transp] 输出与输入逐位相等: %s\n", ok ? "✅ PASS" : "❌ FAIL");
        if (!ok) fails++;
    }

    // ---------- 测试 4：限幅保护 ----------
    {
        TrackingParams p1;
        p1.feedback_enabled   = false;
        p1.protection_enabled = true;
        TrackingController tc1;
        tc1.setParams(p1);
        const Eigen::Quaterniond I = Eigen::Quaterniond::Identity();
        const TrackingOutput out = tc1.compute(I, Eigen::Vector3d(5.0, 0.0, 3.0), I, 1.5);
        const bool ok = (out.omega_cmd.x() == p1.rate_limit_xy) &&
                        (out.omega_cmd.z() == p1.rate_limit_z) &&
                        (out.thrust_cmd == p1.thrust_max) &&
                        out.rate_clamped && out.thrust_clamped;
        printf("[clamp ] wx=%.2f wz=%.2f thrust=%.2f -> %s\n",
               out.omega_cmd.x(), out.omega_cmd.z(), out.thrust_cmd,
               ok ? "✅ PASS" : "❌ FAIL");
        if (!ok) fails++;
    }

    printf("\n%s（failures=%d）\n", fails == 0 ? "全部通过 ✅" : "存在失败 ❌", fails);
    return fails == 0 ? 0 : 1;
}
