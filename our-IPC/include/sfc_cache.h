#ifndef SFC_CACHE_H
#define SFC_CACHE_H

#include <Eigen/Eigen>

#include <cmath>
#include <vector>

// ---------------------------------------------------------------
// SFC 缓存与事件触发复用
//
// 设计要点：
//  - 缓存"最近一次重建生成并实际用于 SetFSC 的走廊"（初始 + 长走廊）
//  - 复用的必要条件（全部满足）：
//      1) 路径版本未变化（PathReplan 会 ++version）
//      2) 缓存年龄 <= ttl
//      3) 当前位置被某条（收缩后）走廊覆盖
//      4) 每个预测步参考点被某条（收缩后）走廊覆盖
//  - 复用时不重新生成多面体；由调用方对每个预测步调用 SetFSC
//  - 阶段 4 起通过 shrink 参数接入 r_tube（当前为 0，不执行几何收缩）
// ---------------------------------------------------------------

namespace sfc_cache {

// 失效原因（写入日志 invalid_reason 列，与手册 2.3 节枚举一致）
enum InvalidReason {
    R_NONE = 0,
    R_PATH_VER = 1,       // 路径版本变化（重规划）
    R_MAP_INTRUSION = 2,  // 地图侵入
    R_COVERAGE = 3,       // 预测步覆盖不足
    R_OUT_OF_SFC = 4,     // 当前位置不在缓存走廊内
    R_TTL = 5,            // 缓存超时
    R_CTRL_ABNORMAL = 6,  // 控制异常
    R_INIT = 7,           // 无可用缓存（首次进入/被清空）
    R_PERIODIC = 8        // B5：固定周期强制刷新（2026-10-08）
};

using PlaneMatrix = Eigen::Matrix<double, Eigen::Dynamic, 4>;

// 几何收缩——把半空间平面沿法向内推 r 米：
//     D' = D + ||[A,B,C]|| * r
// 公式含法向范数，未归一化平面（EMVP 原始输出）同样正确；
// 收缩后 A·p + D' <= 0 表示“离原边界至少让出 r”。
inline PlaneMatrix shrinkPlanes(const PlaneMatrix& in, double r) {
    PlaneMatrix out = in;
    if (r <= 0.0) return out;
    for (int i = 0; i < out.rows(); i++) {
        const double n = std::sqrt(in(i, 0) * in(i, 0) + in(i, 1) * in(i, 1) + in(i, 2) * in(i, 2));
        out(i, 3) += n * r;
    }
    return out;
}

struct CachedCorridor {
    PlaneMatrix raw_planes; // independent source geometry for radius auditing
    PlaneMatrix planes;         // 收缩后的平面：A x + B y + C z + D <= 0 表示内部
    PlaneMatrix planes_normed;  // 行归一化副本（侵入检测用，免去每点重复除模长）
    double stamp = 0.0;         // 构建时刻（ros::Time 秒）
};

class SFCCache {
public:
    SFCCache() = default;

    void setParams(bool enabled, double ttl, double shrink, double margin) {
        enabled_ = enabled;
        ttl_ = ttl;
        shrink_ = shrink;
        margin_ = margin;
    }

    // 运行期更新收缩半径（三级在线保守化预留）
    void setShrink(double s) { shrink_ = s; }

    // B5（2026-10-08）：固定周期强制刷新——距上次构建 ≥ force_period 时失效重建
    void setForcePeriod(double p) { force_period_ = p; }

    // 重建分支完成后调用：更新缓存
    // planes_list 为本周期实际生成并用于约束的走廊（原始平面，内部做收缩）
    void update(const std::vector<PlaneMatrix>& planes_list, int path_version, double stamp);

    // 主动失效（清空缓存并记录原因）
    void invalidate(InvalidReason r);

    // 尝试复用。成功返回 true 并填充 step_cover[i] = 走廊索引；
    // 失败返回 false，reason 给出原因。
    bool tryAssign(const Eigen::Vector3d& odom,
                   const std::vector<Eigen::Vector3d>& refs,
                   int cur_path_version,
                   std::vector<int>& step_cover,
                   InvalidReason& reason,
                   double now);

    // 地图侵入检测——点 p 是否“深入”缓存走廊内部超过 inflate。
    // 判据：存在走廊 c，使对 c 的全部（归一化）平面满足 a·p + d < -inflate。
    // 注：不能用“点在膨胀走廊内”作判据——走廊边界天然切贴地面/墙等
    // 结构（切点距离≈0），会持续误报；只有真正潜入走廊深度的新点
    //（如障碍扫入路径区域）才构成侵入。
    bool pointInInflated(const Eigen::Vector3d& p, double inflate) const;

    double shrink() const { return shrink_; }
    bool valid() const { return valid_; }
    InvalidReason lastReason() const { return last_reason_; }
    int corridorCount() const { return static_cast<int>(corridors_.size()); }
    const PlaneMatrix& rawCorridorPlanes(int idx) const { return corridors_[idx].raw_planes; }
    const PlaneMatrix& corridorPlanes(int idx) const { return corridors_[idx].planes; }

private:
    static double planesMargin(const PlaneMatrix& planes, const Eigen::Vector3d& p);
    // 返回覆盖该点且 margin 最大的走廊索引（要求 margin > margin_）；无则 -1
    int findBestCover(const Eigen::Vector3d& p) const;

    std::vector<CachedCorridor> corridors_;
    bool   enabled_ = false;
    double ttl_ = 0.5;       // [s] 缓存最大寿命（<=0 表示不启用 TTL）
    double force_period_ = 0.0;  // [s] B5 固定周期强制刷新（<=0 关闭，默认=行为不变）
    double last_forced_stamp_ = -1.0;  // B5：上次周期刷新时间戳（独立计时，事件重建不重置相位）
    double shrink_ = 0.0;    // [m] 安全管半径
    double margin_ = 0.0;    // [m] 复用所需的最小安全裕度（离走廊边界）
    int    path_version_ = -1;
    double build_stamp_ = 0.0;
    bool   valid_ = false;
    InvalidReason last_reason_ = R_NONE;
};

}  // namespace sfc_cache

#endif  // SFC_CACHE_H
