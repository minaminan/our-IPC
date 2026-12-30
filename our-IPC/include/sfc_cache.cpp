#include "sfc_cache.h"

#include <cmath>

namespace sfc_cache {

void SFCCache::update(const std::vector<PlaneMatrix>& planes_list, int path_version, double stamp) {
    corridors_.clear();
    for (const auto& pl : planes_list) {
        if (pl.rows() == 0) continue;
        CachedCorridor c;
        c.raw_planes=pl;
        c.planes = shrinkPlanes(pl, shrink_);  // 阶段4：D' = D + ||[A,B,C]|| * r_tube
        c.stamp = stamp;
        // 归一化副本（阶段 2 侵入检测用）
        c.planes_normed = c.planes;
        for (int i = 0; i < c.planes_normed.rows(); i++) {
            const double n = std::sqrt(c.planes_normed(i, 0) * c.planes_normed(i, 0) +
                                       c.planes_normed(i, 1) * c.planes_normed(i, 1) +
                                       c.planes_normed(i, 2) * c.planes_normed(i, 2));
            if (n > 1e-8) c.planes_normed.row(i) /= n;
        }
        corridors_.push_back(std::move(c));
    }
    path_version_ = path_version;
    build_stamp_ = stamp;
    valid_ = !corridors_.empty();
    last_reason_ = R_NONE;
}

void SFCCache::invalidate(InvalidReason r) {
    corridors_.clear();
    valid_ = false;
    last_reason_ = r;
}

double SFCCache::planesMargin(const PlaneMatrix& planes, const Eigen::Vector3d& p) {
    if (planes.rows() == 0) return -1e9;
    double m = 1e9;
    for (int i = 0; i < planes.rows(); i++) {
        const double n = std::sqrt(planes(i, 0) * planes(i, 0) + planes(i, 1) * planes(i, 1) + planes(i, 2) * planes(i, 2));
        if (n < 1e-8) continue;
        const double d = -(p.x() * planes(i, 0) + p.y() * planes(i, 1) + p.z() * planes(i, 2) + planes(i, 3)) / n;
        if (d < m) m = d;
    }
    return m;
}

int SFCCache::findBestCover(const Eigen::Vector3d& p) const {
    int best = -1;
    double best_m = margin_;
    for (int i = 0; i < static_cast<int>(corridors_.size()); i++) {
        const double m = planesMargin(corridors_[i].planes, p);
        if (m > best_m) {
            best_m = m;
            best = i;
        }
    }
    return best;
}

bool SFCCache::pointInInflated(const Eigen::Vector3d& p, double inflate) const {
    for (const auto& c : corridors_) {
        const int rows = c.planes_normed.rows();
        if (rows == 0) continue;
        bool deep_inside = true;
        for (int i = 0; i < rows; i++) {
            // 归一化平面：a·p + d >= -inflate => 点未“深入走廊内部超过 inflate”
            //（包含边界贴点、外部点）=> 本走廊不构成侵入
            if (c.planes_normed(i, 0) * p.x() + c.planes_normed(i, 1) * p.y() +
                    c.planes_normed(i, 2) * p.z() + c.planes_normed(i, 3) >= -inflate) {
                deep_inside = false;
                break;
            }
        }
        if (deep_inside) return true;   // 点深入（收缩 inflate 后的）走廊内部 => 侵入
    }
    return false;
}

bool SFCCache::tryAssign(const Eigen::Vector3d& odom,
                         const std::vector<Eigen::Vector3d>& refs,
                         int cur_path_version,
                         std::vector<int>& step_cover,
                         InvalidReason& reason,
                         double now) {
    reason = R_NONE;
    if (!enabled_ || !valid_) {
        reason = R_INIT;
        return false;
    }
    if (path_version_ != cur_path_version) {
        reason = R_PATH_VER;
        return false;
    }
    // B5（2026-10-08）：固定周期强制刷新——独立计时器（事件重建不重置相位），
    // 每 force_period_ 触发一次计划性重建；force_period_<=0 时行为与历史一致
    if (force_period_ > 0.0) {
        if (last_forced_stamp_ < 0.0) {
            last_forced_stamp_ = now;   // 首次进入：仅初始化计时
        } else if ((now - last_forced_stamp_) > force_period_) {
            last_forced_stamp_ = now;   // 记录本次周期刷新（重新计时）
            reason = R_PERIODIC;
            return false;
        }
    }
    if (ttl_ > 0.0 && (now - build_stamp_) > ttl_) {
        reason = R_TTL;
        return false;
    }
    if (findBestCover(odom) < 0) {  // 当前位置必须被缓存走廊覆盖（含 margin）
        reason = R_OUT_OF_SFC;
        return false;
    }
    step_cover.assign(refs.size(), -1);
    for (size_t i = 0; i < refs.size(); i++) {
        const int idx = findBestCover(refs[i]);
        if (idx < 0) {  // 任一步无法覆盖（含 margin）-> 整体失效重建
            reason = R_COVERAGE;
            return false;
        }
        step_cover[i] = idx;
    }
    return true;
}

}  // namespace sfc_cache
