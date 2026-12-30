// ---------------------------------------------------------------
// 阶段 4 单元测试：r_tube 几何收缩（手册 §6.2 必做项）
//
// 收缩公式：D' = D + ||[A,B,C]|| * r；判定 A·p + D' <= 0 为“在（收缩后）走廊内”。
// 手册定死用例：盒子 x,y,z ∈ [-1,1]，r = 0.3 →
//   (0,0,0)    保留（中心）
//   (0.8,0,0)  排除（离面 0.2 < 0.3）
//   (0.65,0,0) 保留（离面 0.35 > 0.3）
// 另测：边界含等号、未归一化平面（范数公式）、r=0 零行为差异、
//       SFCCache::update 收缩集成、setShrink 运行期更新、复用 margin 联动。
//
// 编译运行：
//   g++ -O2 -std=c++14 -I our-IPC/include -I /usr/include/eigen3 \
//       our-IPC/test/tube_shrink_test.cpp our-IPC/include/sfc_cache.cpp -o /tmp/tube_test && /tmp/tube_test
// ---------------------------------------------------------------

#include "sfc_cache.h"

#include <cstdio>
#include <cmath>
#include <vector>

static int g_fail = 0;

static void check(bool cond, const char* name) {
    std::printf("[%s] %s\n", cond ? "PASS" : "FAIL", name);
    if (!cond) g_fail++;
}

// 点是否在（半空间交集）走廊内：所有面 A·p + D <= 0
static bool inCorridor(const sfc_cache::PlaneMatrix& planes, const Eigen::Vector3d& p) {
    for (int i = 0; i < planes.rows(); i++) {
        if (p.x() * planes(i, 0) + p.y() * planes(i, 1) + p.z() * planes(i, 2) + planes(i, 3) > 0.0) {
            return false;
        }
    }
    return true;
}

// 盒子 x,y,z ∈ [-1,1] 的 6 个面（scale 乘整行模拟未归一化：法向范数 = scale）
static sfc_cache::PlaneMatrix makeBox(double scale = 1.0) {
    const double s = scale;
    sfc_cache::PlaneMatrix m(6, 4);
    m.row(0) <<  s, 0, 0, -s;   //  x <= 1
    m.row(1) << -s, 0, 0, -s;   // -x <= 1
    m.row(2) << 0,  s, 0, -s;   //  y <= 1
    m.row(3) << 0, -s, 0, -s;   // -y <= 1
    m.row(4) << 0, 0,  s, -s;   //  z <= 1
    m.row(5) << 0, 0, -s, -s;   // -z <= 1
    return m;
}

int main() {
    // ---- 1. 手册定死用例：盒子 r=0.3 ----
    {
        auto sp = sfc_cache::shrinkPlanes(makeBox(), 0.3);
        check(inCorridor(sp, Eigen::Vector3d(0, 0, 0)),     "盒子 r=0.3: 中心 (0,0,0) 保留");
        check(!inCorridor(sp, Eigen::Vector3d(0.8, 0, 0)),  "盒子 r=0.3: (0.8,0,0) 排除");
        check(inCorridor(sp, Eigen::Vector3d(0.65, 0, 0)),  "盒子 r=0.3: (0.65,0,0) 保留");
    }

    // ---- 2. 收缩后边界：等价 |x| <= 0.7（含等号） ----
    {
        auto sp = sfc_cache::shrinkPlanes(makeBox(), 0.3);
        check(inCorridor(sp, Eigen::Vector3d(0.7, 0, 0)),          "边界 0.70 保留（含等号）");
        check(!inCorridor(sp, Eigen::Vector3d(0.71, 0, 0)),        "边界 0.71 排除");
        check(inCorridor(sp, Eigen::Vector3d(-0.7, 0.7, -0.7)),    "角点 (-0.7,0.7,-0.7) 保留");
    }

    // ---- 3. 未归一化平面：范数公式 D' = D + ||[A,B,C]|| * r ----
    {
        auto sp = sfc_cache::shrinkPlanes(makeBox(2.0), 0.3);   // 法向范数 2
        check(std::fabs(sp(0, 3) - (-1.4)) < 1e-9,                  "未归一化(范数2): D' = -2 + 2*0.3 = -1.4");
        check(inCorridor(sp, Eigen::Vector3d(0.65, 0, 0)),          "未归一化(范数2): (0.65,0,0) 保留");
        check(!inCorridor(sp, Eigen::Vector3d(0.8, 0, 0)),          "未归一化(范数2): (0.8,0,0) 排除");
    }

    // ---- 4. r=0：平面不变（关闭收缩时零行为差异） ----
    {
        auto box = makeBox();
        auto sp = sfc_cache::shrinkPlanes(box, 0.0);
        check((sp - box).norm() == 0.0, "r=0: 平面矩阵完全不变");
    }

    // ---- 5. SFCCache::update 收缩集成 ----
    {
        sfc_cache::SFCCache cache;
        cache.setParams(true, 0.0, 0.3, 0.0);   // ttl=0 关闭超时
        std::vector<sfc_cache::PlaneMatrix> list{makeBox()};
        cache.update(list, 1, 0.0);
        const auto& c = cache.corridorPlanes(0);
        check(std::fabs(c(0, 3) - (-0.7)) < 1e-9,   "缓存 update: 存收缩后平面 D=-0.7");
        check(inCorridor(c, Eigen::Vector3d(0.65, 0, 0)),   "缓存走廊: (0.65,0,0) 保留");
        check(!inCorridor(c, Eigen::Vector3d(0.8, 0, 0)),   "缓存走廊: (0.8,0,0) 排除");
    }
    {
        sfc_cache::SFCCache cache;
        cache.setParams(true, 0.0, 0.0, 0.0);   // shrink=0
        std::vector<sfc_cache::PlaneMatrix> list{makeBox()};
        cache.update(list, 1, 0.0);
        check(std::fabs(cache.corridorPlanes(0)(0, 3) - (-1.0)) < 1e-9, "shrink=0: 缓存存原始平面 D=-1");
    }

    // ---- 6. setShrink 运行期更新（三级在线保守化预留接口） ----
    {
        sfc_cache::SFCCache cache;
        cache.setParams(true, 0.0, 0.0, 0.0);
        cache.setShrink(0.3);   // 运行期改为 0.3
        std::vector<sfc_cache::PlaneMatrix> list{makeBox()};
        cache.update(list, 1, 0.0);
        check(std::fabs(cache.corridorPlanes(0)(0, 3) - (-0.7)) < 1e-9, "setShrink: 运行期更新生效 D=-0.7");
    }

    // ---- 7. 复用判定与收缩联动（margin 相对收缩后边界） ----
    {
        sfc_cache::SFCCache cache;
        cache.setParams(true, 0.0, 0.3, 0.05);  // 收缩 0.3，margin 0.05
        std::vector<sfc_cache::PlaneMatrix> list{makeBox()};
        cache.update(list, 7, 0.0);
        std::vector<Eigen::Vector3d> refs{Eigen::Vector3d(0.6, 0, 0)};
        std::vector<int> cover;
        sfc_cache::InvalidReason r = sfc_cache::R_NONE;
        const bool ok1 = cache.tryAssign(Eigen::Vector3d(0.6, 0, 0), refs, 7, cover, r, 0.1);
        check(ok1, "tryAssign: 0.6 距收缩边界 0.10 > margin 0.05 → 允许");
        const bool ok2 = cache.tryAssign(Eigen::Vector3d(0.68, 0, 0), refs, 7, cover, r, 0.1);
        check(!ok2 && r == sfc_cache::R_OUT_OF_SFC,
              "tryAssign: 0.68 距收缩边界 0.02 < margin → 拒绝 (R_OUT_OF_SFC)");
    }

    if (g_fail == 0) {
        std::printf("\n全部通过（0 失败）\n");
    } else {
        std::printf("\n失败 %d 项\n", g_fail);
    }
    return g_fail == 0 ? 0 : 1;
}
