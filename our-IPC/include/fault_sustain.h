#ifndef OUR_IPC_FAULT_SUSTAIN_H
#define OUR_IPC_FAULT_SUSTAIN_H

namespace our_ipc {
// 设计原则：避免单个瞬态噪声样本直接触发任务锁死。
// FaultSustain 把「条件成立」和「条件持续成立」分开：
//   条件不成立 -> 立刻清计时，返回 false
//   条件成立   -> 从第一次成立开始计时，满 timeout_s 才返回 true
// 调用方每个控制/回调周期都调用一次即可，不需要自己管复位。
//
// 只用于「证据质量」类判据：测量噪声、估计值暂不可用、单帧坏数据。
// 物理安全类（围栏越界、着陆急停、真实发散、走廊被穿入）必须保持立即触发，
// 不要套这一层 —— 分类表见 fault persistence policy。
class FaultSustain {
public:
    explicit FaultSustain(double timeout_s = .30) : timeout_(timeout_s) {}

    void set_timeout(double timeout_s) { if (timeout_s > 0. && timeout_s < 10.) timeout_ = timeout_s; }

    bool fired(bool condition, double now) {
        if (!condition) { since_ = 0.; return false; }
        if (since_ <= 0.) { since_ = now; return timeout_ <= 0.; }
        return now - since_ >= timeout_;
    }

    void reset() { since_ = 0.; }
    bool pending() const { return since_ > 0.; }
    double since() const { return since_; }
    double timeout() const { return timeout_; }

private:
    double timeout_{0.30};
    double since_{0.};
};
}  // namespace our_ipc

#endif
