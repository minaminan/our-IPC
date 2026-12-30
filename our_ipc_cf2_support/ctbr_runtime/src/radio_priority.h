#pragma once
#include <atomic>
#include <cstdint>

namespace ctbr_entry {
// All actual USB calls still use the SDK's one mutex per radio. This hint
// keeps background traffic from beginning another transaction while control
// is already queued. It does not assert hard real-time scheduling.
struct RadioPriority {
  std::atomic<unsigned> control_waiters{0};
  std::atomic<uint64_t> last_mocap_ns{0};
  std::atomic<bool> transport_uncertain{false};
  std::atomic<int> safe_up{0};
  std::atomic<int> safe_down{0};
};
extern RadioPriority priorities[16];
struct ControlWaiting {
  RadioPriority& priority;
  bool held{true};
  explicit ControlWaiting(int device):priority(priorities[device]){++priority.control_waiters;}
  void release(){if(held){--priority.control_waiters;held=false;}}
  ~ControlWaiting(){release();}
};
} // namespace ctbr_entry
