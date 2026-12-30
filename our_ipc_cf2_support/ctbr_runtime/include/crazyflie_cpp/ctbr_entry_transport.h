#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace ctbr_entry {
enum Code {Ok=0,NoAck=1,Deadline=2,Cancelled=3,LockBudget=4,Configuration=5,
           UsbOut=6,UsbIn=7,Malformed=8,Unsupported=9,AttemptBudget=10,PriorityYield=11};
enum Operation {Control=0,LogPing=1,MocapBroadcast=2};
constexpr uint64_t first_pair_budget_ns=20000000ULL;
constexpr uint64_t later_packet_budget_ns=10000000ULL;
// Refuse to submit a new USB OUT when little time remains for its response.
// This reserve reduces ambiguity; it does not guarantee USB completion.
constexpr unsigned minimum_attempt_budget_ms=3;
struct Attempt {
  uint64_t start_ns{0},end_ns{0};int phase{0},raw{0},seq_before{0},seq_after{0};
  bool out_submitted{false},ack{false},uncertain{false};int retry{0},usb_result{0},code{Ok},configuration_mask{0};
  uint64_t deadline_ns{0},usb_out_start_ns{0},usb_out_end_ns{0},usb_in_start_ns{0},usb_in_end_ns{0};
  int usb_out_budget_ms{0},usb_in_budget_ms{0},usb_out_result{0},usb_in_result{0},usb_out_actual{0},usb_in_actual{0};
  int operation{Control};uint64_t call_id{0},lock_requested_ns{0},lock_acquired_ns{0},configured_ns{0};
  float roll{0},pitch{0},yaw{0};
};
struct Result {
  std::array<Attempt,8> attempts{};size_t count{0};
  bool zero_ack{false},valid_ack{false},timely{false},cancelled{false},deadline_exceeded{false};
  int code{Ok};uint64_t started_ns{0},deadline_ns{0},ended_ns{0};
  uint64_t call_id{0},lock_acquired_ns{0},configured_ns{0};
  bool positiveSubmitted()const{for(size_t i=0;i<count;++i)if(attempts[i].phase==1&&attempts[i].out_submitted)return true;return false;}
  bool uncertain()const{for(size_t i=0;i<count;++i)if(attempts[i].uncertain)return true;return false;}
};
uint64_t nowNs();
bool flushTrace();
void appendTrace(const char* kind,const Attempt& attempt,int policy_state=-1,uint32_t firmware_ms=0);
void traceState(const char* kind,int state,uint32_t firmware_ms=0,int raw=0);
void schedulingTraceEnabled(bool enabled);
bool schedulingTraceIsEnabled();
uint64_t nextCallId();
struct RadioProgress {uint64_t last_mocap_ns{0};unsigned control_waiters{0};bool transport_uncertain{false};};
RadioProgress radioProgress(int device);
} // namespace ctbr_entry
