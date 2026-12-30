#pragma once
#include <cmath>
#include <cstdint>

namespace ctbr_entry {
enum class State {Idle,Prepared,AwaitingObservation,Confirmed,Failed,Cancelled,Stopped};
inline const char* name(State state) {
  switch(state) {
    case State::Idle:return "IDLE";case State::Prepared:return "PREPARED";
    case State::AwaitingObservation:return "AWAITING_ONBOARD_NONZERO";
    case State::Confirmed:return "ONBOARD_NONZERO_OBSERVED";
    case State::Failed:return "FAILED_LATCHED";case State::Cancelled:return "CANCELLED_LATCHED";
    default:return "STOPPED_LATCHED";
  }
}

// Prop-off diagnostic policy only. Confirmation is matching telemetry, not a
// firmware application ACK. No flight authorization or actuator API is here.
class Policy {
 public:
  static constexpr double observation_budget_s=.15;
  bool prepare() {
    if(state_!=State::Idle)return false;
    state_=State::Prepared;return true;
  }
  bool begin(double now,uint32_t baseline,uint16_t raw) {
    if(state_!=State::Prepared || !std::isfinite(now) || raw==0)return false;
    started_=now;deadline_=now+observation_budget_s;
    baseline_=last_firmware_=baseline;expected_raw_=raw;matches_=0;return true;
  }
  void radioResult(bool zero_ack,bool valid_ack,bool timely,bool cancelled=false) {
    if(state_!=State::Prepared)return;
    zero_ack_=zero_ack;valid_ack_=valid_ack;
    if(cancelled){state_=State::Cancelled;reason_="emergency during entry";}
    else if(!timely||!zero_ack||!valid_ack)fail("entry radio result not confirmed within budget");
    else state_=State::AwaitingObservation;
  }
  void observe(double now,uint32_t firmware,float raw,bool motors_nonzero) {
    tick(now);
    if((state_!=State::AwaitingObservation&&state_!=State::Confirmed) || firmware<=last_firmware_ || firmware<=baseline_)return;
    last_firmware_=firmware;
    const bool matching=std::isfinite(raw) && raw>0 && motors_nonzero &&
        std::abs(double(raw)-expected_raw_)<=250.;
    if(state_==State::Confirmed){if(!matching)fail("onboard execution lost during fixed bench pulse");return;}
    matches_=matching?matches_+1:0;
    if(matches_>=2){state_=State::Confirmed;ever_confirmed_=true;reason_="two increasing matching nonzero onboard samples";}
  }
  void tick(double now) {
    if(state_==State::AwaitingObservation && (!std::isfinite(now)||now>=deadline_))
      fail("onboard nonzero observation deadline");
  }
  void fail(const char* reason) {
    if(state_==State::Stopped||state_==State::Cancelled)return;
    state_=State::Failed;reason_=reason;
  }
  void cancel(){if(state_!=State::Stopped){state_=State::Cancelled;reason_="emergency";}}
  void stop(){state_=State::Stopped;reason_="explicit stop";}
  State state()const{return state_;}
  const char* reason()const{return reason_;}
  bool zeroAck()const{return zero_ack_;}bool validAck()const{return valid_ack_;}
  int matches()const{return matches_;}
  bool canSend()const{return state_==State::Prepared||state_==State::AwaitingObservation||state_==State::Confirmed;}
  bool confirmed()const{return state_==State::Confirmed;}
  bool everConfirmed()const{return ever_confirmed_;}
 private:
  State state_{State::Idle};double started_{0},deadline_{0};uint32_t baseline_{0},last_firmware_{0};
  uint16_t expected_raw_{0};int matches_{0};bool zero_ack_{false},valid_ack_{false},ever_confirmed_{false};
  const char* reason_{"not started"};
};
} // namespace ctbr_entry
