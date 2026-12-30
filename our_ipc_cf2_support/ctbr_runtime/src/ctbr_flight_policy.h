#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace ctbr_flight {
enum class State {Idle,Prepared,AwaitingSource,Confirmed,Fault,Landing,Stopped,Cancelled};
inline const char* name(State s){switch(s){
 case State::Idle:return "IDLE";case State::Prepared:return "PREPARED";
 case State::AwaitingSource:return "AWAITING_CTBR_SOURCE";case State::Confirmed:return "CTBR_SOURCE_OBSERVED";
 case State::Fault:return "FAULT_LATCHED";case State::Landing:return "LAND_LATCHED";
 case State::Stopped:return "STOPPED_LATCHED";default:return "CANCELLED_LATCHED";}}

// Evidence from the existing 20 Hz hover and landing_diag blocks. This is a
// source-pattern observation, not a new firmware application acknowledgement.
class Policy {
 public:
  static constexpr double observation_budget_s=.800;
  bool prepare(){if(state_!=State::Idle)return false;state_=State::Prepared;return true;}
  bool begin(double now,uint32_t hover_floor,uint32_t source_floor){
    if(state_!=State::Prepared||!std::isfinite(now))return false;
    started_=now;hover_floor_=hover_floor;source_floor_=source_floor;
    state_=State::AwaitingSource;return true;
  }
  void radio(double now,bool first,bool zero_ack,bool valid_ack,bool timely,
             uint16_t raw,uint32_t firmware_floor){
    if(!active())return;
    if(!std::isfinite(now)){fail("invalid monotonic time");return;}
    if(first&&!zero_ack){fail("first checked packet was not zero");return;}
    const bool transport_ok=timely&&valid_ack;
    radio_window_[radio_index_++%kRadioWindowSlots]={now,transport_ok};
    if(!transport_ok){
      if(++consecutive_radio_failures_>=kMaxConsecutiveRadioFailures){
        fail("checked radio transaction failed");return;}
      return;}
    consecutive_radio_failures_=0;
    if(first){zero_ack_=zero_ack;first_valid_ack_=valid_ack;}
    history_[history_index_++%history_.size()]={now,firmware_floor,raw,true};
    // Window failure rate is a slow backstop for a link that keeps dropping
    // single packets without ever producing five in a row.
    {double oldest=now-kRadioWindowSeconds;unsigned total=0,failed=0;
     for(unsigned i=0;i<kRadioWindowSlots;++i){const auto&s=radio_window_[i];
       if(s.at>0&&s.at>=oldest){++total;if(!s.ok)++failed;}}
     if(total>=40&&failed*10>total*3){fail("radio window failure rate");return;}
    }
  }
  void hover(double received,uint32_t firmware,const std::array<double,7>& v){
    if(firmware<=hover_.firmware||!finite(v))return;
    hover_={received,firmware,v,true};
    if(firmware>hover_floor_&&state_==State::Confirmed){
      if(!(v[0]>0&&v[1]>0&&v[2]>0&&v[3]>0&&v[4]>0)||!matchesSent(received,firmware,v[0],.400))
        fail("onboard thrust or acknowledged motor evidence lost");
      else last_hover_match_=received;
    }
    pair(received);
  }
  void source(double received,uint32_t firmware,const std::array<double,7>& v){
    if(firmware<=source_.firmware||!finite(v))return;
    source_={received,firmware,v,true};
    if(firmware>source_floor_&&state_==State::Confirmed){
      if(!sourcePattern(v)||!matchesSent(received,firmware,v[4],.900))fail("CTBR source evidence lost");
      else last_source_match_=received;
    }
    pair(received);
  }
  void tick(double now){
    if(!active())return;
    if(!std::isfinite(now)||now<started_){fail("invalid monotonic time");return;}
    if(state_==State::AwaitingSource&&now-started_>=observation_budget_s)
      fail("CTBR source observation deadline");
    if(state_==State::Confirmed&&now-last_hover_match_>=.400)fail("onboard motor evidence stale");
    if(state_==State::Confirmed&&now-last_source_match_>=.900)fail("CTBR source evidence stale");
  }
  void fail(const char* why){if(state_!=State::Landing&&state_!=State::Stopped&&state_!=State::Cancelled){state_=State::Fault;reason_=why;}}
  void land(){if(state_!=State::Cancelled&&state_!=State::Stopped)state_=State::Landing;}
  void stop(){state_=State::Stopped;reason_="explicit motor stop";}
  void cancel(){state_=State::Cancelled;reason_="emergency";}
  bool active()const{return state_==State::AwaitingSource||state_==State::Confirmed;}
  bool sendable()const{return state_==State::Prepared||active();}
  bool confirmed()const{return state_==State::Confirmed;}
  bool everConfirmed()const{return ever_confirmed_;}
  bool zeroAck()const{return zero_ack_;}bool firstValidAck()const{return first_valid_ack_;}
  State state()const{return state_;}const char* reason()const{return reason_;}int matches()const{return matches_;}
 private:
  static constexpr unsigned kRadioWindowSlots=128;
  // v26 (2026-11-12): five failed transactions is ~100 ms at 50 Hz, far inside
  // the ~500 ms firmware watchdog. 15 keeps a one-off USB IN hiccup from
  // costing the task while still catching a dead link well before the
  // aircraft drops thrust on its own.
  static constexpr unsigned kMaxConsecutiveRadioFailures=15;
  static constexpr double kRadioWindowSeconds=20.;
  struct RadioSample{double at=0;bool ok=true;};
  struct Frame{double received=0;uint32_t firmware=0;std::array<double,7> values{};bool valid=false;};
  struct Sent{double at=0;uint32_t floor=0;uint16_t raw=0;bool valid=false;};
  static bool finite(const std::array<double,7>& v){return std::all_of(v.begin(),v.end(),[](double x){return std::isfinite(x);});}
  static bool sourcePattern(const std::array<double,7>& d){
    const auto info=static_cast<uint16_t>(d[5]);
    return std::abs(d[0])<=1.e-5&&std::abs(d[1])<=1.e-5&&
        (info&2)&&(info&8)&&!(info&(32|64|128|256));
  }
  bool matchesSent(double now,uint32_t firmware,double raw,double age=.400)const{
    if(!(raw>0))return false;
    for(const auto& h:history_)if(h.valid&&now>=h.at&&now-h.at<age&&
        firmware>h.floor&&std::abs(raw-h.raw)<=250.)return true;
    return false;
  }
  void pair(double now){
    if(state_!=State::AwaitingSource||!zero_ack_||!first_valid_ack_||!hover_.valid||!source_.valid)return;
    if(hover_.firmware<=hover_floor_||source_.firmware<=source_floor_||
       hover_.firmware<=last_pair_hover_||source_.firmware<=last_pair_source_)return;
    // Blocks are separate packets; require nearby firmware times, preserve
    // receipt and firmware clocks separately, and never count duplicates.
    // Recorded block phase offsets reach 26 ms with 1 ms firmware rounding.
    // 30 ms pairs adjacent 50 ms blocks without widening the 150 ms age gate.
    if(std::abs(int64_t(hover_.firmware)-int64_t(source_.firmware))>30||
       now<hover_.received||now<source_.received||
       now-hover_.received>observation_budget_s||now-source_.received>observation_budget_s)return;
    last_pair_hover_=hover_.firmware;last_pair_source_=source_.firmware;
    const auto& h=hover_.values;const auto& d=source_.values;
    // Cold-boot legacy RPYT leaves target z/vz at zero. Retained HL hover has
    // a positive target near .45 m and must never qualify on raw thrust alone.
    const bool legacy_target=sourcePattern(d)&&d[2]>.30;
    const bool persistent_zero=legacy_target&&d[4]==0&&h[0]==0&&h[1]==0&&h[2]==0&&h[3]==0&&h[4]==0;
    zero_pairs_=persistent_zero?zero_pairs_+1:0;
    // One frame may sample the necessary unlock zero. Two independent paired
    // zero frames mean it persisted across a log period; exit before 150 ms.
    if(state_==State::AwaitingSource&&zero_pairs_>=2){fail("two fresh zero-output CTBR source pairs");return;}
    const bool matching=legacy_target&&h[1]>0&&h[2]>0&&h[3]>0&&h[4]>0&&
        matchesSent(now,hover_.firmware,h[0])&&matchesSent(now,source_.firmware,d[4]);
    if(state_==State::AwaitingSource&&now-started_>=observation_budget_s){fail("late CTBR source evidence");return;}
    if(!matching){matches_=0;return;}
    ++matches_;
    if(matches_>=2){state_=State::Confirmed;ever_confirmed_=true;last_hover_match_=hover_.received;last_source_match_=source_.received;reason_="two fresh CTBR source and acknowledged-thrust pairs";}
  }
  State state_{State::Idle};const char* reason_{"not started"};
  double started_{0},last_hover_match_{0},last_source_match_{0};uint32_t hover_floor_{0},source_floor_{0},last_pair_hover_{0},last_pair_source_{0};
  Frame hover_,source_;std::array<Sent,64> history_{};size_t history_index_{0};
  RadioSample radio_window_[kRadioWindowSlots]{};
  unsigned radio_index_{0},consecutive_radio_failures_{0};
  int matches_{0},zero_pairs_{0};bool zero_ack_{false},first_valid_ack_{false},ever_confirmed_{false};
};
} // namespace ctbr_flight
