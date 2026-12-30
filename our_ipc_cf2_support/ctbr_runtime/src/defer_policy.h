#pragma once
#include "ctbr_entry_transport.h"
#include <array>
#include <cmath>

namespace ctbr_flight {
// Only a single, known-unsent update may defer. No ACK/USB ambiguity, first
// entry, stale source, large change or consecutive refusal takes this branch.
inline bool mayDeferUnsubmitted(bool confirmed,bool first,bool previous_deferred,
    const ctbr_entry::Result& tx,uint64_t now,uint64_t last_ack,
    uint16_t raw,uint16_t last_raw,const std::array<double,3>& rate,
    const std::array<double,3>& last_rate,bool mocap_fresh)
{
  if(!confirmed||first||previous_deferred||!mocap_fresh||!last_ack||now<last_ack||
     now-last_ack>40000000ULL||!tx.timely||tx.cancelled||tx.uncertain()||tx.positiveSubmitted())return false;
  if(tx.code!=ctbr_entry::AttemptBudget&&tx.code!=ctbr_entry::LockBudget)return false;
  if(std::abs(int(raw)-int(last_raw))>64)return false;
  double change=0;for(size_t i=0;i<3;++i){if(!std::isfinite(rate[i])||!std::isfinite(last_rate[i]))return false;change+=std::pow(rate[i]-last_rate[i],2);}
  return std::sqrt(change)<=.05;
}
} // namespace ctbr_flight
