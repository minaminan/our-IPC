#include "Crazyflie.h"
#include "ctbr_entry_transport.h"
#include "radio_priority.h"
#include <libusb-1.0/libusb.h>
#include <algorithm>
#include <cstring>
#include <mutex>
#include <cmath>
#include "quatcompress.inc"

extern std::mutex g_radioMutex[];
namespace {
unsigned remainingMs(uint64_t deadline){auto now=ctbr_entry::nowNs();return deadline>now?unsigned((deadline-now)/1000000ULL):0;}
void journal(const char*kind,ctbr_entry::Attempt& a){a.end_ns=ctbr_entry::nowNs();if(ctbr_entry::schedulingTraceIsEnabled())ctbr_entry::appendTrace(kind,a);}
}

bool Crazyflie::scheduledPingBefore(uint64_t deadline)
{
  if(!m_radio||m_devId<0||m_devId>=16)return false;
  // A generic log block's data callback is driven by the library's batch
  // response path. The ping is only safe after the corresponding log/start
  // setup completed; keep this call bounded and explicitly request one ACK.
  const unsigned queued_before=ctbr_entry::priorities[m_devId].control_waiters.load();
  ctbr_entry::ControlWaiting waiter(m_devId);
  ctbr_entry::Attempt a;a.operation=ctbr_entry::LogPing;a.phase=3;a.call_id=ctbr_entry::nextCallId();a.start_ns=a.lock_requested_ns=ctbr_entry::nowNs();a.deadline_ns=deadline;
  auto& priority=ctbr_entry::priorities[m_devId];std::unique_lock<std::mutex> lock(g_radioMutex[m_devId],std::try_to_lock);
  const bool transport_was_uncertain=priority.transport_uncertain.load();
  if(!lock||queued_before){a.code=ctbr_entry::PriorityYield;if(lock)lock.unlock();journal("log_ping_yield",a);return false;}
  a.lock_acquired_ns=ctbr_entry::nowNs();
  ctbr_entry::Attempt config;
  // A failed no-ACK background transfer may leave radio state unknown.
  // Reconfigure all radio fields before the next ACK-dependent ping so a
  // transient USB fault can recover without starving firmware telemetry.
  if(!m_radio->entryConfigureBefore(m_address,m_channel,int(m_datarate),deadline,config,true,transport_was_uncertain)){
    a.configuration_mask=config.configuration_mask;a.code=config.code;a.uncertain=config.uncertain;if(a.uncertain)priority.transport_uncertain.store(true);lock.unlock();journal("log_ping_config_failed",a);return false;}
  a.configuration_mask=config.configuration_mask;a.configured_ns=ctbr_entry::nowNs();a.seq_before=m_curr_up;
  crtpEmpty packet;uint8_t data=*(reinterpret_cast<uint8_t*>(&packet));data=(data&0xf3)|(m_curr_up<<3)|(m_curr_down<<2);
  ITransport::Ack ack;bool response=m_radio->entryPacketBefore(&data,1,ack,deadline,a);
  if(a.uncertain)priority.transport_uncertain.store(true);
  const bool fresh=response&&ack.ack&&ack.size>0&&(ack.data[0]&4)==(m_curr_down<<2);
  if(response&&ack.ack){if(fresh)m_curr_down=1-m_curr_down;m_curr_up=1-m_curr_up;priority.transport_uncertain.store(false);}
  a.seq_after=m_curr_up;lock.unlock();waiter.release();
  // Match Crazyflie::sendPacketInternal semantics: every ACK is dispatched.
  // Log packets normally carry data, but empty ACKs also update the SDK batch
  // state and must not be silently dropped by the scheduler.
  if(response&&ack.ack&&(fresh||ack.size==0))handleAck(ack);
  journal("log_ping",a);return response&&ack.ack&&a.end_ns<=deadline;
}

bool Crazyflie::scheduledMocapFresh(uint64_t now,uint64_t max_age)const
{
  if(m_devId<0||m_devId>=16)return false;
  auto stamp=ctbr_entry::priorities[m_devId].last_mocap_ns.load();return stamp&&now>=stamp&&now-stamp<max_age;
}

bool Crazyflie::scheduledTransportHealthy()const
{return m_devId>=0&&m_devId<16&&!ctbr_entry::priorities[m_devId].transport_uncertain.load();}

bool Crazyradio::scheduledNoAckBefore(const uint8_t*data,uint32_t length,uint64_t deadline,ctbr_entry::Attempt& a)
{
  unsigned budget=remainingMs(deadline);if(!budget){a.code=ctbr_entry::AttemptBudget;return false;}
  int actual=0;a.usb_out_start_ns=ctbr_entry::nowNs();a.usb_out_budget_ms=budget;a.out_submitted=true;
  int result=libusb_bulk_transfer(m_handle,0x01,const_cast<uint8_t*>(data),length,&actual,budget);
  a.usb_out_end_ns=ctbr_entry::nowNs();a.usb_result=a.usb_out_result=result;a.usb_out_actual=actual;
  if(result!=LIBUSB_SUCCESS||actual!=int(length)){a.code=ctbr_entry::UsbOut;a.uncertain=true;return false;}
  if(a.usb_out_end_ns>deadline){a.code=ctbr_entry::Deadline;return false;}
  return true;
}

// Direct-mocap background traffic now uses the owning Crazyflie object.
bool CrazyflieBroadcaster::scheduledBroadcastBefore(const uint8_t*,uint32_t,uint64_t){return false;}
// Runs on the same Crazyflie object and ROS callback queue as log polling
// and control. No independent SafeLink counters or ACK payload consumers.
bool Crazyflie::scheduledMocapPacketBefore(const uint8_t* data,uint32_t length,uint64_t deadline)
{
  if(!m_radio||m_devId<0||m_devId>=16||!data)return false;
  const bool pose=length==13&&(data[0]&0xf3)==0x61&&data[1]==9&&data[2]==uint8_t(m_address);
  const bool position=length==8&&(data[0]&0xf3)==0x62&&data[1]==uint8_t(m_address);
  if(!pose&&!position)return false;
  ctbr_entry::Attempt a;a.operation=ctbr_entry::MocapBroadcast;a.phase=4;
  a.call_id=ctbr_entry::nextCallId();a.start_ns=a.lock_requested_ns=ctbr_entry::nowNs();a.deadline_ns=deadline;
  auto& priority=ctbr_entry::priorities[m_devId];
  const uint64_t last=priority.last_mocap_ns.load();
  if(last&&a.start_ns>=last&&a.start_ns-last<40000000ULL){a.code=ctbr_entry::PriorityYield;journal("mocap_rate_yield",a);return false;}
  std::unique_lock<std::mutex> lock(g_radioMutex[m_devId],std::try_to_lock);
  if(!lock||priority.control_waiters.load()){
    a.code=ctbr_entry::PriorityYield;if(lock)lock.unlock();journal("mocap_yield",a);return false;
  }
  // v25: previously this refused the broadcast outright while the radio owner
  // was quarantined, and nothing else refreshes last_mocap_ns during quarantine.
  // One failed USB transaction could therefore age the mocap stream past 120 ms
  // and latch "scheduled mocap stream stale" while the link itself was healthy.
  // Attempt the broadcast anyway (rate limit and control-waiter yield above are
  // unchanged) and let a successful ACK'd broadcast resynchronise below.
  const bool quarantined=priority.transport_uncertain.load();
  if(quarantined)journal("MOCAP_QUARANTINE_RESYNC",a);
  a.lock_acquired_ns=ctbr_entry::nowNs();ctbr_entry::Attempt config;
  if(!m_radio->entryConfigureBefore(m_address,m_channel,int(m_datarate),deadline,config,true,false)){
    a.configuration_mask=config.configuration_mask;a.code=config.code;a.uncertain=config.uncertain;
    if(a.uncertain)priority.transport_uncertain.store(true);
    lock.unlock();journal("mocap_config_failed",a);return false;
  }
  a.configuration_mask=config.configuration_mask;a.configured_ns=ctbr_entry::nowNs();a.seq_before=m_curr_up;
  std::array<uint8_t,32> packet{};std::memcpy(packet.data(),data,length);
  packet[0]=(packet[0]&0xf3)|(m_curr_up<<3)|(m_curr_down<<2);
  ITransport::Ack ack;const bool response=m_radio->entryPacketBefore(packet.data(),length,ack,deadline,a);
  if(a.uncertain)priority.transport_uncertain.store(true);
  const bool fresh=response&&ack.ack&&ack.size>0&&(ack.data[0]&4)==(m_curr_down<<2);
  if(response&&ack.ack){if(fresh)m_curr_down=1-m_curr_down;m_curr_up=1-m_curr_up;}
  a.seq_after=m_curr_up;const uint64_t ended=ctbr_entry::nowNs();
  const bool sent=response&&ack.ack&&ended<=deadline;
  if(sent){priority.last_mocap_ns.store(ended);if(quarantined)priority.transport_uncertain.store(false);}
  else if(response&&ack.ack)a.code=ctbr_entry::Deadline;
  lock.unlock();
  if(response&&ack.ack&&(fresh||ack.size==0))handleAck(ack);
  journal("mocap_tx",a);return sent;
}
