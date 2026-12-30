// Isolated, nonvirtual SDK API extension. Existing library objects/layouts and
// normal sends are unchanged. Only a bench candidate calls these methods.
#include "Crazyflie.h"
#include "ctbr_entry_transport.h"
#include "radio_priority.h"
#include <libusb-1.0/libusb.h>
#include <algorithm>
#include <cstring>
#include <mutex>
#include <thread>

extern std::mutex g_radioMutex[];
namespace ctbr_entry {
RadioPriority priorities[16];
namespace {std::atomic<bool> trace_background{false};std::atomic<uint64_t> call_counter{0};}
void schedulingTraceEnabled(bool value){trace_background.store(value);}
bool schedulingTraceIsEnabled(){return trace_background.load();}
uint64_t nextCallId(){return ++call_counter;}
RadioProgress radioProgress(int device){RadioProgress out;if(device>=0&&device<16){out.last_mocap_ns=priorities[device].last_mocap_ns.load();out.control_waiters=priorities[device].control_waiters.load();out.transport_uncertain=priorities[device].transport_uncertain.load();}return out;}
}
namespace {
unsigned int remainingMs(uint64_t deadline) {
  const auto now=ctbr_entry::nowNs();
  return deadline>now?unsigned((deadline-now)/1000000ULL):0;
}
bool cancelled(const std::atomic<bool>* flag){return flag && flag->load();}
}

bool Crazyradio::entryConfigureBefore(uint64_t address,uint8_t channel,int datarate,
    uint64_t deadline,ctbr_entry::Attempt& trace,bool acknowledge,bool force_configuration) {
  trace.phase=2;trace.start_ns=ctbr_entry::nowNs();trace.deadline_ns=deadline;
  auto control=[&](uint8_t request,uint16_t value,unsigned char* bytes,uint16_t size)->bool {
    const unsigned budget=remainingMs(deadline);
    if(!budget){trace.code=ctbr_entry::Deadline;return false;}
    trace.out_submitted=true;
    const int received=libusb_control_transfer(m_handle,LIBUSB_REQUEST_TYPE_VENDOR,request,value,0,bytes,size,budget);
    trace.usb_result=received;
    if(received!=int(size)){trace.code=ctbr_entry::Configuration;trace.uncertain=true;return false;}
    return true;
  };
  bool ok=true;
  if(force_configuration||m_address!=address){
    unsigned char bytes[5];for(int i=0;i<5;++i)bytes[4-i]=(address>>(8*i))&0xff;
    trace.configuration_mask|=1;ok=control(0x02,0,bytes,5);if(ok)m_address=address;
  }
  if(ok&&(force_configuration||m_channel!=channel)){trace.configuration_mask|=2;ok=control(0x01,channel,nullptr,0);if(ok)m_channel=channel;}
  if(ok&&(force_configuration||int(m_datarate)!=datarate)){trace.configuration_mask|=4;ok=control(0x03,datarate,nullptr,0);if(ok)m_datarate=Datarate(datarate);}
  if(ok&&(force_configuration||m_ackEnable!=acknowledge)){trace.configuration_mask|=8;ok=control(0x10,acknowledge?1:0,nullptr,0);if(ok)m_ackEnable=acknowledge;}
  trace.end_ns=ctbr_entry::nowNs();
  if(trace.end_ns>deadline){trace.code=ctbr_entry::Deadline;return false;}
  return ok;
}

// Added only to the isolated copied Crazyradio.h; not virtual, no new fields.
bool Crazyradio::entryPacketBefore(const uint8_t* data,uint32_t length,
    ITransport::Ack& ack,uint64_t deadline,ctbr_entry::Attempt& trace) {
  std::memset(&ack,0,sizeof(ack));
  trace.deadline_ns=deadline;
  unsigned int budget=remainingMs(deadline);
  const unsigned minimum=trace.operation==ctbr_entry::LogPing?2:ctbr_entry::minimum_attempt_budget_ms;
  if(budget<minimum){trace.code=ctbr_entry::AttemptBudget;return false;}
  if(!m_handle){trace.code=ctbr_entry::Unsupported;return false;}
  int actual=0;
  trace.usb_out_budget_ms=budget;trace.usb_out_start_ns=ctbr_entry::nowNs();
  trace.out_submitted=true;
  trace.usb_result=libusb_bulk_transfer(m_handle,0x01,const_cast<uint8_t*>(data),length,&actual,budget);
  trace.usb_out_end_ns=ctbr_entry::nowNs();trace.usb_out_result=trace.usb_result;trace.usb_out_actual=actual;
  if(trace.usb_result!=LIBUSB_SUCCESS || actual!=int(length)) {
    trace.uncertain=true;trace.code=ctbr_entry::UsbOut;return false;
  }
  budget=remainingMs(deadline);
  if(!budget){trace.uncertain=true;trace.code=ctbr_entry::Deadline;return false;}
  trace.usb_in_budget_ms=budget;trace.usb_in_start_ns=ctbr_entry::nowNs();
  trace.usb_result=libusb_bulk_transfer(m_handle,0x81,reinterpret_cast<uint8_t*>(&ack),sizeof(ack)-1,&actual,budget);
  trace.usb_in_end_ns=ctbr_entry::nowNs();trace.usb_in_result=trace.usb_result;trace.usb_in_actual=actual;
  if(trace.usb_result!=LIBUSB_SUCCESS) {
    // A late response could still be pending: do not retry in this transaction.
    trace.uncertain=true;trace.code=ctbr_entry::UsbIn;ack=ITransport::Ack();return false;
  }
  // The existing handleAck console callback expects a terminating byte. Keep
  // room in data[] rather than writing beyond it on a full 32-byte payload.
  if(actual<1 || actual>int(sizeof(ack)-2)) {
    trace.uncertain=true;trace.code=ctbr_entry::Malformed;ack=ITransport::Ack();return false;
  }
  ack.size=actual-1;
  ack.data[ack.size]=0;
  // Crazyradio wire retry count is bits 7..4. The legacy SDK bitfield
  // places retry immediately after two bits, so do not use ack.retry here.
  trace.ack=ack.ack;trace.retry=(reinterpret_cast<const uint8_t*>(&ack)[0]>>4)&0x0f;
  trace.code=ack.ack?ctbr_entry::Ok:ctbr_entry::NoAck;
  return true;
}

bool Crazyflie::entrySetpointsBefore(float roll,float pitch,float yaw,uint16_t raw,
    bool send_zero,uint64_t deadline,const std::atomic<bool>* cancel,ctbr_entry::Result& result) {
  result=ctbr_entry::Result();result.started_ns=ctbr_entry::nowNs();result.deadline_ns=deadline;
  result.call_id=ctbr_entry::nextCallId();
  auto finish=[&]()->bool {
    result.ended_ns=ctbr_entry::nowNs();
    result.cancelled=result.cancelled||cancelled(cancel);
    if(m_devId>=0&&m_devId<16&&result.uncertain())ctbr_entry::priorities[m_devId].transport_uncertain.store(true);
    result.timely=result.ended_ns<=deadline;result.deadline_exceeded=!result.timely;
    // Preserve USB/config/NoAck causes even when the total deadline is also
    // exceeded. A late successful transport still fails with Deadline.
    if(!result.timely&&result.code==ctbr_entry::Ok)result.code=ctbr_entry::Deadline;
    if(result.cancelled)result.code=ctbr_entry::Cancelled;
    for(size_t i=0;i<result.count;++i){auto& a=result.attempts[i];a.call_id=result.call_id;a.lock_requested_ns=result.started_ns;a.lock_acquired_ns=result.lock_acquired_ns;a.configured_ns=result.configured_ns;
      ctbr_entry::appendTrace(a.phase==2?"radio_config":"radio_tx",a);}
    ctbr_entry::Attempt call;call.phase=5;call.call_id=result.call_id;call.start_ns=call.lock_requested_ns=result.started_ns;
    call.end_ns=result.ended_ns;call.deadline_ns=result.deadline_ns;call.lock_acquired_ns=result.lock_acquired_ns;call.configured_ns=result.configured_ns;call.code=result.code;
    ctbr_entry::appendTrace("control_call",call);
    return result.zero_ack&&result.valid_ack&&result.timely&&!result.cancelled;
  };
  if(!m_radio || m_devId<0 || m_devId>=16){result.code=ctbr_entry::Unsupported;return finish();}
  ctbr_entry::ControlWaiting priority(m_devId);
  if(ctbr_entry::priorities[m_devId].transport_uncertain.load()){
    ctbr_entry::Attempt a;a.phase=3;a.operation=ctbr_entry::LogPing;a.code=ctbr_entry::UsbIn;a.uncertain=true;a.start_ns=a.end_ns=ctbr_entry::nowNs();
    result.attempts[result.count++]=a;result.code=ctbr_entry::UsbIn;return finish();}
  std::unique_lock<std::mutex> lock(g_radioMutex[m_devId],std::defer_lock);
  while(!lock.try_lock()) {
    if(cancelled(cancel)){result.cancelled=true;result.code=ctbr_entry::Cancelled;return finish();}
    if(!remainingMs(deadline)){result.code=ctbr_entry::LockBudget;return finish();}
    std::this_thread::sleep_for(std::chrono::microseconds(50));
  }
  // A log or mocap no-ACK transaction may leave the radio ACK mode disabled.
  // Restore ACK-enabled mode inside the bounded control transaction before
  // accepting a new entry/control packet; otherwise all following telemetry
  // can silently remain absent while the host reports no error.
  result.lock_acquired_ns=ctbr_entry::nowNs();
  // Motion-capture broadcasts share this radio and can leave another address
  // selected. Reconfigure under the same lock and deadline, never via the
  // legacy one-second vendor setup calls.
  if(m_radio->getAddress()!=m_address || m_radio->getChannel()!=m_channel ||
     m_radio->getDatarate()!=m_datarate || !m_radio->getAckEnable()) {
    ctbr_entry::Attempt config;
    const bool ok=m_radio->entryConfigureBefore(m_address,m_channel,int(m_datarate),deadline,config);
    result.attempts[result.count++]=config;
    if(!ok){result.code=config.code;lock.unlock();return finish();}
  }
  result.configured_ns=ctbr_entry::nowNs();
  std::array<ITransport::Ack,6> received_acks{};size_t received_count=0;
  auto send=[&](int phase,uint16_t value)->bool {
    // Reuse the identical packet/sequence under the same radio mutex.
    // Three is a ceiling; the original absolute deadline and 3 ms submit
    // reserve still determine whether any next attempt may start.
    for(int attempt=0;attempt<3;++attempt) {
      if(cancelled(cancel)){result.cancelled=true;result.code=ctbr_entry::Cancelled;return false;}
      if(!remainingMs(deadline)){result.code=ctbr_entry::Deadline;return false;}
      // After a known NoAck, retain that cause when the reserve disallows
      // another submission. Never treat a submitted NoAck as an unsent defer.
      if(attempt>0 && remainingMs(deadline)<ctbr_entry::minimum_attempt_budget_ms)return false;
      ctbr_entry::Attempt trace;trace.phase=phase;trace.raw=value;
      trace.roll=phase==0?0:roll;trace.pitch=phase==0?0:pitch;trace.yaw=phase==0?0:yaw;
      trace.start_ns=ctbr_entry::nowNs();trace.seq_before=m_curr_up;
      crtpSetpointRequest packet(phase==0?0:roll,phase==0?0:pitch,phase==0?0:yaw,value);
      std::array<uint8_t,sizeof(packet)> bytes{};std::memcpy(bytes.data(),&packet,sizeof(packet));
      bytes[0]=(bytes[0]&0xf3)|(m_curr_up<<3)|(m_curr_down<<2);
      ITransport::Ack ack;
      const bool response=m_radio->entryPacketBefore(bytes.data(),bytes.size(),ack,deadline,trace);
      if(response && ack.ack) {
        const bool fresh=ack.size>0 && (ack.data[0]&0x04)==(m_curr_down<<2);
        if(fresh)m_curr_down=1-m_curr_down;
        m_curr_up=1-m_curr_up;
        // Process callbacks after releasing the radio lock. A log callback
        // may request stop; calling it here could recursively lock the radio.
        if(fresh||ack.size==0)received_acks[received_count++]=ack;
      }
      trace.end_ns=ctbr_entry::nowNs();trace.seq_after=m_curr_up;
      result.attempts[result.count++]=trace;
      result.code=trace.code;
      if(!response || trace.uncertain)return false;
      if(ack.ack)return true;
    }
    return false;
  };
  // Keep the shared radio mutex across zero and first valid so a log ping
  // cannot consume an unacknowledged SafeLink sequence between retries.
  result.zero_ack=!send_zero || send(0,0);
  if(result.zero_ack && !cancelled(cancel))result.valid_ack=send(1,raw);
  lock.unlock();
  priority.release();
  for(size_t i=0;i<received_count;++i)handleAck(received_acks[i]);
  return finish();
}
