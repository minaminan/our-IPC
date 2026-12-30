#include "ctbr_entry_transport.h"
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <time.h>

namespace ctbr_entry {
uint64_t nowNs(){timespec t{};clock_gettime(CLOCK_MONOTONIC,&t);return uint64_t(t.tv_sec)*1000000000ULL+t.tv_nsec;}
namespace {
struct Event {const char* kind;Attempt tx;uint64_t unix_ns;int state;uint32_t firmware;};
struct Journal {
   // v27 (2026-11-13): 8192 filled before the end of every sortie and the
  // dropped tail is exactly the fault/landing evidence that matters. 65536 is
  // ~7x the observed volume; Event is 200 B so this is ~12.5 MB of BSS in a
  // diagnostic-only buffer written once at exit.
  std::mutex mutex;std::array<Event,65536> events{};size_t count=0,dropped=0;
  bool attempted=false,flushed=false;
  ~Journal(){flush();}
  bool flush(){
    std::lock_guard<std::mutex> lock(mutex);
    if(attempted)return flushed;
    const char* file=std::getenv("CTBR_ENTRY_TRACE_FILE");if(!file||!*file)return false;
    attempted=true;
    FILE* stream=std::fopen(file,"wx");
    if(!stream){std::fprintf(stderr,"Entry trace could not create %s\n",file);return false;}
    std::fprintf(stream,"index,kind,unix_ns,start_ns,end_ns,phase,raw,seq_before,seq_after,out_submitted,ack,retry,uncertain,usb_result,code,policy_state,firmware_ms,configuration_mask,deadline_ns,usb_out_start_ns,usb_out_end_ns,usb_in_start_ns,usb_in_end_ns,usb_out_budget_ms,usb_in_budget_ms,usb_out_result,usb_in_result,usb_out_actual,usb_in_actual,operation,call_id,lock_requested_ns,lock_acquired_ns,configured_ns,roll,pitch,yaw\n");
    for(size_t i=0;i<count;++i){const auto& e=events[i];const auto& t=e.tx;
      std::fprintf(stream,"%zu,%s,%llu,%llu,%llu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%llu,%llu,%llu,%llu,%llu,%d,%d,%d,%d,%d,%d,%d,%llu,%llu,%llu,%llu,%.9g,%.9g,%.9g\n",i,e.kind,
        (unsigned long long)e.unix_ns,(unsigned long long)t.start_ns,(unsigned long long)t.end_ns,
        t.phase,t.raw,t.seq_before,t.seq_after,t.out_submitted,t.ack,t.retry,t.uncertain,t.usb_result,t.code,e.state,e.firmware,t.configuration_mask,
        (unsigned long long)t.deadline_ns,(unsigned long long)t.usb_out_start_ns,(unsigned long long)t.usb_out_end_ns,
        (unsigned long long)t.usb_in_start_ns,(unsigned long long)t.usb_in_end_ns,t.usb_out_budget_ms,t.usb_in_budget_ms,
        t.usb_out_result,t.usb_in_result,t.usb_out_actual,t.usb_in_actual,t.operation,(unsigned long long)t.call_id,(unsigned long long)t.lock_requested_ns,(unsigned long long)t.lock_acquired_ns,(unsigned long long)t.configured_ns,t.roll,t.pitch,t.yaw);
    }
    if(std::fclose(stream)!=0)return false;
    const std::string metadata=std::string(file)+".metadata.json";stream=std::fopen(metadata.c_str(),"wx");
    if(!stream)return false;
    {std::fprintf(stream,"{\"flushed\":true,\"events\":%zu,\"dropped\":%zu,\"capacity\":65536,\"scope\":\"Radio ACK and host clocks are not STM32 execution acknowledgements\"}\n",count,dropped);if(std::fclose(stream)!=0)return false;}
    flushed=true;
    std::fprintf(stderr,"CTBR entry trace saved: %s; events=%zu dropped=%zu\n",file,count,dropped);
    return true;
  }
};
Journal journal;
}
bool flushTrace(){return journal.flush();}
void appendTrace(const char* kind,const Attempt& attempt,int state,uint32_t firmware){
  timespec t{};clock_gettime(CLOCK_REALTIME,&t);
  std::lock_guard<std::mutex> lock(journal.mutex);
  if(journal.count==journal.events.size()){++journal.dropped;return;}
  journal.events[journal.count++]={kind,attempt,uint64_t(t.tv_sec)*1000000000ULL+t.tv_nsec,state,firmware};
}
void traceState(const char* kind,int state,uint32_t firmware,int raw){
  Attempt event;event.start_ns=event.end_ns=nowNs();event.raw=raw;
  appendTrace(kind,event,state,firmware);
}
}
