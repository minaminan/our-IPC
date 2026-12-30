  void publishRadioHealth()
  {
    const uint64_t now=ctbr_entry::nowNs();if(now-m_radioHealthPublishedAt<100000000ULL)return;m_radioHealthPublishedAt=now;
    std_msgs::String msg;std::ostringstream out;
    out<<"{\"transport_healthy\":"<<(m_cf.scheduledTransportHealthy()?"true":"false")
       <<",\"mocap_fresh\":"<<(m_cf.scheduledMocapFresh(now,120000000ULL)?"true":"false")
       <<",\"feedback_topic\":\"/cf2/bodyrate_sent\",\"deferred_updates\":"<<m_radioDeferredTotal
       <<",\"last_update_deferred\":"<<(m_radioPreviouslyDeferred?"true":"false")<<"}";
    msg.data=out.str();m_pubRadioHealth.publish(msg);
  }

  void flightEntryStatus(const char* event)
  {
    std_msgs::String m;std::ostringstream out;
    out<<"{\"event\":\""<<event<<"\",\"state\":\""<<ctbr_flight::name(m_flightPolicy.state())
       <<"\",\"confirmed\":"<<(m_flightPolicy.confirmed()?"true":"false")
       <<",\"ever_confirmed\":"<<(m_flightPolicy.everConfirmed()?"true":"false")
       <<",\"zero_radio_ack\":"<<(m_flightPolicy.zeroAck()?"true":"false")
       <<",\"first_valid_radio_ack\":"<<(m_flightPolicy.firstValidAck()?"true":"false")
       <<",\"matching_pairs\":"<<m_flightPolicy.matches()<<",\"reason\":\""<<m_flightPolicy.reason()
       <<"\",\"last_tx_code\":"<<m_flightLastResult.code
       <<",\"last_packet_ack\":"<<(m_flightLastResult.valid_ack?"true":"false")
       <<",\"last_tx_deadline_exceeded\":"<<(m_flightLastResult.deadline_exceeded?"true":"false")
       <<",\"deferred_updates\":"<<m_radioDeferredTotal<<",\"last_update_deferred\":"<<(m_radioPreviouslyDeferred?"true":"false")
       <<",\"radio_transport_healthy\":"<<(m_cf.scheduledTransportHealthy()?"true":"false")
       <<",\"live_enabled\":"<<(m_flightLiveEnabled?"true":"false")<<"}";
    m.data=out.str();m_pubFlightEntry.publish(m);
    ctbr_entry::traceState(event,int(m_flightPolicy.state()),m_landingDiagCfTime,0);
  }

  bool flightGuardedLand(const crazyswarm::Land::Request& req)
  {
    if(m_landingEmergency.load())return false;
    if(!std::isfinite(req.height)||!std::isfinite(req.duration.toSec())||req.height<0||
       req.duration.toSec()<=0||req.groupMask!=0)return false;
    // Server-initiated fault Land and the bridge RPC share this queue. A second
    // request must not inject another position packet into an accepted descent.
    if(m_flightLandAccepted&&!m_landingFallback){
      return std::abs(req.height-m_flightLandHeight)<1.e-5&&
          std::abs(req.duration.toSec()-m_flightLandDuration)<1.e-5;
    }
    m_landingGate=true;m_bodyrateCommandActive=false;m_bodyrateThrustUnlocked=false;
    ctbr_entry::schedulingTraceEnabled(false);
    m_flightPolicy.land();flightEntryStatus("LAND_LATCHED");
    const bool accepted=landAfterBodyrate(req);
    if(accepted){m_flightLandAccepted=true;m_flightLandHeight=req.height;m_flightLandDuration=req.duration.toSec();}
    return accepted;
  }

  void flightFault(const char* reason)
  {
    if(m_landingEmergency.load()){m_flightPolicy.cancel();return;}
    if(m_flightFaultIssued||m_flightPolicy.state()==ctbr_flight::State::Stopped)return;
    m_flightFaultIssued=true;m_flightPolicy.fail(reason);
    // Gate all late commands before publication, radio calls, or an RPC.
    m_landingGate=true;m_bodyrateCommandActive=false;m_bodyrateThrustUnlocked=false;
    flightEntryStatus("FLIGHT_FAULT_LATCHED");
    std_msgs::String msg;msg.data=std::string("checked CTBR entry: ")+reason;m_pubFlightFault.publish(msg);
    crazyswarm::Land::Request req;req.groupMask=0;req.height=.05;req.duration=ros::Duration(2.5);
    // This runs after checked transport released its radio lock. The original
    // guarded Land owns position drain, LAND_2, notify and onboard evidence.
    flightGuardedLand(req);
  }

  void flightObserveHover(uint32_t firmware,const std::vector<double>& values)
  {
    if(values.size()!=7||!std::all_of(values.begin(),values.end(),[](double x){return std::isfinite(x);})||firmware<=m_flightHoverFirmware)return;
    m_flightHoverFirmware=firmware;m_flightHoverAt=ros::Time::now();
    m_flightHoverValues=values;
    std::array<double,7> frame;std::copy(values.begin(),values.end(),frame.begin());
    const auto previous=m_flightPolicy.state();
    m_flightPolicy.hover(ctbr_entry::nowNs()/1.e9,firmware,frame);
    // Callbacks can be invoked from SDK handleAck; never call Land here.
    if(previous!=m_flightPolicy.state())flightEntryStatus("ONBOARD_HOVER");
  }

  void flightObserveSource(uint32_t firmware,const std::vector<double>& values)
  {
    if(values.size()!=7||!std::all_of(values.begin(),values.end(),[](double x){return std::isfinite(x);})||firmware<=m_flightSourceFirmware)return;
    m_flightSourceFirmware=firmware;m_flightSourceAt=ros::Time::now();m_flightSourceValues=values;
    std::array<double,7> frame;std::copy(values.begin(),values.end(),frame.begin());
    const auto previous=m_flightPolicy.state();m_flightPolicy.source(ctbr_entry::nowNs()/1.e9,firmware,frame);
    if(previous!=m_flightPolicy.state())flightEntryStatus("ONBOARD_SOURCE");
  }

  void flightCheckEvidence()
  {
    if(m_landingEmergency.load()||m_landingGate)return;
    if(m_flightPolicy.active()&&!m_cf.scheduledTransportHealthy()){flightFault("background USB transport uncertain");return;}
    m_flightPolicy.tick(ctbr_entry::nowNs()/1.e9);
    if(m_flightPolicy.state()==ctbr_flight::State::Fault)flightFault(m_flightPolicy.reason());
  }

  bool beginBodyrate(std_srvs::Trigger::Request&,std_srvs::Trigger::Response& res)
  {
    const auto now=ros::Time::now();
    if(!m_flightLiveEnabled||m_flightPolicy.state()!=ctbr_flight::State::Idle||m_landingGate||m_landingEmergency.load()){
      res.success=false;res.message="live entry disabled or flight session already latched";return true;}
    const auto& h=m_flightHoverValues;const auto& d=m_flightSourceValues;
    if(m_landingPoseAt.isZero()||m_landingDiagAt.isZero()||m_flightHoverAt.isZero()||m_flightSourceAt.isZero()||
       (now-m_landingPoseAt).toSec()>.35||(now-m_landingDiagAt).toSec()>.35||
       (now-m_flightHoverAt).toSec()>.15||(now-m_flightSourceAt).toSec()>.15||
       h.size()!=7||d.size()!=7||m_landingZ<.35||m_landingZ>.60||
       std::abs(d[0]-m_landingZ)>.10||d[0]<.30||std::abs(d[1])>.10||std::abs(d[3])>.10||
       !(m_supervisorInfo&2)||!(m_supervisorInfo&8)||(m_supervisorInfo&(32|64|128))||
       !std::all_of(h.begin(),h.begin()+5,[](double x){return x>0;})){
      res.success=false;res.message="fresh airborne high-level hover source and motor evidence required";return true;}
    if(!m_cf.scheduledTransportHealthy()||!m_cf.scheduledMocapFresh(ctbr_entry::nowNs(),120000000ULL)){
      res.success=false;res.message="recent scheduled mocap broadcast required";return true;}
    if(!m_flightPolicy.prepare()){res.success=false;res.message="entry policy latched";return true;}
    ctbr_entry::schedulingTraceEnabled(true);
    m_bodyrateSession=true;m_bodyrateAcceptedAfter=now;
    res.success=true;res.message="guarded CTBR entry prepared; application source confirmation is pending";
    landingStatus("BODYRATE_READY");flightEntryStatus("PREPARED");return true;
  }

  void cmdBodyrateSetpoint(const mavros_msgs::AttitudeTarget::ConstPtr& msg)
  {
    if(!m_flightLiveEnabled||!m_bodyrateSession||m_landingGate||m_landingEmergency.load()||
       (!m_bodyrateAcceptedAfter.isZero()&&msg->header.stamp<m_bodyrateAcceptedAfter))return;
    flightCheckEvidence();if(m_landingGate)return;
    if(!m_cf.scheduledMocapFresh(ctbr_entry::nowNs(),120000000ULL)){flightFault("scheduled mocap stream stale");return;}
    const double age=msg->header.stamp.isZero()?1.:(ros::Time::now()-msg->header.stamp).toSec();
    const double norm=std::sqrt(msg->body_rate.x*msg->body_rate.x+msg->body_rate.y*msg->body_rate.y+msg->body_rate.z*msg->body_rate.z);
    if(msg->type_mask!=mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE||age<-.05||age>m_bodyrateCommandTimeout||
       !std::isfinite(msg->thrust)||!std::isfinite(norm)||msg->thrust<.05||
       msg->thrust>std::min(.90,m_bodyrateMaxThrust)||norm>6.){
      flightFault("invalid or stale CTBR input");return;}
    if(!m_flightPolicy.sendable())return;
    const bool first=m_flightPolicy.state()==ctbr_flight::State::Prepared;
    const uint64_t started=ctbr_entry::nowNs();
    if(first&&!m_flightPolicy.begin(started/1.e9,m_flightHoverFirmware,m_flightSourceFirmware)){
      flightFault("entry begin refused");return;}
    const uint16_t raw=uint16_t(std::lround(m_bodyrateRawMax*std::pow(msg->thrust,1./m_bodyrateThrustExponent)));
    const float roll=m_bodyrateRollSign*radToDeg(msg->body_rate.x);
    const float pitch=m_bodyratePitchSign*radToDeg(msg->body_rate.y);
    const float yaw=m_bodyrateYawSign*radToDeg(msg->body_rate.z);
    ctbr_entry::Result result;
    const bool ok=m_cf.entrySetpointsBefore(roll,pitch,yaw,raw,first,
        started+(first?ctbr_entry::first_pair_budget_ns:ctbr_entry::later_packet_budget_ns),&m_landingEmergency,result);
    m_flightLastResult=result;
    if(m_landingEmergency.load()){m_bodyrateCommandActive=false;m_bodyrateThrustUnlocked=false;m_flightPolicy.cancel();flightEntryStatus("EMERGENCY_CANCELLED");return;}
    if(m_landingGate)return;
    const std::array<double,3> requested_rate{{msg->body_rate.x,msg->body_rate.y,msg->body_rate.z}};
    if(!ok&&ctbr_flight::mayDeferUnsubmitted(m_flightPolicy.confirmed(),first,m_radioPreviouslyDeferred,result,
        ctbr_entry::nowNs(),m_radioLastAckMono,raw,m_radioLastAckRaw,requested_rate,m_radioLastAckRate,
        m_cf.scheduledMocapFresh(ctbr_entry::nowNs(),120000000ULL))){
      m_radioPreviouslyDeferred=true;++m_radioDeferredTotal;
      // No new ACK feedback, command-watchdog refresh, policy history entry,
      // re-unlock or retransmit. Firmware holds the preceding acknowledged
      // input, and MPC's feedback history describes that exact held value.
      flightEntryStatus("UPDATE_NOT_SUBMITTED_DEFERRED");return;
    }
    m_flightPolicy.radio(ctbr_entry::nowNs()/1.e9,first,result.zero_ack,result.valid_ack,result.timely,raw,
        std::max(m_flightHoverFirmware,m_flightSourceFirmware));
    if(!ok){
      // First packet must still be clean: that protects the hand-over instant.
      if(first){flightFault(result.code==ctbr_entry::UsbIn?"USB IN result uncertain":
          result.code==ctbr_entry::UsbOut?"USB OUT result uncertain":"checked CTBR transaction failed");return;}
      // Later single-packet failures are already counted by m_flightPolicy.radio().
      // Do not latch here; the policy faults only after five consecutive failures
      // or a >30% failure rate over 20 s. Background log/mocap traffic can clear
      // the transport quarantine in between and let the next packet really run.
      m_radioPreviouslyDeferred=false;return;}
    if(m_flightPolicy.state()==ctbr_flight::State::Fault){flightFault(m_flightPolicy.reason());return;}
    m_bodyrateThrustUnlocked=true;m_bodyrateCommandActive=true;m_bodyrateLastCommand=ros::Time::now();
    m_radioPreviouslyDeferred=false;m_radioLastAckMono=ctbr_entry::nowNs();m_radioLastAckRaw=raw;
    mavros_msgs::AttitudeTarget acknowledged=*msg;
    acknowledged.header.stamp=m_bodyrateLastCommand;acknowledged.header.frame_id="radio_acknowledged_ctbr_input";
    acknowledged.thrust=std::pow(double(raw)/m_bodyrateRawMax,m_bodyrateThrustExponent);
    acknowledged.body_rate.x=double(roll)/m_bodyrateRollSign/180.*M_PI;
    acknowledged.body_rate.y=double(pitch)/m_bodyratePitchSign/180.*M_PI;
    acknowledged.body_rate.z=double(yaw)/m_bodyrateYawSign/180.*M_PI;
    m_radioLastAckRate={{acknowledged.body_rate.x,acknowledged.body_rate.y,acknowledged.body_rate.z}};
    m_pubAcknowledgedBodyrate.publish(acknowledged);
    if(first)flightEntryStatus("ENTRY_RADIO_RESULT");
    flightCheckEvidence();
  }
