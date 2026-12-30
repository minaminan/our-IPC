#include "ctbr_flight_policy.h"
#include "defer_policy.h"
#include "ctbr_entry_transport.h"
#include "ros/ros.h"
#include <tf/transform_broadcaster.h>
#include <tf_conversions/tf_eigen.h>
#include <ros/callback_queue.h>

#include "crazyswarm/LogBlock.h"
#include "crazyswarm/GenericLogData.h"
#include "crazyswarm/UpdateParams.h"
#include "crazyswarm/UploadTrajectory.h"
#include "crazyswarm/NotifySetpointsStop.h"
#undef major
#undef minor
#include "crazyswarm/Hover.h"
#include "crazyswarm/Takeoff.h"
#include "crazyswarm/Land.h"
#include "crazyswarm/GoTo.h"
#include "crazyswarm/StartTrajectory.h"
#include "crazyswarm/SetGroupMask.h"
#include "crazyswarm/FullState.h"
#include "crazyswarm/Position.h"
#include "crazyswarm/VelocityWorld.h"
#include "std_srvs/Empty.h"
#include <std_srvs/Trigger.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include "geometry_msgs/Twist.h"
#include "mavros_msgs/AttitudeTarget.h"
#include "sensor_msgs/Imu.h"
#include "sensor_msgs/Temperature.h"
#include "sensor_msgs/MagneticField.h"
#include "std_msgs/Float32.h"

#include <sensor_msgs/Joy.h>
#include <sensor_msgs/PointCloud.h>

//#include <regex>
#include <thread>
#include <mutex>
#include <condition_variable>

#include <crazyflie_cpp/Crazyflie.h>

// debug test
#include <signal.h>
#include <csignal> // or C++ style alternative

// Motion Capture
#include <libmotioncapture/motioncapture.h>

// Object tracker
#include <libobjecttracker/object_tracker.h>
#include <libobjecttracker/cloudlog.hpp>

#include <fstream>
#include <future>
#include <mutex>
#include <algorithm>
#include <cmath>
#include "quatcompress.inc"
#include <cstdint>
#include <atomic>
#include <wordexp.h> // tilde expansion

/*
Threading
 * There are 2N+1 threads, where N is the number of groups (== number of unique channels)
 * The main thread uses the libmotioncapture to receive external state updates; Once a new frame comes in, the
   workers (CrazyflieGroup) are notified using a condition variable. Each CrazyflieGroup
   does the objectTracking for its own group and broadcasts the resulting mocap data.
 * One helper thread is used in the server to take care of incoming global service requests.
   Those are forwarded to the groups (using a function call, i.e. the broadcasts run in this thread).
 * Each group has two threads:
   * Mocap worker. Waits for new mocap data (using a condition variable) and does the object tracking
     and broadcasts the result.
   * Service worker: Listens to CF-based service calls (such as upload trajectory) and executes
     them. Those can be potentially long, without interfering with the mocap update.
*/

constexpr double pi() { return std::atan(1)*4; }

double degToRad(double deg) {
    return deg / 180.0 * pi();
}

double radToDeg(double rad) {
    return rad * 180.0 / pi();
}

void logWarn(const std::string& msg)
{
  ROS_WARN("%s", msg.c_str());
}

class ROSLogger : public Logger
{
public:
  ROSLogger()
    : Logger()
  {
  }

  virtual ~ROSLogger() {}

  virtual void info(const std::string& msg)
  {
    ROS_INFO("%s", msg.c_str());
  }

  virtual void warning(const std::string& msg)
  {
    ROS_WARN("%s", msg.c_str());
  }

  virtual void error(const std::string& msg)
  {
    ROS_ERROR("%s", msg.c_str());
  }
};

static ROSLogger rosLogger;

class CrazyflieROS
{
public:
  CrazyflieROS(
    const std::string& link_uri,
    const std::string& tf_prefix,
    const std::string& frame,
    const std::string& worldFrame,
    int id,
    const std::string& type,
    const std::vector<crazyswarm::LogBlock>& log_blocks,
    ros::CallbackQueue& queue)
    : m_tf_prefix(tf_prefix)
    , m_cf(
      link_uri,
      rosLogger,
      std::bind(&CrazyflieROS::onConsole, this, std::placeholders::_1))
    , m_frame(frame)
    , m_worldFrame(worldFrame)
    , m_id(id)
    , m_type(type)
    , m_serviceUpdateParams()
    , m_serviceUploadTrajectory()
    , m_serviceStartTrajectory()
    , m_serviceTakeoff()
    , m_serviceLand()
    , m_serviceGoTo()
    , m_serviceSetGroupMask()
    , m_serviceNotifySetpointsStop()
    , m_bodyrateCommandActive(false)
    , m_bodyrateThrustUnlocked(false)
    , m_logBlocks(log_blocks)
    , m_initializedPosition(false)
  {
    ros::NodeHandle nl("~");
    nl.param("enable_logging", m_enableLogging, false);
    nl.param("enable_logging_pose", m_enableLoggingPose, false);
    nl.param("enable_parameters", m_enableParameters, true);
    nl.param("force_no_cache", m_forceNoCache, false);
    nl.param("bodyrate_max_thrust", m_bodyrateMaxThrust, 1.0);
    nl.param("bodyrate_thrust_exponent", m_bodyrateThrustExponent, 2.0);
    nl.param("bodyrate_command_timeout", m_bodyrateCommandTimeout, 0.15);
    nl.param("bodyrate_roll_sign", m_bodyrateRollSign, 1.0);
    // Match cflib's legacy pitch wire conversion for IPC's FLU body rates.
    // Crazyflie::sendSetpoint() itself does not negate pitch.
    nl.param("bodyrate_pitch_sign", m_bodyratePitchSign, -1.0);
    nl.param("bodyrate_yaw_sign", m_bodyrateYawSign, -1.0);
    nl.param("bodyrate_raw_max", m_bodyrateRawMax, 60000);
    m_bodyrateMaxThrust = std::max(0.0, std::min(1.0, m_bodyrateMaxThrust));
    m_bodyrateThrustExponent = std::max(0.1, m_bodyrateThrustExponent);
    m_bodyrateCommandTimeout = std::max(0.02, m_bodyrateCommandTimeout);
    m_bodyrateRawMax = std::max(1000, std::min(60000, m_bodyrateRawMax));

    ros::NodeHandle n;
    n.setCallbackQueue(&queue);
    m_serviceUploadTrajectory = n.advertiseService(tf_prefix + "/upload_trajectory", &CrazyflieROS::uploadTrajectory, this);
    m_serviceStartTrajectory = n.advertiseService(tf_prefix + "/start_trajectory", &CrazyflieROS::startTrajectory, this);
    m_serviceTakeoff = n.advertiseService(tf_prefix + "/takeoff", &CrazyflieROS::takeoff, this);
    m_serviceLand = n.advertiseService(tf_prefix + "/land", &CrazyflieROS::land, this);
    m_serviceGoTo = n.advertiseService(tf_prefix + "/go_to", &CrazyflieROS::goTo, this);
    m_serviceSetGroupMask = n.advertiseService(tf_prefix + "/set_group_mask", &CrazyflieROS::setGroupMask, this);
    m_serviceNotifySetpointsStop = n.advertiseService(tf_prefix + "/notify_setpoints_stop", &CrazyflieROS::notifySetpointsStop, this);
    m_serviceBeginBodyrate = n.advertiseService(tf_prefix + "/begin_bodyrate", &CrazyflieROS::beginBodyrate, this);
    m_pubLandingStatus = n.advertise<std_msgs::String>(tf_prefix + "/landing_status", 10, true);
    nl.param("bodyrate_entry_live_enabled",m_flightLiveEnabled,false);
    m_pubFlightEntry=n.advertise<std_msgs::String>(tf_prefix+"/bodyrate_entry_status",10,true);
    m_pubFlightFault=n.advertise<std_msgs::String>(tf_prefix+"/bodyrate_fault",10,true);
    m_pubAcknowledgedBodyrate=n.advertise<mavros_msgs::AttitudeTarget>(tf_prefix+"/bodyrate_sent",128);
    m_pubRadioHealth=n.advertise<std_msgs::String>(tf_prefix+"/radio_schedule_status",10,true);
    m_pubProbe=n.advertise<std_msgs::String>(tf_prefix+"/zero_probe_status",30,true);
    m_serviceProbe=n.advertiseService(tf_prefix+"/start_zero_probe",&CrazyflieROS::startSinkProbe,this);
    m_serviceIsolated=n.advertiseService(tf_prefix+"/start_isolated_zero",&CrazyflieROS::startIsolatedZero,this);
    m_probeTimer=n.createTimer(ros::Duration(.02),&CrazyflieROS::sinkProbeTick,this);
    probeStatus("IDLE");
    if(!std::getenv("CTBR_ENTRY_TRACE_FILE"))throw std::runtime_error("flight entry candidate requires unique trace path");
    landingStatus("IDLE");flightEntryStatus("ENTRY_STARTED");

    m_subscribeCmdVel = n.subscribe(tf_prefix + "/cmd_vel", 1, &CrazyflieROS::cmdVelChanged, this);
    m_subscribeCmdPosition = n.subscribe(tf_prefix + "/cmd_position", 1, &CrazyflieROS::cmdPositionSetpoint, this);
    m_subscribeCmdFullState = n.subscribe(tf_prefix + "/cmd_full_state", 1, &CrazyflieROS::cmdFullStateSetpoint, this);
    m_subscribeCmdVelocityWorld = n.subscribe(tf_prefix + "/cmd_velocity_world", 1, &CrazyflieROS::cmdVelocityWorldSetpoint, this);
    m_subscribeCmdBodyrate = n.subscribe(tf_prefix + "/cmd_bodyrate", 1, &CrazyflieROS::cmdBodyrateSetpoint, this);
    m_poseTimer=n.createWallTimer(ros::WallDuration(.01),&CrazyflieROS::sendCachedPose,this);
    m_bodyrateWatchdogTimer = n.createTimer(
      ros::Duration(0.02), &CrazyflieROS::bodyrateWatchdogCallback, this);
    m_subscribeCmdStop = n.subscribe(m_tf_prefix + "/cmd_stop", 1, &CrazyflieROS::cmdStop, this);

    // New Velocity command type (Hover)
    m_subscribeCmdHover=n.subscribe(m_tf_prefix+"/cmd_hover",1,&CrazyflieROS::cmdHoverSetpoint, this);

    if (m_enableLogging) {
      m_logFile.open("logcf" + std::to_string(id) + ".csv");
      m_logFile << "time,";
      for (auto& logBlock : m_logBlocks) {
        m_pubLogDataGeneric.push_back(n.advertise<crazyswarm::GenericLogData>(tf_prefix + "/" + logBlock.topic_name, 10));
        for (const auto& variableName : logBlock.variables) {
          m_logFile << variableName << ",";
        }
      }
      m_logFile << std::endl;

      if (m_enableLoggingPose) {
        m_pubPose = n.advertise<geometry_msgs::PoseStamped>(m_tf_prefix + "/pose", 10);
      }
    }

    // m_subscribeJoy = n.subscribe("/joy", 1, &CrazyflieROS::joyChanged, this);
  }

  ~CrazyflieROS()
  {
    m_logBlocks.clear();
    m_logBlocksGeneric.clear();
    // m_cf.trySysOff();
    m_logFile.close();
  }

  const std::string& frame() const {
    return m_frame;
  }

  const int id() const {
    return m_id;
  }

  const std::string& type() const {
    return m_type;
  }

  void sendPing() {
    m_cf.scheduledPingBefore(ctbr_entry::nowNs()+10000000ULL);
  }

  void cacheExternalPose(const std::vector<CrazyflieBroadcaster::externalPose>& data,bool position_only)
  {
    if(data.size()!=1||data[0].id!=m_id)return;
    const auto& value=data[0];
    const double values[]={value.x,value.y,value.z,value.qx,value.qy,value.qz,value.qw};
    if(!std::all_of(std::begin(values),std::end(values),[](double x){return std::isfinite(x);})||
       std::abs(value.x)>32.||std::abs(value.y)>32.||std::abs(value.z)>32.)return;
    std::array<uint8_t,32> bytes{};uint32_t length=0;
    if(position_only){
      crtpExternalPositionPacked packet;packet.positions[0].id=value.id;
      packet.positions[0].x=value.x*1000;packet.positions[0].y=value.y*1000;packet.positions[0].z=value.z*1000;
      length=8;std::memcpy(bytes.data(),&packet,length);
    }else{
      crtpExternalPosePacked packet;packet.poses[0].id=value.id;
      packet.poses[0].x=value.x*1000;packet.poses[0].y=value.y*1000;packet.poses[0].z=value.z*1000;
      float quaternion[4]={value.qx,value.qy,value.qz,value.qw};packet.poses[0].quat=quatcompress(quaternion);
      length=13;std::memcpy(bytes.data(),&packet,length);
    }
    std::lock_guard<std::mutex> lock(m_poseCacheMutex);
    m_poseCache=bytes;m_poseCacheLength=length;m_poseCacheAtNs=ctbr_entry::nowNs();
  }

  void sendCachedPose(const ros::WallTimerEvent&)
  {
    std::array<uint8_t,32> packet{};uint32_t length=0;uint64_t at=0;
    {
      std::lock_guard<std::mutex> lock(m_poseCacheMutex);
      packet=m_poseCache;length=m_poseCacheLength;at=m_poseCacheAtNs;
    }
    const uint64_t now=ctbr_entry::nowNs();
    if(!at||!length||now<at||now-at>=120000000ULL||m_landingEmergency.load())return;
    m_cf.scheduledMocapPacketBefore(packet.data(),length,now+10000000ULL);
  }

  void cancelLandingForEmergency() { m_landingEmergency.store(true); }

  // void joyChanged(
  //       const sensor_msgs::Joy::ConstPtr& msg)
  // {
  //   static bool lastState = false;
  //   // static float x = 0.0;
  //   // static float y = 0.0;
  //   // static float z = 1.0;
  //   // static float yaw = 0;
  //   // bool changed = false;

  //   // float dx = msg->axes[4];
  //   // if (fabs(dx) > 0.1) {
  //   //   x += dx * 0.01;
  //   //   changed = true;
  //   // }
  //   // float dy = msg->axes[3];
  //   // if (fabs(dy) > 0.1) {
  //   //   y += dy * 0.01;
  //   //   changed = true;
  //   // }
  //   // float dz = msg->axes[1];
  //   // if (fabs(dz) > 0.1) {
  //   //   z += dz * 0.01;
  //   //   changed = true;
  //   // }
  //   // float dyaw = msg->axes[0];
  //   // if (fabs(dyaw) > 0.1) {
  //   //   yaw += dyaw * 1.0;
  //   //   changed = true;
  //   // }

  //   // if (changed) {
  //   //   ROS_INFO("[%f, %f, %f, %f]", x, y, z, yaw);
  //   //   m_cf.trajectoryHover(x, y, z, yaw);
  //   // }

  //   if (msg->buttons[4] && !lastState) {
  //     ROS_INFO("hover!");
  //     m_cf.trajectoryHover(0, 0, 1.0, 0, 2.0);
  //   }
  //   lastState = msg->buttons[4];
  // }

public:

  template<class T, class U>
  void updateParam(uint16_t id, const std::string& ros_param) {
      U value;
      ros::param::get(ros_param, value);
      m_cf.addSetParam<T>(id, (T)value);
  }

  bool updateParams(
    crazyswarm::UpdateParams::Request& req,
    crazyswarm::UpdateParams::Response& res)
  {
    ROS_INFO("[%s] Update parameters", m_frame.c_str());
    m_cf.startSetParamRequest();
    for (auto&& p : req.params) {
      std::string ros_param = "/" + m_tf_prefix + "/" + p;
      size_t pos = p.find("/");
      std::string group(p.begin(), p.begin() + pos);
      std::string name(p.begin() + pos + 1, p.end());

      auto entry = m_cf.getParamTocEntry(group, name);
      if (entry)
      {
        switch (entry->type) {
          case Crazyflie::ParamTypeUint8:
            updateParam<uint8_t, int>(entry->id, ros_param);
            break;
          case Crazyflie::ParamTypeInt8:
            updateParam<int8_t, int>(entry->id, ros_param);
            break;
          case Crazyflie::ParamTypeUint16:
            updateParam<uint16_t, int>(entry->id, ros_param);
            break;
          case Crazyflie::ParamTypeInt16:
            updateParam<int16_t, int>(entry->id, ros_param);
            break;
          case Crazyflie::ParamTypeUint32:
            updateParam<uint32_t, int>(entry->id, ros_param);
            break;
          case Crazyflie::ParamTypeInt32:
            updateParam<int32_t, int>(entry->id, ros_param);
            break;
          case Crazyflie::ParamTypeFloat:
            updateParam<float, float>(entry->id, ros_param);
            break;
        }
      }
      else {
        ROS_ERROR("Could not find param %s/%s", group.c_str(), name.c_str());
      }
    }
    m_cf.setRequestedParams();
    return true;
  }


  bool uploadTrajectory(
    crazyswarm::UploadTrajectory::Request& req,
    crazyswarm::UploadTrajectory::Response& res)
  {
    ROS_INFO("[%s] Upload trajectory", m_frame.c_str());

    std::vector<Crazyflie::poly4d> pieces(req.pieces.size());
    for (size_t i = 0; i < pieces.size(); ++i) {
      if (   req.pieces[i].poly_x.size() != 8
          || req.pieces[i].poly_y.size() != 8
          || req.pieces[i].poly_z.size() != 8
          || req.pieces[i].poly_yaw.size() != 8) {
        ROS_FATAL("Wrong number of pieces!");
        return false;
      }
      pieces[i].duration = req.pieces[i].duration.toSec();
      for (size_t j = 0; j < 8; ++j) {
        pieces[i].p[0][j] = req.pieces[i].poly_x[j];
        pieces[i].p[1][j] = req.pieces[i].poly_y[j];
        pieces[i].p[2][j] = req.pieces[i].poly_z[j];
        pieces[i].p[3][j] = req.pieces[i].poly_yaw[j];
      }
    }
    m_cf.uploadTrajectory(req.trajectoryId, req.pieceOffset, pieces);

    ROS_INFO("[%s] Uploaded trajectory", m_frame.c_str());


    return true;
  }

  bool startTrajectory(
    crazyswarm::StartTrajectory::Request& req,
    crazyswarm::StartTrajectory::Response& res)
  { return false; /* No broadcast/translation bypass. */ }

  bool notifySetpointsStop(
    crazyswarm::NotifySetpointsStop::Request& req,
    crazyswarm::NotifySetpointsStop::Response& res)
  {
    if(!m_flightLiveEnabled||m_bodyrateSession||m_landingGate||m_landingEmergency.load())return false;
    ROS_INFO_NAMED(m_tf_prefix, "NotifySetpointsStop requested");
    m_bodyrateCommandActive = false;
    m_bodyrateThrustUnlocked = false;
    m_cf.notifySetpointsStop(req.remainValidMillisecs);
    return true;
  }

  

  bool takeoff(
    crazyswarm::Takeoff::Request& req,
    crazyswarm::Takeoff::Response& res)
  {
    if(!m_flightLiveEnabled || m_bodyrateSession)return false;
    if (m_landingGate || m_landingEmergency.load()) {
      ROS_ERROR("[%s] takeoff blocked by landing latch; restart before next flight", m_frame.c_str());
      return false;
    }
    ROS_INFO("[%s] Takeoff", m_frame.c_str());

    m_cf.takeoff(req.height, req.duration.toSec(), req.groupMask);

    return true;
  }

  bool land(
    crazyswarm::Land::Request& req,
    crazyswarm::Land::Response& res)
  {
    ROS_INFO("[%s] Land", m_frame.c_str());
    if(!m_flightLiveEnabled || m_landingEmergency.load())return false;

    if (m_bodyrateSession) return flightGuardedLand(req);

    m_cf.land(req.height, req.duration.toSec(), req.groupMask);
    landingStatus("HIGH_LEVEL_DIRECT_SENT");

    return true;
  }

  bool goTo(
    crazyswarm::GoTo::Request& req,
    crazyswarm::GoTo::Response& res)
  { return false; /* No broadcast/translation bypass. */ }

  bool setGroupMask(
    crazyswarm::SetGroupMask::Request& req,
    crazyswarm::SetGroupMask::Response& res)
  {
    ROS_INFO("[%s] Set Group Mask", m_frame.c_str());

    m_cf.setGroupMask(req.groupMask);

    return true;
  }

  void cmdVelChanged(
    const geometry_msgs::Twist::ConstPtr& msg)
  { return; /* Dedicated CTBR adapter: no alternate low-level producer. */ }

    

  

  

  

  

  

  

  


  void cmdPositionSetpoint(
    const crazyswarm::Position::ConstPtr& msg)
  { return; /* Dedicated CTBR adapter: no alternate low-level producer. */ }

  void cmdFullStateSetpoint(
    const crazyswarm::FullState::ConstPtr& msg)
  { return; /* Dedicated CTBR adapter: no alternate low-level producer. */ }

  void cmdHoverSetpoint(const crazyswarm::Hover::ConstPtr& msg){ return; /* Dedicated CTBR adapter: no alternate low-level producer. */ }
  void cmdVelocityWorldSetpoint(
    const crazyswarm::VelocityWorld::ConstPtr& msg)
  { return; /* Dedicated CTBR adapter: no alternate low-level producer. */ }

  void cmdStop(
    const std_msgs::Empty::ConstPtr& msg)
  {
    ctbr_entry::schedulingTraceEnabled(false);
    m_flightPolicy.stop();m_landingGate=true;m_bodyrateThrustUnlocked=false;flightEntryStatus("EXPLICIT_STOP");
    m_landingFallback = false;
    m_landingWatching = false;
    m_landingEvidenceSamples = 0;
    m_bodyrateCommandActive = false;
    landingStatus("STOP_SENT");
     //ROS_INFO("got a stop setpoint");
    // if (!m_isEmergency) {
      m_cf.sendStop();
      // m_sentSetpoint = true;
      //ROS_INFO("set a stop setpoint");
    // }
  }

  void run(
    ros::CallbackQueue& queue)
  {
    // m_cf.reboot();
    // m_cf.syson();
    // std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    auto start = std::chrono::system_clock::now();

    std::function<void(float)> cb_lq = std::bind(&CrazyflieROS::onLinkQuality, this, std::placeholders::_1);
    m_cf.setLinkQualityCallback(cb_lq);

    m_cf.logReset();

    int numParams = 0;
    if (m_enableParameters)
    {
      ROS_INFO("[%s] Requesting parameters...", m_frame.c_str());
      m_cf.requestParamToc(m_forceNoCache);
      for (auto iter = m_cf.paramsBegin(); iter != m_cf.paramsEnd(); ++iter) {
        auto entry = *iter;
        std::string paramName = "/" + m_tf_prefix + "/" + entry.group + "/" + entry.name;
        switch (entry.type) {
          case Crazyflie::ParamTypeUint8:
            ros::param::set(paramName, m_cf.getParam<uint8_t>(entry.id));
            break;
          case Crazyflie::ParamTypeInt8:
            ros::param::set(paramName, m_cf.getParam<int8_t>(entry.id));
            break;
          case Crazyflie::ParamTypeUint16:
            ros::param::set(paramName, m_cf.getParam<uint16_t>(entry.id));
            break;
          case Crazyflie::ParamTypeInt16:
            ros::param::set(paramName, m_cf.getParam<int16_t>(entry.id));
            break;
          case Crazyflie::ParamTypeUint32:
            ros::param::set(paramName, (int)m_cf.getParam<uint32_t>(entry.id));
            break;
          case Crazyflie::ParamTypeInt32:
            ros::param::set(paramName, m_cf.getParam<int32_t>(entry.id));
            break;
          case Crazyflie::ParamTypeFloat:
            ros::param::set(paramName, m_cf.getParam<float>(entry.id));
            break;
        }
        ++numParams;
      }
      ros::NodeHandle n;
      n.setCallbackQueue(&queue);
      m_serviceUpdateParams = n.advertiseService(m_tf_prefix + "/update_params", &CrazyflieROS::updateParams, this);
    }
    auto end1 = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsedSeconds1 = end1-start;
    ROS_INFO("[%s] reqParamTOC: %f s (%d params)", m_frame.c_str(), elapsedSeconds1.count(), numParams);

    // Logging
    if (m_enableLogging) {
      ROS_INFO("[%s] Requesting logging variables...", m_frame.c_str());
      m_cf.requestLogToc(m_forceNoCache);
      auto end2 = std::chrono::system_clock::now();
      std::chrono::duration<double> elapsedSeconds2 = end2-end1;
      ROS_INFO("[%s] reqLogTOC: %f s", m_frame.c_str(), elapsedSeconds2.count());

      m_logBlocksGeneric.resize(m_logBlocks.size());
      // custom log blocks
      size_t i = 0;
      for (auto& logBlock : m_logBlocks)
      {
        std::function<void(uint32_t, std::vector<double>*, void* userData)> cb =
          std::bind(
            &CrazyflieROS::onLogCustom,
            this,
            std::placeholders::_1,
            std::placeholders::_2,
            std::placeholders::_3);

        m_logBlocksGeneric[i].reset(new LogBlockGeneric(
          &m_cf,
          logBlock.variables,
          (void*)&m_pubLogDataGeneric[i],
          cb));
        m_logBlocksGeneric[i]->start(logBlock.frequency / 10);
        ++i;
      }
      auto end3 = std::chrono::system_clock::now();
      std::chrono::duration<double> elapsedSeconds3 = end3-end2;
      ROS_INFO("[%s] logBlocks: %f s", m_frame.c_str(), elapsedSeconds1.count());

      if (m_enableLoggingPose) {
        std::function<void(uint32_t, logPose*)> cb = std::bind(&CrazyflieROS::onPoseData, this, std::placeholders::_1, std::placeholders::_2);

        m_logBlockPose.reset(new LogBlock<logPose>(
          &m_cf,{
            {"stateEstimate", "x"},
            {"stateEstimate", "y"},
            {"stateEstimate", "z"},
            {"stateEstimateZ", "quat"}
          }, cb));
        m_logBlockPose->start(10); // 100ms
      }
    }

    ROS_INFO("Requesting memories...");
    m_cf.requestMemoryToc();

    auto end = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsedSeconds = end-start;
    ROS_INFO("[%s] Ready. Elapsed: %f s", m_frame.c_str(), elapsedSeconds.count());
  }

  const Crazyflie::ParamTocEntry* getParamTocEntry(
    const std::string& group,
    const std::string& name) const
  {
    return m_cf.getParamTocEntry(group, name);
  }

  void initializePositionIfNeeded(float x, float y, float z)
  {
    if (m_initializedPosition) {
      return;
    }

    m_cf.startSetParamRequest();
    auto entry = m_cf.getParamTocEntry("kalman", "initialX");
    m_cf.addSetParam(entry->id, x);
    entry = m_cf.getParamTocEntry("kalman", "initialY");
    m_cf.addSetParam(entry->id, y);
    entry = m_cf.getParamTocEntry("kalman", "initialZ");
    m_cf.addSetParam(entry->id, z);
    m_cf.setRequestedParams();

    entry = m_cf.getParamTocEntry("kalman", "resetEstimation");
    m_cf.setParam<uint8_t>(entry->id, 1);

    // kalmanUSC might not be part of the firmware
    entry = m_cf.getParamTocEntry("kalmanUSC", "resetEstimation");
    if (entry) {
      m_cf.startSetParamRequest();
      entry = m_cf.getParamTocEntry("kalmanUSC", "initialX");
      m_cf.addSetParam(entry->id, x);
      entry = m_cf.getParamTocEntry("kalmanUSC", "initialY");
      m_cf.addSetParam(entry->id, y);
      entry = m_cf.getParamTocEntry("kalmanUSC", "initialZ");
      m_cf.addSetParam(entry->id, z);
      m_cf.setRequestedParams();

      entry = m_cf.getParamTocEntry("kalmanUSC", "resetEstimation");
      m_cf.setParam<uint8_t>(entry->id, 1);
    }

    m_initializedPosition = true;
  }

private:
  void landingStatus(const std::string& stage)
  {
    std_msgs::String msg;
    msg.data = stage;
    m_pubLandingStatus.publish(msg);
    ROS_WARN("[%s] landing_stage=%s ros_time=%.6f bodyrate_active=%d gate=%d",
             m_frame.c_str(), stage.c_str(), ros::Time::now().toSec(),
             m_bodyrateCommandActive, m_landingGate);
  }

  void landingFallback(const std::string& reason)
  {
    m_landingWatching = false;
    if (m_landingEmergency.load()) {
      m_landingFallback = false;
      return;
    }
    if (m_supervisorInfo & 0x40) {
      m_landingFallback = false;
      landingStatus("SUPERVISOR_LOCKED");
      return;
    }
    // Retain a bounded position reference using the onboard position PID.
    // This deliberately preempts/cancels any uncertain HL outcome.
    m_landingFallback = true;
    m_cf.sendPositionSetpoint(m_landingHoldX, m_landingHoldY, m_landingHoldZ, m_landingHoldYaw);
    ROS_ERROR("[%s] landing fallback: %s; position hold retained, retry bridge land",
              m_frame.c_str(), reason.c_str());
    landingStatus("FALLBACK_POSITION_HOLD");
  }

  bool landAfterBodyrate(const crazyswarm::Land::Request& req)
  {
    if (m_landingEmergency.load()) return false;
    const ros::Time now = ros::Time::now();
    if (!std::isfinite(req.height) || !std::isfinite(req.duration.toSec()) ||
        req.height < 0 || req.duration.toSec() <= 0 || req.groupMask != 0) return false;
    // This callback and all setpoint callbacks run on the same service queue.
    // Latch before the first packet: even queued late messages are rejected.
    m_landingGate = true;
    m_bodyrateCommandActive = false;
    m_bodyrateThrustUnlocked = false;
    m_landingFallback = false;
    m_landingWatching = false;
    m_landingEvidenceSamples = 0;
    m_landingHoldX = m_landingX;
    m_landingHoldY = m_landingY;
    m_landingHoldZ = m_landingZ;
    m_landingHoldYaw = m_landingYaw;
    landingStatus("PREPARING_HIGH_LEVEL");
    if (m_landingDiagAt.isZero() || m_landingPoseAt.isZero() ||
        (now - m_landingDiagAt).toSec() > 0.35 || (now - m_landingPoseAt).toSec() > 0.35 ||
        !(m_supervisorInfo & 0x08) || (m_supervisorInfo & 0x40)) {
      // begin_bodyrate required a valid pose, so a session always has a last
      // known hold reference. Do not descend using stale telemetry.
      landingFallback("fresh landing_diag/log1 and supervisor.canFly required; using last known hold");
      return false;
    }
    try {
      // Replace fixed body rates with an onboard hold, then arm the landing
      // trajectory while LOW priority still owns the setpoint. Finally relax
      // priority. No stopped HL planner can publish a null setpoint between
      // notify and Land, and no late legacy packet can cancel the trajectory.
      m_cf.sendPositionSetpointBounded(m_landingHoldX, m_landingHoldY, m_landingHoldZ, m_landingHoldYaw, 0.10f);
      const int result = m_cf.landWithAck(req.height, req.duration.toSec(), req.groupMask);
      if (m_landingEmergency.load()) return false;
      ROS_WARN("[%s] LAND_2 firmware_result=%d height=%.3f duration=%.3f",
               m_frame.c_str(), result, req.height, req.duration.toSec());
      // 1 is plan_land's idempotent 'already landing' response after a retry.
      if (result != 0 && result != 1) {
        landingFallback("firmware rejected LAND_2 result=" + std::to_string(result));
        return false;
      }
      m_cf.notifySetpointsStopBounded(0, 0.15f);
      if (m_landingEmergency.load()) return false;
      m_landingStartedAt = ros::Time::now();
      m_landingStartCfTime = m_landingDiagCfTime;
      m_landingEvidenceSamples = 0;
      m_landingWatching = true;
      landingStatus("WAITING_FOR_ONBOARD_TARGET");
      return true;
    } catch (const std::exception& e) {
      landingFallback(e.what());
      return false;
    }
  }

  void publishRadioHealth()
  {
    const uint64_t now=ctbr_entry::nowNs();if(now-m_radioHealthPublishedAt<100000000ULL)return;m_radioHealthPublishedAt=now;
    std_msgs::String msg;std::ostringstream out;
    out<<"{\"transport_healthy\":"<<(m_cf.scheduledTransportHealthy()?"true":"false")
       <<",\"mocap_fresh\":"<<(m_cf.scheduledMocapFresh(now,kMocapFreshWindowNs)?"true":"false")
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
    if(m_flightPolicy.active()){
      // One checked-CTBR USB IN timeout also quarantines the whole radio owner,
      // so scheduledTransportHealthy() drops for the ~10-20 ms it takes a log
      // ping to resynchronise. Faulting on that instant is the same
      // all-or-nothing model v23 removed from the packet path. Require the
      // quarantine to outlive a short grace window; a link that is really gone
      // keeps the flag set past the window, and the policy's five-consecutive
      // rule fires even earlier.
      if(!m_cf.scheduledTransportHealthy()){
        const uint64_t now=ctbr_entry::nowNs();
        if(!m_transportUncertainSinceNs){
          m_transportUncertainSinceNs=now;flightEntryStatus("TRANSPORT_UNCERTAIN_OBSERVED");
        }else if(now-m_transportUncertainSinceNs>=kTransportUncertainGraceNs){
          flightFault("background USB transport uncertain");return;}
      }else m_transportUncertainSinceNs=0;
    }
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
    if(!m_cf.scheduledTransportHealthy()||!m_cf.scheduledMocapFresh(ctbr_entry::nowNs(),kMocapFreshWindowNs)){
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
    const uint64_t mocapNow=ctbr_entry::nowNs();
    if(!m_cf.scheduledMocapFresh(mocapNow,kMocapFreshWindowNs)){flightFault("scheduled mocap stream stale");return;}
    // Direct evidence that the relaxation kept this sortie alive: the first
    // command the old 120 ms window would have rejected.
    if(!m_mocapStaleToleratedReported&&!m_cf.scheduledMocapFresh(mocapNow,120000000ULL)){
      m_mocapStaleToleratedReported=true;flightEntryStatus("MOCAP_STALE_TOLERATED");}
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
        m_cf.scheduledMocapFresh(ctbr_entry::nowNs(),kMocapFreshWindowNs))){
      m_radioPreviouslyDeferred=true;++m_radioDeferredTotal;
      // No new ACK feedback, command-watchdog refresh, policy history entry,
      // re-unlock or retransmit. Firmware holds the preceding acknowledged
      // input, and MPC's feedback history describes that exact held value.
      flightEntryStatus("UPDATE_NOT_SUBMITTED_DEFERRED");return;
    }
    m_flightPolicy.radio(ctbr_entry::nowNs()/1.e9,first,result.zero_ack,result.valid_ack,result.timely,raw,
        std::max(m_flightHoverFirmware,m_flightSourceFirmware));
    if(!ok){
      // The hand-over instant still has to be clean: the first checked packet
      // is what proves the radio link owns the aircraft.
      if(first){flightFault(result.code==ctbr_entry::UsbIn?"USB IN result uncertain":
          result.code==ctbr_entry::UsbOut?"USB OUT result uncertain":"checked CTBR transaction failed");return;}
      // Later single-packet failures were already booked by m_flightPolicy.radio()
      // above. Latch nothing here: the policy faults only after five consecutive
      // failures or a >30% failure rate over 20 s, which is the whole point of the
      // tolerant policy. Background log/mocap traffic can clear the transport
      // quarantine in between and let the next packet really run.
      m_radioPreviouslyDeferred=false;flightEntryStatus("LATE_PACKET_FAILURE_TOLERATED");return;}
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

  bool startIsolatedZero(std_srvs::Trigger::Request&,std_srvs::Trigger::Response& res) {
    if(m_isolatedZero || !probeGroundReady()){res.success=false;res.message="fresh stationary DISARMED ground state required";return true;}
    for(auto& block:m_logBlocksGeneric) if(block) block->stop();
    m_isolatedZero=true;m_isolatedDone=false;m_probeStart=ctbr_entry::nowNs();
    ctbr_entry::traceState("ZERO_ISOLATED_PREPARED",0);probeStatus("ISOLATED_PREPARED");
    res.success=true;res.message="log blocks stopped; one zero control transaction after 1 s";return true;
  }

  bool probeGroundReady() const {
    const auto now=ros::Time::now();const auto& h=m_flightHoverValues;const auto& d=m_flightSourceValues;
    return !m_flightLiveEnabled && h.size()==7 && d.size()==7 && !m_flightHoverAt.isZero() && !m_flightSourceAt.isZero()
      && (now-m_flightHoverAt).toSec()<=.35 && (now-m_flightSourceAt).toSec()<=.35
      && (m_supervisorInfo&1) && !(m_supervisorInfo&(2|4|8|16|32|64|128))
      && std::all_of(h.begin(),h.begin()+5,[](double x){return x==0;}) && d[4]==0
      && std::isfinite(d[2]) && d[2]>=-.1 && d[2]<=.25;
  }

  void probeStatus(const char* phase) {
    std_msgs::String message;std::ostringstream text;
    text<<"{\"phase\":\""<<phase<<"\",\"calls\":"<<m_probeCalls<<",\"failed_calls\":"<<m_probeFailed
        <<",\"last_code\":"<<m_probeLastCode<<",\"load_done\":"<<(m_probeLoadDone?"true":"false")
        <<",\"aborted\":"<<(m_probeAborted?"true":"false")<<",\"command_port\":3,\"command_channel\":0"
        <<",\"packet_bytes\":15,\"requested_rate_hz\":50,\"arm_called\":false,\"nonzero_control_sent\":false}";
    message.data=text.str();m_pubProbe.publish(message);
  }

  bool startSinkProbe(std_srvs::Trigger::Request&,std_srvs::Trigger::Response& res) {
    if(m_probeStarted || !probeGroundReady()) {res.success=false;res.message="one stationary DISARMED trial only; fresh zero-motor telemetry required";return true;}
    m_probeStarted=true;m_probeStart=ctbr_entry::nowNs();
    ctbr_entry::traceState("ZERO_BASELINE_BEFORE",0);probeStatus("BASELINE_BEFORE");
    res.success=true;res.message="10 s baseline, up to 10 s 15-byte all-zero legacy control load, then baseline; no CTBR or ARM";return true;
  }

  void sinkProbeTick(const ros::TimerEvent&) {
    if(m_isolatedZero){
      if(m_isolatedDone || ctbr_entry::nowNs()-m_probeStart<1000000000ULL)return;
      ctbr_entry::Result result;const uint64_t now=ctbr_entry::nowNs();
      const bool ok=m_cf.entrySetpointsBefore(0,0,0,0,false,now+ctbr_entry::later_packet_budget_ns,&m_landingEmergency,result);
      m_probeCalls=1;m_probeFailed=ok?0:1;m_probeLastCode=result.code;m_isolatedDone=true;
      ctbr_entry::traceState(ok?"ZERO_ISOLATED_ACK":"ZERO_ISOLATED_FAILED",0);probeStatus(ok?"ISOLATED_ACK":"ISOLATED_FAILED");return;
    }
    if(!m_probeStarted)return;
    const uint64_t now=ctbr_entry::nowNs(),elapsed=now-m_probeStart;
    if(elapsed<10000000000ULL)return;
    if(elapsed>=20000000000ULL || m_probeAborted) {
      if(!m_probeAfter){m_probeAfter=true;m_probeLoadDone=!m_probeAborted;
        ctbr_entry::schedulingTraceEnabled(false);ctbr_entry::traceState("ZERO_BASELINE_AFTER",0);probeStatus("BASELINE_AFTER");}
      if(elapsed>=30000000000ULL && !m_probeDone){m_probeDone=true;ctbr_entry::traceState("ZERO_DONE",0);probeStatus("DONE");}
      return;
    }
    if(!probeGroundReady()) {m_probeAborted=true;m_probeLastCode=-1;probeStatus("ABORTED_GROUND_GATE");return;}
    if(!m_probeLoadStarted){m_probeLoadStarted=true;ctbr_entry::schedulingTraceEnabled(true);
      ctbr_entry::traceState("ZERO_LOAD_STARTED",0);probeStatus("LOAD");}
    ctbr_entry::Result result;
    const bool ok=m_cf.entrySetpointsBefore(0,0,0,uint16_t(0),false,now+ctbr_entry::later_packet_budget_ns,&m_landingEmergency,result);
    ++m_probeCalls;m_probeLastCode=result.code;
    if(!ok){++m_probeFailed;m_probeAborted=true;ctbr_entry::traceState("ZERO_LOAD_ABORTED",0);probeStatus("ABORTED_TX");}
    else if(m_probeCalls%25==0)probeStatus("LOAD");
  }


  void sendBodyrateZero()
  {
    m_cf.sendSetpoint(0.0f, 0.0f, 0.0f, 0);
    m_bodyrateCommandActive = false;
  }

  void bodyrateWatchdogCallback(const ros::TimerEvent&)
  {
    publishRadioHealth();
    flightCheckEvidence();
    if (m_landingEmergency.load()) return;
    if (m_landingGate) {
      if (m_supervisorInfo & 0x40) {
        if (m_landingWatching || m_landingFallback) landingStatus("SUPERVISOR_LOCKED");
        m_landingWatching = m_landingFallback = false;
      }
      if (m_landingWatching && (ros::Time::now() - m_landingStartedAt).toSec() > 0.45)
        landingFallback("no fresh onboard descending target after 0.45 s");
      if (m_landingFallback)
        m_cf.sendPositionSetpoint(m_landingHoldX, m_landingHoldY, m_landingHoldZ, m_landingHoldYaw);
      return;  // The legacy watchdog must not inject zero thrust after landing.
    }
    if (m_bodyrateCommandActive &&
        (ros::Time::now() - m_bodyrateLastCommand).toSec() > m_bodyrateCommandTimeout) {
      ROS_WARN_THROTTLE(1.0, "[%s] bodyrate command timeout; requesting guarded Land", m_frame.c_str());
      flightFault("bodyrate command watchdog expired");
    }
  }

  struct logPose {
    float x;
    float y;
    float z;
    int32_t quatCompressed;
  } __attribute__((packed));

private:

  void onLinkQuality(float linkQuality) {
      if (linkQuality < 0.7) {
        ROS_WARN("[%s] Link Quality low (%f)", m_frame.c_str(), linkQuality);
      }
  }

  void onConsole(const char* msg) {
    m_messageBuffer += msg;
    size_t pos = m_messageBuffer.find('\n');
    if (pos != std::string::npos) {
      m_messageBuffer[pos] = 0;
      ROS_INFO("[%s] %s", m_frame.c_str(), m_messageBuffer.c_str());
      m_messageBuffer.erase(0, pos+1);
    }
  }

  void onPoseData(uint32_t time_in_ms, logPose* data) {
    if (m_enableLoggingPose) {
      geometry_msgs::PoseStamped msg;
      msg.header.stamp = ros::Time::now();
      msg.header.frame_id = "world";

      msg.pose.position.x = data->x;
      msg.pose.position.y = data->y;
      msg.pose.position.z = data->z;

      float q[4];
      quatdecompress(data->quatCompressed, q);
      msg.pose.orientation.x = q[0];
      msg.pose.orientation.y = q[1];
      msg.pose.orientation.z = q[2];
      msg.pose.orientation.w = q[3];

      m_pubPose.publish(msg);


      tf::Transform tftransform;
      tftransform.setOrigin(tf::Vector3(data->x, data->y, data->z));
      tftransform.setRotation(tf::Quaternion(q[0], q[1], q[2], q[3]));
      m_br.sendTransform(tf::StampedTransform(tftransform, ros::Time::now(), "world", frame()));
    }
  }

  void recordLandingDiagnostic(uint32_t time_in_ms, const std::vector<double>& values)
  {
    if (values.size() != 7 || !std::all_of(values.begin(), values.end(),
        [](double v) { return std::isfinite(v); })) return;
    if (time_in_ms <= m_landingDiagCfTime) return;
    m_landingDiagAt = ros::Time::now();
    m_landingDiagCfTime = time_in_ms;
    m_supervisorInfo = static_cast<uint16_t>(values[5]);
    m_landingYaw = values[6];
    if (m_landingWatching && time_in_ms > m_landingStartCfTime) {
      // Official 2026.04 supervisor.info: bit 8 = active HL trajectory,
      // bit 9 = finished, bit 10 = disabled. Slow seventh-order descent starts
      // below 1 mm; requiring that drop within 0.45 s rejected a valid flight.
      const bool active = (m_supervisorInfo & 0x0100) && !(m_supervisorInfo & 0x0600);
      const bool descending = active && values[0] <= m_landingHoldZ + 0.05 &&
          values[0] > -0.05 && values[1] < -0.0001 && values[4] > 0 &&
          (m_supervisorInfo & 0x08) && !(m_supervisorInfo & 0x40);
      m_landingEvidenceSamples = descending ? m_landingEvidenceSamples + 1 : 0;
      if (m_landingEvidenceSamples >= 2) {
        m_landingWatching = false;
        landingStatus("HIGH_LEVEL_CONFIRMED");
      }
    }
  }

  void onLogCustom(uint32_t time_in_ms, std::vector<double>* values, void* userData) {

    ros::Publisher* pub = reinterpret_cast<ros::Publisher*>(userData);
    if(pub->getTopic()=="/"+m_tf_prefix+"/hover")flightObserveHover(time_in_ms,*values);

    if (pub->getTopic() == "/" + m_tf_prefix + "/log1" && values->size() >= 3 &&
        std::isfinite((*values)[0]) && std::isfinite((*values)[1]) && std::isfinite((*values)[2]) &&
        std::abs((*values)[0]) < 10 && std::abs((*values)[1]) < 10 &&
        (*values)[2] > -0.10 && (*values)[2] < 5.0) {
      m_landingX = (*values)[0]; m_landingY = (*values)[1]; m_landingZ = (*values)[2];
      m_landingPoseAt = ros::Time::now();
    }
    // [target z, target vz, actual z, actual vz, thrust, supervisor.info, yaw]
    if (pub->getTopic() == "/" + m_tf_prefix + "/landing_diag")
      {recordLandingDiagnostic(time_in_ms, *values);flightObserveSource(time_in_ms,*values);}

    crazyswarm::GenericLogData msg;
    msg.header.stamp = ros::Time(time_in_ms/1000.0);
    msg.values = *values;

    m_logFile << time_in_ms / 1000.0 << ",";
    for (const auto& value : *values) {
      m_logFile << value << ",";
    }
    m_logFile << std::endl;

    pub->publish(msg);
  }

private:
  std::string m_tf_prefix;
  Crazyflie m_cf;
  std::string m_frame;
  std::string m_worldFrame;
  bool m_enableParameters;
  bool m_enableLogging;
  bool m_enableLoggingPose;
  int m_id;
  std::string m_type;

  ros::ServiceServer m_serviceUpdateParams;
  ros::ServiceServer m_serviceUploadTrajectory;
  ros::ServiceServer m_serviceStartTrajectory;
  ros::ServiceServer m_serviceTakeoff;
  ros::ServiceServer m_serviceLand;
  ros::ServiceServer m_serviceGoTo;
  ros::ServiceServer m_serviceSetGroupMask;
  ros::ServiceServer m_serviceNotifySetpointsStop;
  ros::ServiceServer m_serviceBeginBodyrate;
  ros::Publisher m_pubLandingStatus;
  ros::Publisher m_pubFlightEntry,m_pubFlightFault;
  ros::Publisher m_pubProbe;ros::ServiceServer m_serviceProbe,m_serviceIsolated;ros::Timer m_probeTimer;
  bool m_isolatedZero{false},m_isolatedDone{false};
  bool m_probeStarted{false},m_probeLoadStarted{false},m_probeAfter{false},m_probeDone{false},m_probeAborted{false},m_probeLoadDone{false};
  uint64_t m_probeStart{0};unsigned m_probeCalls{0},m_probeFailed{0};int m_probeLastCode{0};
  ros::Publisher m_pubAcknowledgedBodyrate,m_pubRadioHealth;uint64_t m_radioHealthPublishedAt{0};
  bool m_radioPreviouslyDeferred{false};uint64_t m_radioLastAckMono{0};uint16_t m_radioLastAckRaw{0};unsigned m_radioDeferredTotal{0};
  std::array<double,3> m_radioLastAckRate{{0,0,0}};

  // v26 (2026-11-12): relaxed so neither gate is stricter than the firmware.
  // The aircraft holds its last acknowledged setpoint for ~500 ms before its own
  // high-level watchdog drops thrust. A 120 ms mocap window is ~10 consecutive
  // NoAcks at the 12 ms retry cadence and five failed transactions is ~100 ms at
  // 50 Hz, so a single USB IN hiccup used to land the task ~400 ms before the
  // hardware would have reacted. 300 ms / 15 stay inside the watchdog; a link
  // that is really gone still trips every gate.
  static constexpr uint64_t kTransportUncertainGraceNs=400000000ULL;
  static constexpr uint64_t kMocapFreshWindowNs=300000000ULL;
  uint64_t m_transportUncertainSinceNs{0};
  bool m_mocapStaleToleratedReported{false};
  ctbr_flight::Policy m_flightPolicy;ctbr_entry::Result m_flightLastResult;
  bool m_flightLiveEnabled{false},m_flightFaultIssued{false},m_flightLandAccepted{false};
  double m_flightLandHeight{0},m_flightLandDuration{0};
  uint32_t m_flightHoverFirmware{0},m_flightSourceFirmware{0};
  ros::Time m_flightHoverAt,m_flightSourceAt;
  std::vector<double> m_flightHoverValues,m_flightSourceValues;
  bool m_bodyrateSession{false}, m_landingGate{false};
  std::atomic<bool> m_landingEmergency{false};
  bool m_landingFallback{false}, m_landingWatching{false};
  ros::Time m_bodyrateAcceptedAfter, m_landingPoseAt, m_landingDiagAt, m_landingStartedAt;
  uint32_t m_landingDiagCfTime{0}, m_landingStartCfTime{0};
  int m_landingEvidenceSamples{0};
  uint16_t m_supervisorInfo{0};
  double m_landingX{0}, m_landingY{0}, m_landingZ{0}, m_landingYaw{0};
  double m_landingHoldX{0}, m_landingHoldY{0}, m_landingHoldZ{0}, m_landingHoldYaw{0};

  ros::Subscriber m_subscribeCmdVel;
  ros::Subscriber m_subscribeCmdPosition;
  ros::Subscriber m_subscribeCmdFullState;
  ros::Subscriber m_subscribeCmdVelocityWorld;
  ros::Subscriber m_subscribeCmdBodyrate;
  ros::Subscriber m_subscribeCmdStop;

  ros::WallTimer m_poseTimer;std::mutex m_poseCacheMutex;
  std::array<uint8_t,32> m_poseCache{};uint32_t m_poseCacheLength{0};uint64_t m_poseCacheAtNs{0};
  ros::Timer m_bodyrateWatchdogTimer;
  ros::Time m_bodyrateLastCommand;
  bool m_bodyrateCommandActive;
  bool m_bodyrateThrustUnlocked;
  double m_bodyrateMaxThrust;
  double m_bodyrateThrustExponent;
  double m_bodyrateCommandTimeout;
  double m_bodyrateRollSign;
  double m_bodyratePitchSign;
  double m_bodyrateYawSign;
  int m_bodyrateRawMax;

  ros::Subscriber m_subscribeCmdHover; // Hover vel subscriber

  tf::TransformBroadcaster m_br;

  std::vector<crazyswarm::LogBlock> m_logBlocks;
  std::vector<ros::Publisher> m_pubLogDataGeneric;
  std::vector<std::unique_ptr<LogBlockGeneric> > m_logBlocksGeneric;

  ros::Subscriber m_subscribeJoy;

  ros::Publisher m_pubPose;
  std::unique_ptr<LogBlock<logPose>> m_logBlockPose;

  std::ofstream m_logFile;
  bool m_forceNoCache;
  bool m_initializedPosition;
  std::string m_messageBuffer;
};


// handles a group of Crazyflies, which share a radio
class CrazyflieGroup
{
public:
  struct latency
  {
    double objectTracking;
    double broadcasting;
  };

  CrazyflieGroup(
    const std::vector<libobjecttracker::DynamicsConfiguration>& dynamicsConfigurations,
    const std::vector<libobjecttracker::MarkerConfiguration>& markerConfigurations,
    pcl::PointCloud<pcl::PointXYZ>::Ptr pMarkers,
    std::map<std::string, libmotioncapture::RigidBody>* pMocapRigidBodies,
    int radio,
    int channel,
    bool useMotionCaptureObjectTracking,
    const std::vector<crazyswarm::LogBlock>& logBlocks,
    std::string interactiveObject,
    bool writeCSVs,
    bool sendPositionOnly
    )
    : m_cfs()
    , m_tracker(nullptr)
    , m_radio(radio)
    , m_pMarkers(pMarkers)
    , m_pMocapRigidBodies(pMocapRigidBodies)
    , m_slowQueue()
    , m_cfbc("radio://" + std::to_string(radio) + "/" + std::to_string(channel) + "/2M/FFE7E7E7E7")
    , m_isEmergency(false)
    , m_useMotionCaptureObjectTracking(useMotionCaptureObjectTracking)
    , m_br()
    , m_interactiveObject(interactiveObject)
    , m_sendPositionOnly(sendPositionOnly)
    , m_outputCSVs()
    , m_phase(0)
    , m_phaseStart()
  {
    std::vector<libobjecttracker::Object> objects;
    readObjects(objects, channel, logBlocks);
    m_tracker = new libobjecttracker::ObjectTracker(
      dynamicsConfigurations,
      markerConfigurations,
      objects);
    m_tracker->setLogWarningCallback(logWarn);
    if (writeCSVs) {
      m_outputCSVs.resize(m_cfs.size());
      for (auto& output : m_outputCSVs) {
        output.reset(new std::ofstream);
      }
    }
  }

  ~CrazyflieGroup()
  {
    for(auto cf : m_cfs) {
      delete cf;
    }
    delete m_tracker;
  }

  const latency& lastLatency() const {
    return m_latency;
  }

  int radio() const {
    return m_radio;
  }

  void runInteractiveObject(std::vector<CrazyflieBroadcaster::externalPose> &states)
  {
    publishRigidBody(m_interactiveObject, 0xFF, states);
  }

  void runFast()
  {
    auto stamp = std::chrono::high_resolution_clock::now();

    std::vector<CrazyflieBroadcaster::externalPose> states;

    if (!m_interactiveObject.empty()) {
      runInteractiveObject(states);
    }

    if (m_useMotionCaptureObjectTracking) {
      for (auto cf : m_cfs) {
        bool found = publishRigidBody(cf->frame(), cf->id(), states);
        if (found) {
          cf->initializePositionIfNeeded(states.back().x, states.back().y, states.back().z);
        }
      }
    } else {
      // run object tracker
      {
        auto start = std::chrono::high_resolution_clock::now();
        m_tracker->update(m_pMarkers);
        auto end = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> elapsedSeconds = end-start;
        m_latency.objectTracking = elapsedSeconds.count();
        // totalLatency += elapsedSeconds.count();
        // ROS_INFO("Tracking: %f s", elapsedSeconds.count());
      }

      for (size_t i = 0; i < m_cfs.size(); ++i) {
        if (m_tracker->objects()[i].lastTransformationValid()) {

          const Eigen::Affine3f& transform = m_tracker->objects()[i].transformation();
          Eigen::Quaternionf q(transform.rotation());
          const auto& translation = transform.translation();

          states.resize(states.size() + 1);
          states.back().id = m_cfs[i]->id();
          states.back().x = translation.x();
          states.back().y = translation.y();
          states.back().z = translation.z();
          states.back().qx = q.x();
          states.back().qy = q.y();
          states.back().qz = q.z();
          states.back().qw = q.w();

          m_cfs[i]->initializePositionIfNeeded(states.back().x, states.back().y, states.back().z);

          tf::Transform tftransform;
          tftransform.setOrigin(tf::Vector3(translation.x(), translation.y(), translation.z()));
          tftransform.setRotation(tf::Quaternion(q.x(), q.y(), q.z(), q.w()));
          // Eigen::Affine3d transformd = transform.cast<double>();
          // tf::transformEigenToTF(transformd, tftransform);
          // tftransform.setOrigin(tf::Vector3(translation.x(), translation.y(), translation.z()));
          // tf::Quaternion tfq(q.x(), q.y(), q.z(), q.w());
          m_br.sendTransform(tf::StampedTransform(tftransform, ros::Time::now(), "world", m_cfs[i]->frame()));

          if (m_outputCSVs.size() > 0) {
            std::chrono::duration<double> tDuration = stamp - m_phaseStart;
            double t = tDuration.count();
            auto rpy = q.toRotationMatrix().eulerAngles(0, 1, 2);
            *m_outputCSVs[i] << t << "," << states.back().x << "," << states.back().y << "," << states.back().z
                                  << "," << rpy(0) << "," << rpy(1) << "," << rpy(2) << "\n";
          }
        } else {
          std::chrono::duration<double> elapsedSeconds = stamp - m_tracker->objects()[i].lastValidTime();
          ROS_WARN("No updated pose for CF %s for %f s.",
            m_cfs[i]->frame().c_str(),
            elapsedSeconds.count());
        }
      }
    }

    // The fast mocap thread only updates the latest frame. Pose USB, ACK
    // callbacks, logs and control all run on this aircraft's slow queue.
    if(m_cfs.size()==1)m_cfs.front()->cacheExternalPose(states,m_sendPositionOnly);

    // auto time = std::chrono::duration_cast<std::chrono::microseconds>(
    //   std::chrono::high_resolution_clock::now().time_since_epoch()).count();
    // for (const auto& state : states) {
    //   std::cout << time << "," << state.x << "," << state.y << "," << state.z << std::endl;
    // }

  }

  void runSlow()
  {
    ros::NodeHandle nl("~");
    bool enableLogging;
    nl.getParam("enable_logging", enableLogging);
    while(ros::ok() && !m_isEmergency) {
      // Crazyflie log blocks need a host poll to retrieve their response;
      // keep this bounded poll while the role-stable transport coalesces the
      // radio configuration and SafeLink state.
      if (enableLogging) {
        for (const auto& cf : m_cfs) cf->sendPing();
      }
      m_slowQueue.callAvailable(ros::WallDuration(0));
      // Keep enough polling capacity to service the three 20 Hz log blocks;
      // ground-only mocap is independently capped at 80 ms.
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  void emergency()
  {
    for (const auto& cf : m_cfs) cf->cancelLandingForEmergency();
    m_cfbc.emergencyStop();
    m_isEmergency = true;
  }

  void takeoff(float height, float duration, uint8_t groupMask)
  {
    // for (size_t i = 0; i < 10; ++i) {
    m_cfbc.takeoff(height, duration, groupMask);
      // std::this_thread::sleep_for(std::chrono::milliseconds(1));
    // }
  }

  void land(float height, float duration, uint8_t groupMask)
  {
    // for (size_t i = 0; i < 10; ++i) {
      m_cfbc.land(height, duration, groupMask);
      // std::this_thread::sleep_for(std::chrono::milliseconds(1));
    // }
  }

  void goTo(float x, float y, float z, float yaw, float duration, uint8_t groupMask)
  {
    // for (size_t i = 0; i < 10; ++i) {
      m_cfbc.goTo(x, y, z, yaw, duration, groupMask);
      // std::this_thread::sleep_for(std::chrono::milliseconds(1));
    // }
  }

  void startTrajectory(
    uint8_t trajectoryId,
    float timescale,
    bool reversed,
    uint8_t groupMask)
  {
    // for (size_t i = 0; i < 10; ++i) {
      m_cfbc.startTrajectory(trajectoryId, timescale, reversed, groupMask);
      // std::this_thread::sleep_for(std::chrono::milliseconds(1));
    // }
  }



  template<class T, class U>
  void updateParam(const char* group, const char* name, const std::string& ros_param) {
      U value;
      ros::param::get(ros_param, value);
      m_cfbc.setParam<T>(group, name, (T)value);
  }

  void updateParams(
    const std::vector<std::string>& params)
  {
    for (const auto& p : params) {
      std::string ros_param = "/allcfs/" + p;
      size_t pos = p.find("/");
      std::string g(p.begin(), p.begin() + pos);
      std::string n(p.begin() + pos + 1, p.end());

      // This assumes that we can find the variable in the TOC of the first
      // CF to find the type (the actual update is done by name)
      auto entry = m_cfs.front()->getParamTocEntry(g, n);
      if (entry)
      {
        switch (entry->type) {
          case Crazyflie::ParamTypeUint8:
            updateParam<uint8_t, int>(g.c_str(), n.c_str(), ros_param);
            break;
          case Crazyflie::ParamTypeInt8:
            updateParam<int8_t, int>(g.c_str(), n.c_str(), ros_param);
            break;
          case Crazyflie::ParamTypeUint16:
            updateParam<uint16_t, int>(g.c_str(), n.c_str(), ros_param);
            break;
          case Crazyflie::ParamTypeInt16:
            updateParam<int16_t, int>(g.c_str(), n.c_str(), ros_param);
            break;
          case Crazyflie::ParamTypeUint32:
            updateParam<uint32_t, int>(g.c_str(), n.c_str(), ros_param);
            break;
          case Crazyflie::ParamTypeInt32:
            updateParam<int32_t, int>(g.c_str(), n.c_str(), ros_param);
            break;
          case Crazyflie::ParamTypeFloat:
            updateParam<float, float>(g.c_str(), n.c_str(), ros_param);
            break;
        }
      }
      else {
        ROS_ERROR("Could not find param %s/%s", g.c_str(), n.c_str());
      }
    }
  }

private:

  bool publishRigidBody(const std::string& name, uint8_t id, std::vector<CrazyflieBroadcaster::externalPose> &states)
  {
    assert(m_pMocapRigidBodies);
    const auto& iter = m_pMocapRigidBodies->find(name);
    if (iter != m_pMocapRigidBodies->end()) {
      const auto& rigidBody = iter->second;

      states.resize(states.size() + 1);
      states.back().id = id;
      states.back().x = rigidBody.position().x();
      states.back().y = rigidBody.position().y();
      states.back().z = rigidBody.position().z();
      states.back().qx = rigidBody.rotation().x();
      states.back().qy = rigidBody.rotation().y();
      states.back().qz = rigidBody.rotation().z();
      states.back().qw = rigidBody.rotation().w();

      tf::Transform transform;
      transform.setOrigin(tf::Vector3(
        states.back().x,
        states.back().y,
        states.back().z));
      tf::Quaternion q(
        states.back().qx,
        states.back().qy,
        states.back().qz,
        states.back().qw);
      transform.setRotation(q);
      m_br.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "world", name));
      return true;
    } else {
      ROS_WARN("No updated pose for motion capture object %s", name.c_str());
    }
    return false;
  }


  void readObjects(
    std::vector<libobjecttracker::Object>& objects,
    int channel,
    const std::vector<crazyswarm::LogBlock>& logBlocks)
  {
    // read CF config
    struct CFConfig
    {
      std::string uri;
      std::string tf_prefix;
      std::string frame;
      int idNumber;
      std::string type;
    };
    ros::NodeHandle nGlobal;

    XmlRpc::XmlRpcValue crazyflies;
    nGlobal.getParam("crazyflies", crazyflies);
    ROS_ASSERT(crazyflies.getType() == XmlRpc::XmlRpcValue::TypeArray);

    objects.clear();
    m_cfs.clear();
    std::vector<CFConfig> cfConfigs;
    for (int32_t i = 0; i < crazyflies.size(); ++i) {
      ROS_ASSERT(crazyflies[i].getType() == XmlRpc::XmlRpcValue::TypeStruct);
      XmlRpc::XmlRpcValue crazyflie = crazyflies[i];
      int id = crazyflie["id"];
      int ch = crazyflie["channel"];
      std::string type = crazyflie["type"];
      if (ch == channel) {
        XmlRpc::XmlRpcValue pos = crazyflie["initialPosition"];
        ROS_ASSERT(pos.getType() == XmlRpc::XmlRpcValue::TypeArray);

        std::vector<double> posVec(3);
        for (int32_t j = 0; j < pos.size(); ++j) {
          switch (pos[j].getType()) {
          case XmlRpc::XmlRpcValue::TypeDouble:
            posVec[j] = static_cast<double>(pos[j]);
            break;
          case XmlRpc::XmlRpcValue::TypeInt:
            posVec[j] = static_cast<int>(pos[j]);
            break;
          default:
            std::stringstream message;
            message << "crazyflies.yaml error:"
              " entry " << j << " of initialPosition for cf" << id <<
              " should be type int or double.";
            throw std::runtime_error(message.str().c_str());
          }
        }
        Eigen::Affine3f m;
        m = Eigen::Translation3f(posVec[0], posVec[1], posVec[2]);
        int markerConfigurationIdx;
        nGlobal.getParam("crazyflieTypes/" + type + "/markerConfiguration", markerConfigurationIdx);
        int dynamicsConfigurationIdx;
        nGlobal.getParam("crazyflieTypes/" + type + "/dynamicsConfiguration", dynamicsConfigurationIdx);
        std::string name = "cf" + std::to_string(id);
        objects.push_back(libobjecttracker::Object(markerConfigurationIdx, dynamicsConfigurationIdx, m, name));

        std::stringstream sstr;
        sstr << std::setfill ('0') << std::setw(2) << std::hex << id;
        std::string idHex = sstr.str();

        std::string uri = "radio://" + std::to_string(m_radio) + "/" + std::to_string(channel) + "/2M/E7E7E7E7" + idHex;
        std::string tf_prefix = "cf" + std::to_string(id);
        std::string frame = "cf" + std::to_string(id);
        cfConfigs.push_back({uri, tf_prefix, frame, id, type});
      }
    }
    ROS_INFO("Parsed crazyflies.yaml successfully.");

    // add Crazyflies
    for (const auto& config : cfConfigs) {
      addCrazyflie(config.uri, config.tf_prefix, config.frame, "/world", config.idNumber, config.type, logBlocks);

      auto start = std::chrono::high_resolution_clock::now();
      updateParams(m_cfs.back());
      auto end = std::chrono::high_resolution_clock::now();
      std::chrono::duration<double> elapsed = end - start;
      ROS_INFO("Update params: %f s", elapsed.count());
    }
  }

  void addCrazyflie(
    const std::string& uri,
    const std::string& tf_prefix,
    const std::string& frame,
    const std::string& worldFrame,
    int id,
    const std::string& type,
    const std::vector<crazyswarm::LogBlock>& logBlocks)
  {
    ROS_INFO("Adding CF: %s (%s, %s)...", tf_prefix.c_str(), uri.c_str(), frame.c_str());
    auto start = std::chrono::high_resolution_clock::now();
    CrazyflieROS* cf = new CrazyflieROS(
      uri,
      tf_prefix,
      frame,
      worldFrame,
      id,
      type,
      logBlocks,
      m_slowQueue);
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    ROS_INFO("CF ctor: %f s", elapsed.count());
    cf->run(m_slowQueue);
    auto end2 = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed2 = end2 - end;
    ROS_INFO("CF run: %f s", elapsed2.count());
    m_cfs.push_back(cf);
  }

  void updateParams(
    CrazyflieROS* cf)
  {
    ros::NodeHandle n("~");
    ros::NodeHandle nGlobal;
    // update parameters
    // std::cout << "attempt: " << "firmwareParams/" + cf->type() << std::endl;
    // char dummy;
    // std::cin >> dummy;

    // update global, type-specific, and CF-specific parameters
    std::vector<XmlRpc::XmlRpcValue> firmwareParamsVec(2);
    n.getParam("firmwareParams", firmwareParamsVec[0]);
    nGlobal.getParam("crazyflieTypes/" + cf->type() + "/firmwareParams", firmwareParamsVec[1]);

    XmlRpc::XmlRpcValue crazyflies;
    nGlobal.getParam("crazyflies", crazyflies);
    ROS_ASSERT(crazyflies.getType() == XmlRpc::XmlRpcValue::TypeArray);
    for (int32_t i = 0; i < crazyflies.size(); ++i) {
      ROS_ASSERT(crazyflies[i].getType() == XmlRpc::XmlRpcValue::TypeStruct);
      XmlRpc::XmlRpcValue crazyflie = crazyflies[i];
      int id = crazyflie["id"];
      if (id == cf->id()) {
        if (crazyflie.hasMember("firmwareParams")) {
          firmwareParamsVec.push_back(crazyflie["firmwareParams"]);
        }
        break;
      }
    }


    crazyswarm::UpdateParams::Request request;
    crazyswarm::UpdateParams::Response response;

    for (auto& firmwareParams : firmwareParamsVec) {
      // ROS_ASSERT(firmwareParams.getType() == XmlRpc::XmlRpcValue::TypeArray);
      auto iter = firmwareParams.begin();
      for (; iter != firmwareParams.end(); ++iter) {
        std::string group = iter->first;
        XmlRpc::XmlRpcValue v = iter->second;
        auto iter2 = v.begin();
        for (; iter2 != v.end(); ++iter2) {
          std::string param = iter2->first;
          XmlRpc::XmlRpcValue value = iter2->second;
          if (value.getType() == XmlRpc::XmlRpcValue::TypeBoolean) {
            bool b = value;
            nGlobal.setParam(cf->frame() + "/" + group + "/" + param, b);
            std::cout << "update " << group + "/" + param << " to " << b << std::endl;
          } else if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
            int b = value;
            nGlobal.setParam(cf->frame() + "/" + group + "/" + param, b);
            std::cout << "update " << group + "/" + param << " to " << b << std::endl;
          } else if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
            double b = value;
            nGlobal.setParam(cf->frame() + "/" + group + "/" + param, b);
            std::cout << "update " << group + "/" + param << " to " << b << std::endl;
          } else if (value.getType() == XmlRpc::XmlRpcValue::TypeString) {
            // "1e-5" is not recognize as double; convert manually here
            std::string value_str = value;
            double value = std::stod(value_str);
            nGlobal.setParam(cf->frame() + "/" + group + "/" + param, value);
            std::cout << "update " << group + "/" + param << " to " << value << std::endl;
          } else {
            ROS_ERROR("No known type for %s.%s! (type: %d)", group.c_str(), param.c_str(), value.getType());
          }
          request.params.push_back(group + "/" + param);

        }
      }
    }
    cf->updateParams(request, response);
  }

private:
  std::vector<CrazyflieROS*> m_cfs;
  std::string m_interactiveObject;
  libobjecttracker::ObjectTracker* m_tracker; // non-owning pointer
  int m_radio;
  pcl::PointCloud<pcl::PointXYZ>::Ptr m_pMarkers;
  std::map<std::string, libmotioncapture::RigidBody>* m_pMocapRigidBodies; // non-owning pointer
  ros::CallbackQueue m_slowQueue;
  CrazyflieBroadcaster m_cfbc;
  bool m_isEmergency;
  bool m_useMotionCaptureObjectTracking;
  tf::TransformBroadcaster m_br;
  latency m_latency;
  bool m_sendPositionOnly;
  std::vector<std::unique_ptr<std::ofstream>> m_outputCSVs;
  int m_phase;
  std::chrono::high_resolution_clock::time_point m_phaseStart;
};

// handles all Crazyflies
class CrazyflieServer
{
public:
  CrazyflieServer()
    : m_isEmergency(false)
    , m_serviceEmergency()
    , m_serviceStartTrajectory()
    , m_serviceTakeoff()
    , m_serviceLand()
    , m_serviceGoTo()
    , m_lastInteractiveObjectPosition(-10, -10, 1)
    , m_broadcastingNumRepeats(15)
    , m_broadcastingDelayBetweenRepeatsMs(1)
  {
    ros::NodeHandle nh;
    nh.setCallbackQueue(&m_queue);

    m_serviceEmergency = nh.advertiseService("emergency", &CrazyflieServer::emergency, this);
    m_serviceStartTrajectory = nh.advertiseService("start_trajectory", &CrazyflieServer::startTrajectory, this);
    m_serviceTakeoff = nh.advertiseService("takeoff", &CrazyflieServer::takeoff, this);
    m_serviceLand = nh.advertiseService("land", &CrazyflieServer::land, this);
    m_serviceGoTo = nh.advertiseService("go_to", &CrazyflieServer::goTo, this);

    m_serviceUpdateParams = nh.advertiseService("update_params", &CrazyflieServer::updateParams, this);

    m_pubPointCloud = nh.advertise<sensor_msgs::PointCloud>("pointCloud", 1);

    m_subscribeVirtualInteractiveObject = nh.subscribe("virtual_interactive_object", 1, &CrazyflieServer::virtualInteractiveObjectCallback, this);
  }

  ~CrazyflieServer()
  {
    for (CrazyflieGroup* group : m_groups) {
      delete group;
    }
  }

  void virtualInteractiveObjectCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
  {
    m_lastInteractiveObjectPosition = Eigen::Vector3f(
      msg->pose.position.x,
      msg->pose.position.y,
      msg->pose.position.z);
  }

  void run()
  {
    std::thread tSlow(&CrazyflieServer::runSlow, this);
    runFast();
    tSlow.join();
  }

  void runFast()
  {

    // std::vector<CrazyflieBroadcaster::externalPose> states(1);
    // states.back().id = 07;
    // states.back().q0 = 0;
    // states.back().q1 = 0;
    // states.back().q2 = 0;
    // states.back().q3 = 1;


    // while(ros::ok()) {

    //   m_cfbc.sendPositionExternalBringup(states);
    //   // m_cfs[0]->sendPositionExternalBringup(states[0]);
    //   m_fastQueue.callAvailable(ros::WallDuration(0));
    //   std::this_thread::sleep_for(std::chrono::milliseconds(10));
    // }
    // return;

    std::vector<libobjecttracker::DynamicsConfiguration> dynamicsConfigurations;
    std::vector<libobjecttracker::MarkerConfiguration> markerConfigurations;
    std::set<int> channels;

    readMarkerConfigurations(markerConfigurations);
    readDynamicsConfigurations(dynamicsConfigurations);
    readChannels(channels);

    bool useMotionCaptureObjectTracking;
    std::string logFilePath;
    std::string interactiveObject;
    bool printLatency;
    bool writeCSVs;
    bool sendPositionOnly;
    std::string motionCaptureType;

    ros::NodeHandle nl("~");
    std::string objectTrackingType;
    nl.getParam("object_tracking_type", objectTrackingType);
    useMotionCaptureObjectTracking = (objectTrackingType == "motionCapture");
    nl.param<std::string>("save_point_clouds", logFilePath, "");
    nl.param<std::string>("interactive_object", interactiveObject, "");
    nl.getParam("print_latency", printLatency);
    nl.getParam("write_csvs", writeCSVs);
    nl.param<std::string>("motion_capture_type", motionCaptureType, "vicon");

    nl.param<int>("broadcasting_num_repeats", m_broadcastingNumRepeats, 15);
    nl.param<int>("broadcasting_delay_between_repeats_ms", m_broadcastingDelayBetweenRepeatsMs, 1);
    nl.param<bool>("send_position_only", sendPositionOnly, false);

    // tilde-expansion
    wordexp_t wordexp_result;
    if (wordexp(logFilePath.c_str(), &wordexp_result, 0) == 0) {
      // success - only read first result, could be more if globs were used
      logFilePath = wordexp_result.we_wordv[0];
    }
    wordfree(&wordexp_result);

    libobjecttracker::PointCloudLogger pointCloudLogger(logFilePath);
    const bool logClouds = !logFilePath.empty();

    // custom log blocks
    std::vector<std::string> genericLogTopics;
    nl.param("genericLogTopics", genericLogTopics, std::vector<std::string>());
    std::vector<int> genericLogTopicFrequencies;
    nl.param("genericLogTopicFrequencies", genericLogTopicFrequencies, std::vector<int>());
    std::vector<crazyswarm::LogBlock> logBlocks;
    if (genericLogTopics.size() == genericLogTopicFrequencies.size())
    {
      size_t i = 0;
      for (auto& topic : genericLogTopics)
      {
        crazyswarm::LogBlock logBlock;
        logBlock.topic_name = topic;
        logBlock.frequency = genericLogTopicFrequencies[i];
        nl.getParam("genericLogTopic_" + topic + "_Variables", logBlock.variables);
        logBlocks.push_back(logBlock);
        ++i;
      }
    }
    else
    {
      ROS_ERROR("Cardinality of genericLogTopics and genericLogTopicFrequencies does not match!");
    }

    // Make a new client
    std::map<std::string, std::string> cfg;
    std::string hostname;
    nl.getParam("motion_capture_host_name", hostname);
    cfg["hostname"] = hostname;
    if (nl.hasParam("motion_capture_interface_ip")) {
      std::string interface_ip;
      nl.param<std::string>("motion_capture_interface_ip", interface_ip);
      cfg["interface_ip"] = interface_ip;
    }

    std::unique_ptr<libmotioncapture::MotionCapture> mocap;

    if (motionCaptureType != "none") {
      ROS_INFO(
        "libmotioncapture connecting to %s at hostname '%s' - "
        "might block indefinitely if unreachable!",
        motionCaptureType.c_str(),
        hostname.c_str()
      );
      mocap.reset(libmotioncapture::MotionCapture::connect(motionCaptureType, cfg));
      if (!mocap) {
        throw std::runtime_error("Unknown motion capture type!");
      }
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr markers(new pcl::PointCloud<pcl::PointXYZ>);
    std::map<std::string, libmotioncapture::RigidBody> mocapRigidBodies;

    // Create all groups in parallel and launch threads
    {
      std::vector<std::future<CrazyflieGroup*> > handles;
      int r = 0;
      std::cout << "ch: " << channels.size() << std::endl;
      for (int channel : channels) {
        auto handle = std::async(std::launch::async,
            [&](int channel, int radio)
            {
              // std::cout << "radio: " << radio << std::endl;
              return new CrazyflieGroup(
                dynamicsConfigurations,
                markerConfigurations,
                // &client,
                markers,
                &mocapRigidBodies,
                radio,
                channel,
                useMotionCaptureObjectTracking,
                logBlocks,
                interactiveObject,
                writeCSVs,
                sendPositionOnly);
            },
            channel,
            r
          );
        handles.push_back(std::move(handle));
        ++r;
      }

      for (auto& handle : handles) {
        m_groups.push_back(handle.get());
      }
    }

    // start the groups threads
    std::vector<std::thread> threads;
    for (auto& group : m_groups) {
      threads.push_back(std::thread(&CrazyflieGroup::runSlow, group));
    }

    ROS_INFO("Started %lu threads", threads.size());

    // Connect to a server
    // ROS_INFO("Connecting to %s ...", hostName.c_str());
    // while (ros::ok() && !client.IsConnected().Connected) {
    //   // Direct connection
    //   bool ok = (client.Connect(hostName).Result == Result::Success);
    //   if(!ok) {
    //     ROS_WARN("Connect failed...");
    //   }
    //   ros::spinOnce();
    // }
    if (mocap) {

      // setup messages
      sensor_msgs::PointCloud msgPointCloud;
      msgPointCloud.header.seq = 0;
      msgPointCloud.header.frame_id = "world";

      auto startTime = std::chrono::high_resolution_clock::now();

      struct latencyEntry {
        std::string name;
        double secs;
      };
      std::vector<latencyEntry> latencies;

      std::vector<double> latencyTotal(6 + 3 * 2, 0.0);
      uint32_t latencyCount = 0;

      while (ros::ok() && !m_isEmergency) {
        // Get a frame
        mocap->waitForNextFrame();

        latencies.clear();

        auto startIteration = std::chrono::high_resolution_clock::now();
        double totalLatency = 0;

        // Get the latency
        const auto& mocapLatency = mocap->latency();
        float totalMocapLatency = 0;
        for (const auto& item : mocapLatency) {
          totalMocapLatency += item.value();
        }
        if (totalMocapLatency > 0.035) {
          std::stringstream sstr;
          sstr << "MoCap Latency high: " << totalMocapLatency << " s." << std::endl;
          for (const auto& item : mocapLatency) {
            sstr << "  Latency: " << item.name() << ": " << item.value() << " s." << std::endl;
          }
          ROS_WARN("%s", sstr.str().c_str());
        }

        if (printLatency) {
          size_t i = 0;
          for (const auto& item : mocapLatency) {
            latencies.push_back({item.name(), item.value()});
            latencyTotal[i] += item.value();
            totalLatency += item.value();
            latencyTotal.back() += item.value();
          }
          ++i;
        }

        // size_t latencyCount = client.GetLatencySampleCount().Count;
        // for(size_t i = 0; i < latencyCount; ++i) {
        //   std::string sampleName  = client.GetLatencySampleName(i).Name;
        //   double      sampleValue = client.GetLatencySampleValue(sampleName).Value;

        //   ROS_INFO("Latency: %s: %f", sampleName.c_str(), sampleValue);
        // }

        // Get the unlabeled markers and create point cloud
        if (!useMotionCaptureObjectTracking) {
          // ToDO: If we switch our datastructure to pointcloud2 (here, for the ROS publisher, and libobjecttracker)
          //       we can avoid a copy here.
          const auto& pointcloud = mocap->pointCloud();
          markers->clear();
          for (size_t i = 0; i < pointcloud.rows(); ++i) {
            const auto &point = pointcloud.row(i);
            markers->push_back(pcl::PointXYZ(point(0), point(1), point(2)));
          }

          msgPointCloud.header.seq += 1;
          msgPointCloud.header.stamp = ros::Time::now();
          msgPointCloud.points.resize(markers->size());
          for (size_t i = 0; i < markers->size(); ++i) {
            const pcl::PointXYZ& point = markers->at(i);
            msgPointCloud.points[i].x = point.x;
            msgPointCloud.points[i].y = point.y;
            msgPointCloud.points[i].z = point.z;
          }
          m_pubPointCloud.publish(msgPointCloud);

          if (logClouds) {
            pointCloudLogger.log(markers);
          }
        }

        if (useMotionCaptureObjectTracking || !interactiveObject.empty()) {
          // get mocap rigid bodies
          mocapRigidBodies = mocap->rigidBodies();
          if (interactiveObject == "virtual") {
            Eigen::Quaternionf quat(0, 0, 0, 1);
            mocapRigidBodies.emplace(interactiveObject,
                libmotioncapture::RigidBody(
                    interactiveObject,
                    m_lastInteractiveObjectPosition,
                    quat));
          }
        }

        auto startRunGroups = std::chrono::high_resolution_clock::now();
        std::vector<std::future<void> > handles;
        for (auto group : m_groups) {
          auto handle = std::async(std::launch::async, &CrazyflieGroup::runFast, group);
          handles.push_back(std::move(handle));
        }

        for (auto& handle : handles) {
          handle.wait();
        }
        auto endRunGroups = std::chrono::high_resolution_clock::now();
        if (printLatency) {
          std::chrono::duration<double> elapsedRunGroups = endRunGroups - startRunGroups;
          latencies.push_back({"Run All Groups", elapsedRunGroups.count()});
          latencyTotal[4] += elapsedRunGroups.count();
          totalLatency += elapsedRunGroups.count();
          latencyTotal.back() += elapsedRunGroups.count();
          int groupId = 0;
          for (auto group : m_groups) {
            auto latency = group->lastLatency();
            int radio = group->radio();
            latencies.push_back({"Group " + std::to_string(radio) + " objectTracking", latency.objectTracking});
            latencies.push_back({"Group " + std::to_string(radio) + " broadcasting", latency.broadcasting});
            latencyTotal[5 + 2*groupId] += latency.objectTracking;
            latencyTotal[6 + 2*groupId] += latency.broadcasting;
            ++groupId;
          }
        }

        auto endIteration = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> elapsed = endIteration - startIteration;
        double elapsedSeconds = elapsed.count();
        if (elapsedSeconds > 0.009) {
          ROS_WARN("Latency too high! Is %f s.", elapsedSeconds);
        }

        if (printLatency) {
          ++latencyCount;
          std::cout << "Latencies" << std::endl;
          for (auto& latency : latencies) {
            std::cout << latency.name << ": " << latency.secs * 1000 << " ms" << std::endl;
          }
          std::cout << "Total " << totalLatency * 1000 << " ms" << std::endl;
          // // if (latencyCount % 100 == 0) {
            std::cout << "Avg " << latencyCount << std::endl;
            for (size_t i = 0; i < latencyTotal.size(); ++i) {
              std::cout << latencyTotal[i] / latencyCount * 1000.0 << ",";
            }
            std::cout << std::endl;
          // // }
        }

        // ROS_INFO("Latency: %f s", elapsedSeconds.count());

        // m_fastQueue.callAvailable(ros::WallDuration(0));
      }

      if (logClouds) {
        pointCloudLogger.flush();
      }
    }

    // wait for other threads
    for (auto& thread : threads) {
      thread.join();
    }
    if(!ctbr_entry::flushTrace())ROS_ERROR("CTBR pre-vendor trace flush failed");
  }

  void runSlow()
  {
    while(ros::ok() && !m_isEmergency) {
      m_queue.callAvailable(ros::WallDuration(0));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

private:

  bool emergency(
    std_srvs::Empty::Request& req,
    std_srvs::Empty::Response& res)
  {
    ROS_FATAL("Emergency requested!");

    for (size_t i = 0; i < m_broadcastingNumRepeats; ++i) {
      for (auto& group : m_groups) {
        group->emergency();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(m_broadcastingDelayBetweenRepeatsMs));
    }
    m_isEmergency = true;

    return true;
  }

  bool takeoff(
    crazyswarm::Takeoff::Request& req,
    crazyswarm::Takeoff::Response& res)
  { return false; /* No broadcast/translation bypass. */ }

  bool land(
    crazyswarm::Land::Request& req,
    crazyswarm::Land::Response& res)
  { return false; /* No broadcast/translation bypass. */ }

  bool goTo(
    crazyswarm::GoTo::Request& req,
    crazyswarm::GoTo::Response& res)
  { return false; /* No broadcast/translation bypass. */ }

  bool startTrajectory(
    crazyswarm::StartTrajectory::Request& req,
    crazyswarm::StartTrajectory::Response& res)
  { return false; /* No broadcast/translation bypass. */ }

  bool updateParams(
    crazyswarm::UpdateParams::Request& req,
    crazyswarm::UpdateParams::Response& res)
  {
    ROS_INFO("UpdateParams!");

    for (size_t i = 0; i < m_broadcastingNumRepeats; ++i) {
      for (auto& group : m_groups) {
        group->updateParams(req.params);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(m_broadcastingDelayBetweenRepeatsMs));
    }

    return true;
  }

//
  void readMarkerConfigurations(
    std::vector<libobjecttracker::MarkerConfiguration>& markerConfigurations)
  {
    markerConfigurations.clear();
    ros::NodeHandle nGlobal;
    int numConfigurations;
    nGlobal.getParam("numMarkerConfigurations", numConfigurations);
    for (int i = 0; i < numConfigurations; ++i) {
      markerConfigurations.push_back(pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>));
      std::stringstream sstr;
      sstr << "markerConfigurations/" << i << "/numPoints";
      int numPoints;
      nGlobal.getParam(sstr.str(), numPoints);

      std::vector<double> offset;
      std::stringstream sstr2;
      sstr2 << "markerConfigurations/" << i << "/offset";
      nGlobal.getParam(sstr2.str(), offset);
      for (int j = 0; j < numPoints; ++j) {
        std::stringstream sstr3;
        sstr3 << "markerConfigurations/" << i << "/points/" << j;
        std::vector<double> points;
        nGlobal.getParam(sstr3.str(), points);
        markerConfigurations.back()->push_back(pcl::PointXYZ(points[0] + offset[0], points[1] + offset[1], points[2] + offset[2]));
      }
    }
  }

  void readDynamicsConfigurations(
    std::vector<libobjecttracker::DynamicsConfiguration>& dynamicsConfigurations)
  {
    ros::NodeHandle nGlobal;
    int numConfigurations;
    nGlobal.getParam("numDynamicsConfigurations", numConfigurations);
    dynamicsConfigurations.resize(numConfigurations);
    for (int i = 0; i < numConfigurations; ++i) {
      std::stringstream sstr;
      sstr << "dynamicsConfigurations/" << i;
      nGlobal.getParam(sstr.str() + "/maxXVelocity", dynamicsConfigurations[i].maxXVelocity);
      nGlobal.getParam(sstr.str() + "/maxYVelocity", dynamicsConfigurations[i].maxYVelocity);
      nGlobal.getParam(sstr.str() + "/maxZVelocity", dynamicsConfigurations[i].maxZVelocity);
      nGlobal.getParam(sstr.str() + "/maxPitchRate", dynamicsConfigurations[i].maxPitchRate);
      nGlobal.getParam(sstr.str() + "/maxRollRate", dynamicsConfigurations[i].maxRollRate);
      nGlobal.getParam(sstr.str() + "/maxYawRate", dynamicsConfigurations[i].maxYawRate);
      nGlobal.getParam(sstr.str() + "/maxRoll", dynamicsConfigurations[i].maxRoll);
      nGlobal.getParam(sstr.str() + "/maxPitch", dynamicsConfigurations[i].maxPitch);
      nGlobal.getParam(sstr.str() + "/maxFitnessScore", dynamicsConfigurations[i].maxFitnessScore);
    }
  }

  void readChannels(
    std::set<int>& channels)
  {
    // read CF config
    ros::NodeHandle nGlobal;

    XmlRpc::XmlRpcValue crazyflies;
    nGlobal.getParam("crazyflies", crazyflies);
    ROS_ASSERT(crazyflies.getType() == XmlRpc::XmlRpcValue::TypeArray);

    channels.clear();
    for (int32_t i = 0; i < crazyflies.size(); ++i) {
      ROS_ASSERT(crazyflies[i].getType() == XmlRpc::XmlRpcValue::TypeStruct);
      XmlRpc::XmlRpcValue crazyflie = crazyflies[i];
      int channel = crazyflie["channel"];
      channels.insert(channel);
    }
  }

private:
  std::string m_worldFrame;
  bool m_isEmergency;
  ros::ServiceServer m_serviceEmergency;
  ros::ServiceServer m_serviceStartTrajectory;
  ros::ServiceServer m_serviceTakeoff;
  ros::ServiceServer m_serviceLand;
  ros::ServiceServer m_serviceGoTo;
  ros::ServiceServer m_serviceUpdateParams;

  ros::Publisher m_pubPointCloud;
  // tf::TransformBroadcaster m_br;

  std::vector<CrazyflieGroup*> m_groups;

  ros::Subscriber m_subscribeVirtualInteractiveObject;
  Eigen::Vector3f m_lastInteractiveObjectPosition;

  int m_broadcastingNumRepeats;
  int m_broadcastingDelayBetweenRepeatsMs;

private:
  // We have two callback queues
  // 1. Fast queue handles pose and emergency callbacks. Those are high-priority and can be served quickly
  // 2. Slow queue handles all other requests.
  // Each queue is handled in its own thread. We don't want a thread per CF to make sure that the fast queue
  //  gets called frequently enough.

  ros::CallbackQueue m_queue;
  // ros::CallbackQueue m_slowQueue;
};

int main(int argc, char **argv)
{
  // raise(SIGSTOP);

  ros::init(argc, argv, "crazyflie_server");

  // ros::NodeHandle n("~");
  // std::string worldFrame;
  // n.param<std::string>("world_frame", worldFrame, "/world");
  // std::string broadcastUri;
  // n.getParam("broadcast_uri", broadcastUri);

  CrazyflieServer server;//(broadcastUri, worldFrame);

  // read CF config
  ros::NodeHandle nGlobal;

  XmlRpc::XmlRpcValue crazyflies;
  nGlobal.getParam("crazyflies", crazyflies);
  ROS_ASSERT(crazyflies.getType() == XmlRpc::XmlRpcValue::TypeArray);

  std::set<int> cfIds;
  for (int32_t i = 0; i < crazyflies.size(); ++i)
  {
    ROS_ASSERT(crazyflies[i].getType() == XmlRpc::XmlRpcValue::TypeStruct);
    XmlRpc::XmlRpcValue crazyflie = crazyflies[i];
    int id = crazyflie["id"];
    int channel = crazyflie["channel"];
    if (cfIds.find(id) != cfIds.end()) {
      ROS_FATAL("CF with the same id twice in configuration!");
      return 1;
    }
    cfIds.insert(id);
  }

  // ROS_INFO("All CFs are ready!");

  server.run();

  return 0;
}
