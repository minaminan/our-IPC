#include "so3_quadrotor/quadrotor_dynamics.hpp"
#include <quadrotor_msgs/SO3Command.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <geometry_msgs/Wrench.h>
#include <nodelet/nodelet.h>
#include <ros/ros.h>
#include <yaml-cpp/yaml.h>
#include <mutex>
#include <deque>
#include "so3_quadrotor/cf2_visual_model.hpp"
#include <std_msgs/String.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf/transform_broadcaster.h>

namespace so3_quadrotor {
    class Nodelet : public nodelet::Nodelet {
    public:
        ~Nodelet() override {
            simulation_timer.stop();
            bodyrate_sub_.shutdown();cmd_sub_.shutdown();disturbance_sub_.shutdown();
        }
    private:
        std::shared_ptr<Quadrotor> quadrotorPtr_;
        Control control_;
        Cmd cmd_;
        ros::Publisher odom_pub_, truth_odom_pub_, imu_pub_, vis_pub_;
        ros::Subscriber cmd_sub_;
        ros::Timer simulation_timer;
        tf::TransformBroadcaster tf_br_;

        // parameters
        int simulation_rate_ = 1e3;
        int odom_rate_ = 400;
        // msgs
        nav_msgs::Odometry odom_msg_;
        sensor_msgs::Imu imu_msg_;
        visualization_msgs::MarkerArray vis_msg_;
        double motor_yaw_[4] = {0, 0, 0, 0};

        // ---- CTBR rate 内环桥 ----
        // use_bodyrate=true 时消费 mavros_msgs/AttitudeTarget（IGNORE_ATTITUDE：
        // body_rate + thrust），把 our-IPC 的控制指令直接作为内环参考；
        // 默认 false 时回退到 so3_controller -> so3cmd 路径（launch 默认传 true）。
        bool use_bodyrate_ = false;
        double hover_thrust_ = 0.7;       // 仿真标定：悬停推力（归一化）
        double rate_loop_gain_ = 100.0;   // 角速度内环增益 K (1/s)
        bool bodyrate_received_ = false;
        Eigen::Vector3d omega_cmd_ = Eigen::Vector3d::Zero();
        double thrust_cmd_ = 0.0;
        ros::Subscriber bodyrate_sub_;
        std::mutex input_mutex_;
        double thrust_calibration_mass_{0},thrust_scale_{1},bodyrate_timeout_{0};
        ros::Time bodyrate_at_;
        ros::Publisher input_status_pub_;
        std::string body_frame_{"body"};
        bool profile_mode_{false},command_applied_{false};
        double command_delay_{0},state_delay_{0},visual_scale_{1},prop_radius_{.023};
        double physics_seconds_{0};
        ros::Time integration_time_,next_odom_,next_visual_;
        Eigen::Vector4d visual_phase_{Eigen::Vector4d::Zero()};
        struct PendingCommand {ros::Time at;Eigen::Vector3d rate;double thrust;};
        struct PendingState {ros::Time due;nav_msgs::Odometry odom;sensor_msgs::Imu imu;};
        std::deque<PendingCommand> commands_;
        std::deque<PendingState> states_;

        // 扰动注入（约定：force=世界系 [N]、torque=机体系 [N·m]）
        Eigen::Vector3d dist_force_w_  = Eigen::Vector3d::Zero();
        Eigen::Vector3d dist_torque_b_ = Eigen::Vector3d::Zero();
        ros::Subscriber disturbance_sub_;


        void cmd_callback(const quadrotor_msgs::SO3Command::ConstPtr &cmd_msg) {
            std::lock_guard<std::mutex> lock(input_mutex_);
            cmd_.force[0] = cmd_msg->force.x;
            cmd_.force[1] = cmd_msg->force.y;
            cmd_.force[2] = cmd_msg->force.z;
            cmd_.qx = cmd_msg->orientation.x;
            cmd_.qy = cmd_msg->orientation.y;
            cmd_.qz = cmd_msg->orientation.z;
            cmd_.qw = cmd_msg->orientation.w;
            cmd_.kR[0] = cmd_msg->kR[0];
            cmd_.kR[1] = cmd_msg->kR[1];
            cmd_.kR[2] = cmd_msg->kR[2];
            cmd_.kOm[0] = cmd_msg->kOm[0];
            cmd_.kOm[1] = cmd_msg->kOm[1];
            cmd_.kOm[2] = cmd_msg->kOm[2];
            cmd_.corrections[0] = cmd_msg->aux.kf_correction;
            cmd_.corrections[1] = cmd_msg->aux.angle_corrections[0];
            cmd_.corrections[2] = cmd_msg->aux.angle_corrections[1];
            cmd_.current_yaw = cmd_msg->aux.current_yaw;
            cmd_.use_external_yaw = cmd_msg->aux.use_external_yaw;
        }

        // CTBR rate 内环桥——接收 AttitudeTarget（PX4 offboard body_rate 模式）。
        // 只认 IGNORE_ATTITUDE（body rate + thrust）；姿态类指令暂不支持。
        void bodyrate_callback(const mavros_msgs::AttitudeTarget::ConstPtr &msg) {
            std::lock_guard<std::mutex> lock(input_mutex_);
            if(!std::isfinite(msg->thrust) || msg->thrust<0 || msg->thrust>1 ||
               !std::isfinite(msg->body_rate.x) || !std::isfinite(msg->body_rate.y) ||
               !std::isfinite(msg->body_rate.z)) return;
            const double age=(ros::Time::now()-msg->header.stamp).toSec();
            if(bodyrate_timeout_>0 && (msg->header.stamp.isZero() || age>bodyrate_timeout_ || age<-.02))return;
            if (!(msg->type_mask & mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE)) {
                ROS_WARN_ONCE("[so3_quadrotor] use_bodyrate=true，但收到非 IGNORE_ATTITUDE "
                              "指令（姿态模式），已忽略。");
                return;
            }
            commands_.push_back({ros::Time::now()+ros::Duration(command_delay_),
                Eigen::Vector3d(msg->body_rate.x,msg->body_rate.y,msg->body_rate.z),msg->thrust});
            while(commands_.size()>100)commands_.pop_front();
            bodyrate_received_ = true;
            bodyrate_at_=ros::Time::now();
        }

        // 扰动注入——force=世界系 [N]，torque=机体系 [N·m]（叠加在动力学上）
        void disturbance_callback(const geometry_msgs::Wrench::ConstPtr &msg) {
            std::lock_guard<std::mutex> lock(input_mutex_);
            dist_force_w_  = Eigen::Vector3d(msg->force.x, msg->force.y, msg->force.z);
            dist_torque_b_ = Eigen::Vector3d(msg->torque.x, msg->torque.y, msg->torque.z);
        }

        void timer_callback(const ros::TimerEvent &event) {
            std::lock_guard<std::mutex> input_lock(input_mutex_);
            if(use_bodyrate_ && bodyrate_received_ && bodyrate_timeout_>0 &&
               (ros::Time::now()-bodyrate_at_).toSec()>bodyrate_timeout_) {
                std_msgs::String status;status.data="PAUSED: bodyrate command expired";input_status_pub_.publish(status);
                ROS_ERROR_THROTTLE(1.,"[so3_quadrotor] simulation paused: bodyrate command expired");
                return; // Explicit simulation fault; never replay indefinitely.
            }
            const double step=1.0/simulation_rate_;
            const ros::Time callback_now=ros::Time::now();
            if(integration_time_.isZero())integration_time_=callback_now-ros::Duration(step);
            const double elapsed=(callback_now-integration_time_).toSec();
            int steps = 0;
            if (profile_mode_) {
                if (elapsed < 0 || elapsed > .10) {
                    std_msgs::String fault; fault.data = "PAUSED: simulation clock discontinuity";
                    input_status_pub_.publish(fault); return;
                }
                steps = std::max(0, int(std::floor(elapsed / step + 1e-6)));
            } else {
                // Non-profile mode (map_corridor / map_rc / map_random): catch up missed 1 ms
                // substeps to keep 1.0x real-time physics and prevent integration_time_ from
                // lagging behind ros::Time::now() (which previously injected unbounded delay
                // into bodyrate commands when waiting/flying under RViz load).
                if (elapsed < 0 || elapsed > .10) {
                    integration_time_ = callback_now - ros::Duration(step);
                    steps = 1;
                } else {
                    steps = std::min(100, std::max(0, int(std::floor(elapsed / step + 1e-6))));
                }
            }
            for(int substep=0;substep<steps;++substep) {
                const ros::Time cmd_clock = profile_mode_ ? integration_time_ : callback_now;
                while(!commands_.empty() && commands_.front().at<=cmd_clock) {
                    omega_cmd_=commands_.front().rate;thrust_cmd_=commands_.front().thrust;command_applied_=true;commands_.pop_front();
                }
                auto last_control = control_;
                quadrotorPtr_->setExternalWrench(dist_force_w_, dist_torque_b_);
                if (use_bodyrate_ && command_applied_) {
                    // CTBR rate 内环桥——归一化推力换算为牛顿
                    // （标定点：thrust=hover_thrust ↔ 悬停力 m*g）
                    const double calibrated_mass=thrust_calibration_mass_>0?thrust_calibration_mass_:quadrotorPtr_->config.mass;
                    const double force = calibrated_mass * quadrotorPtr_->config.g *
                                         (thrust_cmd_ / hover_thrust_)*thrust_scale_;
                    control_ = quadrotorPtr_->getControlBodyrate(omega_cmd_, force, rate_loop_gain_);
                } else {
                    control_ = quadrotorPtr_->getControl(cmd_);
                }
                for (size_t i = 0; i < 4; ++i) {
                    if (std::isnan(control_.rpm[i]))
                        control_.rpm[i] = last_control.rpm[i];
                }
                quadrotorPtr_->setInput(control_.rpm[0], control_.rpm[1], control_.rpm[2], control_.rpm[3]);
                quadrotorPtr_->step(step);
                physics_seconds_+=step;
                for(int i=0;i<4;++i)visual_phase_[i]=std::fmod(visual_phase_[i]+(i<2?-1:1)*quadrotorPtr_->state.motor_rpm[i]*2*M_PI/60*step,2*M_PI);

                integration_time_+=ros::Duration(step);
            }
            // Timestamp physics at its integration time; missed callbacks are
            // caught up in fixed substeps, not disguised as slower dynamics.
            const ros::Time tnow=profile_mode_?integration_time_:callback_now;
            while(!states_.empty() && states_.front().due<=callback_now) {
                odom_pub_.publish(states_.front().odom);imu_pub_.publish(states_.front().imu);states_.pop_front();
            }
            if(next_odom_.isZero() || tnow>=next_odom_) {
                if(next_odom_.isZero())next_odom_=tnow;
                do{next_odom_+=ros::Duration(1.0/odom_rate_);}while(next_odom_<=tnow);
                const Eigen::Vector3d &pos = quadrotorPtr_->getPos();
                const Eigen::Vector3d &vel = quadrotorPtr_->getVel();
                const Eigen::Vector3d &acc = quadrotorPtr_->getAcc();
                const Eigen::Quaterniond &quat = quadrotorPtr_->getQuat();
                const Eigen::Vector3d &omega = quadrotorPtr_->getOmega();
                // tf
                tf::Transform transform;
                transform.setOrigin(tf::Vector3(pos.x(), pos.y(), pos.z()));
                transform.setRotation(tf::Quaternion(quat.x(), quat.y(), quat.z(), quat.w()));
                tf_br_.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "world", body_frame_));
                // odom
                odom_msg_.header.stamp = tnow;
                odom_msg_.pose.pose.position.x = pos(0);
                odom_msg_.pose.pose.position.y = pos(1);
                odom_msg_.pose.pose.position.z = pos(2);
                odom_msg_.pose.pose.orientation.x = quat.x();
                odom_msg_.pose.pose.orientation.y = quat.y();
                odom_msg_.pose.pose.orientation.z = quat.z();
                odom_msg_.pose.pose.orientation.w = quat.w();

                odom_msg_.twist.twist.linear.x = vel(0);
                odom_msg_.twist.twist.linear.y = vel(1);
                odom_msg_.twist.twist.linear.z = vel(2);

                odom_msg_.twist.twist.angular.x = omega(0);
                odom_msg_.twist.twist.angular.y = omega(1);
                odom_msg_.twist.twist.angular.z = omega(2);
                truth_odom_pub_.publish(odom_msg_);
                // Odom carries world velocity; body angular velocity is explicit below.
                // imu
                imu_msg_.header.stamp = tnow;
                imu_msg_.orientation.x = quat.x();
                imu_msg_.orientation.y = quat.y();
                imu_msg_.orientation.z = quat.z();
                imu_msg_.orientation.w = quat.w();

                imu_msg_.angular_velocity.x = omega(0);
                imu_msg_.angular_velocity.y = omega(1);
                imu_msg_.angular_velocity.z = omega(2);

                Eigen::Vector3d g(0, 0, quadrotorPtr_->config.g);
                Eigen::Vector3d acc_with_g = acc + g;

                Eigen::Vector3d acc_with_g_b = quat.toRotationMatrix().transpose() * acc_with_g;

                imu_msg_.linear_acceleration.x = acc_with_g_b[0];
                imu_msg_.linear_acceleration.y = acc_with_g_b[1];
                imu_msg_.linear_acceleration.z = acc_with_g_b[2];
                states_.push_back({tnow+ros::Duration(state_delay_),odom_msg_,imu_msg_});
                if(state_delay_<=0){odom_pub_.publish(odom_msg_);imu_pub_.publish(imu_msg_);states_.pop_back();}
                if(profile_mode_) {
                    if(next_visual_.isZero() || tnow>=next_visual_) {
                        next_visual_=tnow+ros::Duration(1./30);
                        vis_pub_.publish(cf2Visual(pos,quat,visual_phase_,quadrotorPtr_->config.arm_length,prop_radius_,visual_scale_,tnow));
                    }
                    return;
                }
                // drone visualization
                std::vector<Eigen::Vector3d> propellers;
                propellers.emplace_back(0, +quadrotorPtr_->config.arm_length / 2, 0.02);
                propellers.emplace_back(0, -quadrotorPtr_->config.arm_length / 2, 0.02);
                propellers.emplace_back(-quadrotorPtr_->config.arm_length / 2, 0, 0.02);
                propellers.emplace_back(+quadrotorPtr_->config.arm_length / 2, 0, 0.02);
                for (size_t i = 0; i < 4; ++i) {
                    double rpm = quadrotorPtr_->state.motor_rpm.coeff(i);
                    if (i / 2) {
                        motor_yaw_[i] += rpm * 2 * M_PI / 60 / odom_rate_;
                    } else {
                        motor_yaw_[i] -= rpm * 2 * M_PI / 60 / odom_rate_;
                    }
                    motor_yaw_[i] = std::fmod(motor_yaw_[i], 2 * M_PI);
                    Eigen::Quaterniond quat_propeller = quat * uav_utils::ypr_to_quaternion(
                            Eigen::Vector3d(motor_yaw_[i], 0, 0));
                    Eigen::Vector3d pos_propeller = pos + quat.toRotationMatrix() * propellers[i];

                    vis_msg_.markers[i].pose.position.x = pos_propeller(0);
                    vis_msg_.markers[i].pose.position.y = pos_propeller(1);
                    vis_msg_.markers[i].pose.position.z = pos_propeller(2);
                    vis_msg_.markers[i].pose.orientation.x = quat_propeller.x();
                    vis_msg_.markers[i].pose.orientation.y = quat_propeller.y();
                    vis_msg_.markers[i].pose.orientation.z = quat_propeller.z();
                    vis_msg_.markers[i].pose.orientation.w = quat_propeller.w();
                }
                for (size_t i = 4; i < vis_msg_.markers.size(); ++i) {
                    vis_msg_.markers[i].pose = odom_msg_.pose.pose;
                    vis_msg_.markers[i].id = i;
                }
                vis_pub_.publish(vis_msg_);
            }
        }

    public:
        void onInit(void) {
            ros::NodeHandle nh(getMTPrivateNodeHandle());
            // parameters
            double init_x=0, init_y=0, init_z=1, init_yaw=0;
            nh.getParam("init_x", init_x);
            nh.getParam("init_y", init_y);
            nh.getParam("init_z", init_z);
            nh.getParam("init_yaw", init_yaw);
            // config of quadrotor
            Config config{};
            nh.getParam("g", config.g);
            nh.getParam("mass", config.mass);
            double Ixx=0, Iyy=0, Izz=0;
            nh.getParam("Ixx", Ixx);
            nh.getParam("Iyy", Iyy);
            nh.getParam("Izz", Izz);
            config.J = Eigen::Vector3d(Ixx, Iyy, Izz).asDiagonal();
            nh.getParam("kf", config.kf);
            double prop_radius=.062;
            nh.getParam("prop_radius", prop_radius);
            config.km = 0.07 * (3 * prop_radius) * config.kf;
            nh.getParam("arm_length", config.arm_length);
            nh.getParam("motor_time_constant", config.motor_time_constant);
            nh.getParam("max_rpm", config.max_rpm);
            nh.getParam("min_rpm", config.min_rpm);
            nh.getParam("simulation_rate", simulation_rate_);
            nh.getParam("odom_rate", odom_rate_);
            // 阶段 3：rate 内环桥参数
            nh.getParam("use_bodyrate", use_bodyrate_);
            nh.getParam("hover_thrust", hover_thrust_);
            nh.getParam("rate_loop_gain", rate_loop_gain_);
            std::string model_profile;
            if(nh.getParam("model_profile",model_profile) && !model_profile.empty()) {
                profile_mode_=true;
                const auto profile=YAML::LoadFile(model_profile),p=profile["plant"];
                const auto scenarios=profile["scenario_defaults"];
                command_delay_=scenarios["command_delay_s"]?scenarios["command_delay_s"].as<double>():0.;
                state_delay_=scenarios["state_delay_s"]?scenarios["state_delay_s"].as<double>():0.;
                if(command_delay_<0 || command_delay_>.1 || state_delay_<0 || state_delay_>.1)
                    throw std::invalid_argument("simulation delays must be in [0,0.1] seconds");
                if(p["prop_radius"])prop_radius=p["prop_radius"].as<double>();
                if(p["linear_drag_body"])for(int i=0;i<3;++i)config.linear_drag_body[i]=p["linear_drag_body"][i].as<double>();
                if(p["wind_world_m_s"])for(int i=0;i<3;++i)config.wind_world[i]=p["wind_world_m_s"][i].as<double>();
                if(p["quadratic_drag_coefficient"])config.quadratic_drag_coefficient=p["quadratic_drag_coefficient"].as<double>();
                if(!config.linear_drag_body.allFinite() || (config.linear_drag_body.array()<0).any() ||
                   !config.wind_world.allFinite() || config.quadratic_drag_coefficient<0)
                    throw std::invalid_argument("invalid aerodynamic model");
                nh.param("visual_scale",visual_scale_,1.);prop_radius_=prop_radius;
                if(!std::isfinite(visual_scale_) || visual_scale_<=0)throw std::invalid_argument("invalid visual scale");
                nh.setParam("effective_command_delay_s",command_delay_);nh.setParam("effective_state_delay_s",state_delay_);
                nh.setParam("effective_visual_scale",visual_scale_);
                thrust_calibration_mass_=p["mass_kg"].as<double>();config.mass=thrust_calibration_mass_;
                hover_thrust_=p["hover_u"].as<double>();
                config.J=Eigen::Vector3d(p["inertia"][0].as<double>(),p["inertia"][1].as<double>(),p["inertia"][2].as<double>()).asDiagonal();
                config.kf=p["kf"].as<double>();config.km=p["km"].as<double>();
                config.arm_length=p["arm_length"].as<double>();config.motor_time_constant=p["motor_time_constant"].as<double>();
                config.max_rpm=p["max_rpm"].as<double>();config.min_rpm=p["min_rpm"].as<double>();
                rate_loop_gain_=profile["scenario_defaults"]["rate_loop_gain"].as<double>();
                double mass_scale=1.;nh.param("mass_scale",mass_scale,1.);nh.param("thrust_scale",thrust_scale_,1.);
                if(mass_scale<=0 || thrust_scale_<=0 || !std::isfinite(mass_scale) || !std::isfinite(thrust_scale_))
                    throw std::invalid_argument("invalid independent plant mismatch");
                config.mass*=mass_scale;
                nh.setParam("effective_mass_kg",config.mass);nh.setParam("effective_hover_u",hover_thrust_);
                nh.setParam("effective_km",config.km);nh.setParam("effective_rate_loop_gain",rate_loop_gain_);
                nh.setParam("mass",config.mass);nh.setParam("Ixx",config.J(0,0));nh.setParam("Iyy",config.J(1,1));nh.setParam("Izz",config.J(2,2));
                nh.setParam("kf",config.kf);nh.setParam("km",config.km);nh.setParam("arm_length",config.arm_length);
                nh.setParam("motor_time_constant",config.motor_time_constant);nh.setParam("min_rpm",config.min_rpm);nh.setParam("max_rpm",config.max_rpm);
                nh.setParam("hover_thrust",hover_thrust_);nh.setParam("rate_loop_gain",rate_loop_gain_);
            }
            nh.param("bodyrate_timeout_s",bodyrate_timeout_,0.);
            nh.param<std::string>("body_frame",body_frame_,"body");
            input_status_pub_=nh.advertise<std_msgs::String>("bodyrate_status",1,true);

            quadrotorPtr_ = std::make_shared<Quadrotor>(config);
            quadrotorPtr_->setPos(Eigen::Vector3d(init_x, init_y, init_z));
            quadrotorPtr_->setYpr(Eigen::Vector3d(init_yaw, 0, 0));
            double rpm = sqrt(config.mass * config.g / 4 / config.kf);
            quadrotorPtr_->setRpm(Eigen::Vector4d(rpm, rpm, rpm, rpm));

            Eigen::Quaterniond quat = uav_utils::ypr_to_quaternion(Eigen::Vector3d(init_yaw, 0, 0));
            cmd_.force[2] = config.mass * config.g;
            cmd_.qw = quat.w();
            cmd_.qx = quat.x();
            cmd_.qy = quat.y();
            cmd_.qz = quat.z();

            odom_pub_ = nh.advertise<nav_msgs::Odometry>("odom", 100);
            truth_odom_pub_=nh.advertise<nav_msgs::Odometry>("truth_odom",10);
            imu_pub_ = nh.advertise<sensor_msgs::Imu>("imu", 10);
            vis_pub_ = nh.advertise<visualization_msgs::MarkerArray>("vis", 10);
            cmd_sub_ = nh.subscribe<quadrotor_msgs::SO3Command>("so3cmd", 10, &Nodelet::cmd_callback, this,
                                                                ros::TransportHints().tcpNoDelay());
            bodyrate_sub_ = nh.subscribe<mavros_msgs::AttitudeTarget>("bodyrate", 10, &Nodelet::bodyrate_callback, this,
                                                                      ros::TransportHints().tcpNoDelay());
            disturbance_sub_ = nh.subscribe<geometry_msgs::Wrench>("disturbance", 10, &Nodelet::disturbance_callback, this);
            simulation_timer = nh.createTimer(ros::Duration(1.0 / simulation_rate_), &Nodelet::timer_callback, this);
            if (use_bodyrate_) {
                NODELET_INFO("[so3_quadrotor] rate 内环桥已启用（use_bodyrate=true）："
                             "消费 bodyrate 话题的 AttitudeTarget，hover_thrust=%.2f，K=%.1f",
                             hover_thrust_, rate_loop_gain_);
            }

            odom_msg_.header.frame_id = "world";
            odom_msg_.child_frame_id = body_frame_;
            imu_msg_.header.frame_id = body_frame_;
            vis_msg_.markers.resize(4);
            visualization_msgs::Marker propeller;
            propeller.header.frame_id = "world";
            propeller.type = visualization_msgs::Marker::CYLINDER;
            propeller.action = visualization_msgs::Marker::ADD;
            propeller.scale.x = 2 * prop_radius;
            propeller.scale.y = 0.1 * prop_radius;
            propeller.scale.z = 0.05 * prop_radius;
            propeller.color.a = 1;
            propeller.color.r = 1;
            propeller.color.g = 0.5;
            propeller.color.b = 0;
            for (size_t i = 0; i < 4; ++i) {
                vis_msg_.markers[i] = propeller;
                vis_msg_.markers[i].id = i;
            }
            visualization_msgs::Marker drone_body = propeller;
            drone_body.type = visualization_msgs::Marker::SPHERE;
            drone_body.color.g = 0.7;
            drone_body.scale.x = config.arm_length;
            drone_body.scale.y = 0.1 * config.arm_length;
            drone_body.scale.z = 0.05 * config.arm_length;
            vis_msg_.markers.push_back(drone_body);
            drone_body.scale.y = config.arm_length;
            drone_body.scale.x = 0.1 * config.arm_length;
            vis_msg_.markers.push_back(drone_body);
        };
    };

} // so3_quadrotor

#include <pluginlib/class_list_macros.h>

PLUGINLIB_EXPORT_CLASS(so3_quadrotor::Nodelet, nodelet::Nodelet);
