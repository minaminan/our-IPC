#!/usr/bin/env python3

import json
import math
import threading
import time

import rosgraph
import rospy
import tf2_ros
from crazyswarm.msg import FullState, GenericLogData, Position
from mavros_msgs.msg import AttitudeTarget
from crazyswarm.srv import Land, NotifySetpointsStop
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Bool, Empty as EmptyMsg, String
from std_srvs.srv import Empty, SetBool, SetBoolResponse, Trigger, TriggerResponse


class EgoCrazyswarmBridge:
    SERVER_MONITORED_STATES = (
        "WAITING_FOR_TRAJECTORY",
        "TRACKING",
        "HOLDING",
        "LAND_REQUESTED",
        "LANDING",
        "LANDING_UNCONFIRMED",
        "LAND_FAILED",
    )
    SHUTDOWN_SAFE_STATES = (
        "SHADOW",
        "IDLE",
        "MOTOR_STOP_SENT_UNVERIFIED",
        "EMERGENCY",
    )

    def __init__(self):
        self._lock = threading.RLock()
        self._mode = rospy.get_param("~mode", "position").strip().lower()
        if self._mode not in ("position", "full_state", "bodyrate"):
            raise rospy.ROSInitException("~mode must be 'position' or 'full_state'")

        self._shadow = bool(rospy.get_param("~shadow_mode", True))
        if rospy.get_param("/use_sim_time", False) and not self._shadow:
            raise rospy.ROSInitException(
                "live bridge refuses /use_sim_time because its output timer requires wall time"
            )
        self._require_deadman = bool(rospy.get_param("~require_deadman", True))
        self._command_topic = rospy.get_param("~command_topic", "/planning/pos_cmd")
        self._odom_topic = rospy.get_param("~odom_topic", "/mocap/odom")
        self._deadman_topic = rospy.get_param(
            "~deadman_topic", "/ego_crazyswarm_bridge/deadman"
        )
        self._cf_prefix = "/" + rospy.get_param("~cf_prefix", "/cf2").strip("/")
        self._crazyswarm_server_node = self._normalise_ros_name(
            rospy.get_param("~crazyswarm_server_node", "/crazyswarm_server")
        )
        self._expected_frame = self._normalise_frame(
            rospy.get_param("~expected_frame", "world")
        )
        self._require_crazyswarm_tf = bool(
            rospy.get_param("~require_crazyswarm_tf", True)
        )
        self._crazyswarm_child_frame = self._normalise_frame(
            rospy.get_param("~crazyswarm_child_frame", self._cf_prefix)
        )

        self._output_rate = self._positive_param("~output_rate", 50.0)
        self._status_rate = self._positive_param("~status_rate", 5.0)
        self._command_timeout = self._positive_param("~command_timeout", 0.25)
        self._odom_timeout = self._positive_param("~odom_timeout", 0.20)
        self._deadman_timeout = self._positive_param("~deadman_timeout", 0.30)
        self._service_timeout = self._positive_param("~service_timeout", 1.0)
        self._setpoint_drain_time = self._nonnegative_param(
            "~setpoint_drain_time", 0.10
        )
        self._server_disconnect_timeout = self._positive_param(
            "~server_disconnect_timeout", 0.20
        )
        self._server_graph_check_rate = self._positive_param(
            "~server_graph_check_rate", 10.0
        )
        self._server_graph_timeout = self._positive_param(
            "~server_graph_timeout", 0.50
        )
        self._maximum_header_age = self._positive_param("~maximum_header_age", 0.50)
        self._maximum_future_stamp = self._nonnegative_param(
            "~maximum_future_stamp", 0.10
        )
        self._crazyswarm_tf_timeout = self._positive_param(
            "~crazyswarm_tf_timeout", 0.20
        )
        self._maximum_crazyswarm_tf_error = self._positive_param(
            "~maximum_crazyswarm_tf_position_error", 0.15
        )
        self._maximum_crazyswarm_tf_yaw_error = self._positive_param(
            "~maximum_crazyswarm_tf_yaw_error", 0.35
        )
        self._require_crazyswarm_log = bool(
            rospy.get_param("~require_crazyswarm_log", True)
        )
        self._crazyswarm_log_topic = rospy.get_param(
            "~crazyswarm_log_topic", self._cf_prefix + "/log1"
        )
        self._crazyswarm_log_timeout = self._positive_param(
            "~crazyswarm_log_timeout", 0.30
        )
        self._maximum_estimator_log_age = self._positive_param(
            "~maximum_estimator_log_age", 0.40
        )
        self._maximum_estimator_position_error = self._positive_param(
            "~maximum_estimator_position_error", 0.20
        )

        self._geofence_min = self._vector_param("~geofence_min", [-4.0, -4.0, 0.2])
        self._geofence_max = self._vector_param("~geofence_max", [4.0, 4.0, 1.2])
        self._geofence_configured = bool(
            rospy.get_param("~geofence_configured", False)
        )
        if any(low >= high for low, high in zip(self._geofence_min, self._geofence_max)):
            raise rospy.ROSInitException("every geofence_min value must be below geofence_max")

        self._minimum_tracking_altitude = self._nonnegative_param(
            "~minimum_tracking_altitude", 0.30
        )
        self._maximum_velocity = self._positive_param("~maximum_velocity", 0.50)
        self._maximum_acceleration = self._positive_param("~maximum_acceleration", 0.80)
        self._maximum_position_error = self._positive_param(
            "~maximum_command_position_error", 0.75
        )
        self._shadow_validate_tracking_error = bool(
            rospy.get_param("~shadow_validate_tracking_error", False)
        )
        self._maximum_command_jump = self._positive_param(
            "~maximum_command_jump", 0.20
        )
        self._maximum_yaw_rate = self._positive_param("~maximum_yaw_rate", 1.0)
        # Mode-2 (bodyrate) parameters: the bridge forwards the our-IPC rate+thrust
        # command to the CF <prefix>/cmd_bodyrate topic after validation.
        self._attitude_topic = rospy.get_param(
            "~attitude_topic", "/planning/attitude_cmd"
        )
        self._maximum_body_rate = self._positive_param("~maximum_body_rate", 6.0)
        self._minimum_thrust = self._nonnegative_param("~minimum_thrust", 0.05)
        self._maximum_thrust = self._positive_param("~maximum_thrust", 0.90)
        self._hold_thrust = self._positive_param("~hold_thrust", 0.50)
        if self._minimum_thrust >= self._maximum_thrust:
            raise rospy.ROSInitException("~minimum_thrust must be below ~maximum_thrust")
        if not self._minimum_thrust <= self._hold_thrust <= self._maximum_thrust:
            raise rospy.ROSInitException(
                "~hold_thrust must lie inside [minimum_thrust, maximum_thrust]"
            )
        self._takeover_max_position_error = self._positive_param(
            "~takeover_max_position_error", 0.10
        )
        self._takeover_max_yaw_error = self._positive_param(
            "~takeover_max_yaw_error", 0.35
        )
        if self._takeover_max_yaw_error > math.pi:
            raise rospy.ROSInitException("~takeover_max_yaw_error cannot exceed pi")
        self._takeover_max_speed = self._positive_param("~takeover_max_speed", 0.15)
        self._takeover_wait_timeout = self._positive_param(
            "~takeover_wait_timeout", 15.0
        )
        self._hold_land_timeout = self._positive_param("~hold_land_timeout", 1.0)
        self._minimum_valid_odom_altitude = self._finite_param(
            "~minimum_valid_odom_altitude", -0.10
        )
        self._maximum_odometry_speed = self._positive_param(
            "~maximum_odometry_speed", 1.00
        )
        self._maximum_odom_jump = self._positive_param("~maximum_odom_jump", 0.20)

        self._land_height = self._nonnegative_param("~land_height", 0.04)
        self._land_duration = self._positive_param("~land_duration", 2.5)
        self._landing_confirmation_timeout = self._positive_param(
            "~landing_confirmation_timeout", 5.0
        )
        self._landing_altitude_tolerance = self._positive_param(
            "~landing_altitude_tolerance", 0.10
        )
        self._landing_speed_tolerance = self._positive_param(
            "~landing_speed_tolerance", 0.15
        )
        self._touchdown_confirmation_duration = self._positive_param(
            "~touchdown_confirmation_duration", 0.50
        )
        self._touchdown_position_tolerance = self._positive_param(
            "~touchdown_position_tolerance", 0.05
        )
        if self._touchdown_confirmation_duration > self._landing_confirmation_timeout:
            raise rospy.ROSInitException(
                "~touchdown_confirmation_duration cannot exceed ~landing_confirmation_timeout"
            )
        self._notify_valid_ms = int(rospy.get_param("~notify_valid_millisecs", 100))
        if self._notify_valid_ms < 0:
            raise rospy.ROSInitException("~notify_valid_millisecs cannot be negative")
        self._motor_stop_repeat_count = int(
            rospy.get_param("~motor_stop_repeat_count", 3)
        )
        if self._motor_stop_repeat_count <= 0:
            raise rospy.ROSInitException("~motor_stop_repeat_count must be positive")
        self._motor_stop_repeat_interval = self._nonnegative_param(
            "~motor_stop_repeat_interval", 0.02
        )

        self._latest_cmd = None
        self._latest_odom = None
        self._valid_odom = None
        self._cmd_received_at = None
        self._odom_received_at = None
        self._valid_odom_received_at = None
        self._deadman_received_at = None
        self._deadman_asserted = False
        self._command_stamp_validation = (False, "no EGO command received")
        self._latest_attitude = None
        self._attitude_received_at = None
        self._attitude_stamp_validation = (False, "no attitude command received")
        self._last_attitude_stamp = None
        self._odom_message_validation = (False, "no odometry received")
        self._last_command_stamp = None
        self._last_odom_stamp = None
        self._last_valid_odom_position = None
        self._last_accepted_cmd_position = None
        self._hold_setpoint = None
        self._hold_started_at = None
        self._tracking_enabled = False
        # Until the first validated bodyrate command is sent, the high-level
        # commander still owns the aircraft. A zero-rate, fixed-thrust packet
        # would steal control without an attitude or position hold loop.
        self._bodyrate_entry_state="IDLE"
        self._bodyrate_entry_confirmed=False
        self._bodyrate_entry_ever_confirmed=False
        self._bodyrate_control_started = False
        # The dedicated reference launch requires the server's guarded
        # bodyrate session; entering this session does not send a setpoint.
        self._bodyrate_handoff_enabled = bool(
            rospy.get_param("~bodyrate_handoff_enabled", False)
        )
        self._bodyrate_handoff_done = False
        self._server_landing_stage = "UNKNOWN"
        self._server_landing_stage_received_at = None
        self._output_suppressed = False
        self._landing_transition_active = False
        self._landing_generation = 0
        self._active_landing_token = None
        self._landing_attempt_started_suppressed = False
        self._landing_attempt_origin_state = None
        self._landing_command_sent_at = None
        self._touchdown_candidate_since = None
        self._touchdown_candidate_position = None
        self._emergency_latched = False
        self._server_disconnected_at = None
        self._server_disconnect_recovery_blocked = False
        self._server_graph_received_at = None
        self._server_graph_validation = (
            False,
            "Crazyswarm ROS graph has not been checked",
        )
        self._takeover_wait_started_at = None
        self._takeover_wait_baseline_received_at = None
        self._takeover_wait_baseline_trajectory_id = None
        self._latest_crazyswarm_log_position = None
        self._crazyswarm_log_received_at = None
        self._crazyswarm_log_validation = (False, "no Crazyswarm estimator log received")
        self._state = "SHADOW" if self._shadow else "IDLE"
        self._reason = (
            "preview only"
            if self._shadow
            else "waiting for takeoff and explicit takeover preparation"
        )

        self._actual_position_pub = rospy.Publisher(
            self._cf_prefix + "/cmd_position", Position, queue_size=1
        )
        self._actual_full_state_pub = rospy.Publisher(
            self._cf_prefix + "/cmd_full_state", FullState, queue_size=1
        )
        self._actual_bodyrate_pub = rospy.Publisher(
            self._cf_prefix + "/cmd_bodyrate", AttitudeTarget, queue_size=1
        )
        self._preview_bodyrate_pub = rospy.Publisher(
            "~preview_bodyrate", AttitudeTarget, queue_size=1
        )
        self._cmd_stop_pub = rospy.Publisher(
            self._cf_prefix + "/cmd_stop", EmptyMsg, queue_size=1
        )
        self._preview_position_pub = rospy.Publisher(
            "~preview_position", Position, queue_size=1
        )
        self._preview_full_state_pub = rospy.Publisher(
            "~preview_full_state", FullState, queue_size=1
        )
        self._state_pub = rospy.Publisher("~state", String, queue_size=1, latch=True)
        self._status_pub = rospy.Publisher("~status", String, queue_size=1)

        self._notify_service_name = self._cf_prefix + "/notify_setpoints_stop"
        self._land_service_name = self._cf_prefix + "/land"
        self._emergency_service_name = "/emergency"
        self._notify_proxy = rospy.ServiceProxy(
            self._notify_service_name, NotifySetpointsStop
        )
        self._land_proxy = rospy.ServiceProxy(self._land_service_name, Land)
        self._begin_bodyrate_service_name = self._cf_prefix + "/begin_bodyrate"
        self._begin_bodyrate_proxy = rospy.ServiceProxy(self._begin_bodyrate_service_name, Trigger)
        self._emergency_proxy = rospy.ServiceProxy(self._emergency_service_name, Empty)
        self._ros_master = rosgraph.Master(rospy.get_name())

        self._tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(2.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer)

        rospy.Subscriber(
            self._command_topic, PositionCommand, self._command_callback, queue_size=1
        )
        rospy.Subscriber(self._odom_topic, Odometry, self._odom_callback, queue_size=1)
        rospy.Subscriber(
            self._attitude_topic, AttitudeTarget, self._attitude_callback, queue_size=1
        )
        rospy.Subscriber(
            self._crazyswarm_log_topic,
            GenericLogData,
            self._crazyswarm_log_callback,
            queue_size=1,
        )
        rospy.Subscriber(self._deadman_topic, Bool, self._deadman_callback, queue_size=1)
        rospy.Subscriber(self._cf_prefix + "/landing_status", String,
                         self._server_landing_callback, queue_size=10)
        rospy.Subscriber(rospy.get_param("~bodyrate_safety_topic", "/our_ipc/bodyrate_safety"),
                         String, self._bodyrate_safety_callback, queue_size=1)
        rospy.Subscriber(self._cf_prefix+"/bodyrate_fault",String,self._bodyrate_safety_callback,queue_size=10)
        rospy.Subscriber(self._cf_prefix+"/bodyrate_entry_status",String,self._flight_entry_status_callback,queue_size=10)
        rospy.Service("~enable", SetBool, self._enable_callback)
        rospy.Service("~prepare_takeover", Trigger, self._prepare_takeover_callback)
        rospy.Service("~land", Trigger, self._land_callback)
        rospy.Service(
            "~stop_after_touchdown", Trigger, self._stop_after_touchdown_callback
        )
        rospy.Service("~emergency", Trigger, self._emergency_callback)

        self._command_timer = rospy.Timer(
            rospy.Duration(1.0 / self._output_rate), self._command_timer_callback
        )
        self._status_timer = rospy.Timer(
            rospy.Duration(1.0 / self._status_rate), self._status_timer_callback
        )
        self._server_graph_timer = rospy.Timer(
            rospy.Duration(1.0 / self._server_graph_check_rate),
            self._server_graph_timer_callback,
        )
        rospy.on_shutdown(self._shutdown_callback)
        self._publish_state_locked()

        rospy.logwarn(
            "EGO-Crazyswarm bridge started: mode=%s shadow_mode=%s output=%s",
            self._mode,
            self._shadow,
            self._cf_prefix,
        )
        if self._shadow:
            rospy.logwarn("Shadow mode is active: no Crazyflie setpoints will be published")

    @staticmethod
    def _normalise_frame(frame):
        return str(frame).strip().lstrip("/")

    @staticmethod
    def _normalise_ros_name(name):
        return "/" + str(name).strip("/")

    @staticmethod
    def _norm(values):
        return math.sqrt(sum(value * value for value in values))

    @staticmethod
    def _finite(values):
        return all(math.isfinite(value) for value in values)

    @staticmethod
    def _age(received_at, now):
        return None if received_at is None else max(0.0, now - received_at)

    @staticmethod
    def _angle_error(first, second):
        return abs(math.atan2(math.sin(first - second), math.cos(first - second)))

    @staticmethod
    def _yaw_from_quaternion(quaternion):
        quaternion_norm = math.sqrt(
            quaternion.x * quaternion.x
            + quaternion.y * quaternion.y
            + quaternion.z * quaternion.z
            + quaternion.w * quaternion.w
        )
        if quaternion_norm == 0.0:
            return 0.0
        qx = quaternion.x / quaternion_norm
        qy = quaternion.y / quaternion_norm
        qz = quaternion.z / quaternion_norm
        qw = quaternion.w / quaternion_norm
        sin_yaw = 2.0 * (qw * qz + qx * qy)
        cos_yaw = 1.0 - 2.0 * (qy * qy + qz * qz)
        return math.atan2(sin_yaw, cos_yaw)

    @staticmethod
    def _positive_param(name, default):
        value = float(rospy.get_param(name, default))
        if not math.isfinite(value) or value <= 0.0:
            raise rospy.ROSInitException("{} must be finite and positive".format(name))
        return value

    @staticmethod
    def _nonnegative_param(name, default):
        value = float(rospy.get_param(name, default))
        if not math.isfinite(value) or value < 0.0:
            raise rospy.ROSInitException("{} must be finite and nonnegative".format(name))
        return value

    @staticmethod
    def _finite_param(name, default):
        value = float(rospy.get_param(name, default))
        if not math.isfinite(value):
            raise rospy.ROSInitException("{} must be finite".format(name))
        return value

    @staticmethod
    def _vector_param(name, default):
        value = rospy.get_param(name, default)
        if not isinstance(value, list) or len(value) != 3:
            raise rospy.ROSInitException("{} must contain exactly three values".format(name))
        result = [float(component) for component in value]
        if not all(math.isfinite(component) for component in result):
            raise rospy.ROSInitException("{} must contain finite values".format(name))
        return result

    def _command_callback(self, msg):
        with self._lock:
            self._latest_cmd = msg
            self._cmd_received_at = time.monotonic()
            valid, reason = self._validate_header_stamp_locked(
                msg.header.stamp, self._last_command_stamp, "command"
            )
            self._command_stamp_validation = (valid, reason)
            if valid:
                self._last_command_stamp = msg.header.stamp

    def _attitude_callback(self, msg):
        with self._lock:
            self._latest_attitude = msg
            self._attitude_received_at = time.monotonic()
            valid, reason = self._validate_header_stamp_locked(
                msg.header.stamp, self._last_attitude_stamp, "attitude command"
            )
            self._attitude_stamp_validation = (valid, reason)
            if valid:
                self._last_attitude_stamp = msg.header.stamp

    def _odom_callback(self, msg):
        with self._lock:
            self._latest_odom = msg
            self._odom_received_at = time.monotonic()
            valid, reason = self._validate_odom_message_locked(msg)
            self._odom_message_validation = (valid, reason)
            if valid:
                self._valid_odom = msg
                self._valid_odom_received_at = self._odom_received_at
                self._last_odom_stamp = msg.header.stamp
                position = msg.pose.pose.position
                self._last_valid_odom_position = [position.x, position.y, position.z]

    def _deadman_callback(self, msg):
        with self._lock:
            self._deadman_asserted = bool(msg.data)
            self._deadman_received_at = time.monotonic()
            if self._tracking_enabled and not self._deadman_asserted:
                self._enter_hold_locked("deadman released")

    def _crazyswarm_log_callback(self, msg):
        with self._lock:
            self._crazyswarm_log_received_at = time.monotonic()
            if len(msg.values) != 3:
                self._crazyswarm_log_validation = (
                    False,
                    "Crazyswarm estimator log must contain exactly x, y, z",
                )
                return
            position = [float(value) for value in msg.values]
            if not self._finite(position):
                self._crazyswarm_log_validation = (
                    False,
                    "Crazyswarm estimator log contains NaN or Inf",
                )
                return
            self._latest_crazyswarm_log_position = position
            self._crazyswarm_log_validation = (True, "ok")

    @staticmethod
    def _graph_resource_has_node(resources, resource_name, node_name):
        for candidate_name, nodes in resources:
            if candidate_name == resource_name and node_name in nodes:
                return True
        return False

    def _server_graph_timer_callback(self, _event):
        if self._mode == "position":
            selected_command_topic = self._cf_prefix + "/cmd_position"
        elif self._mode == "full_state":
            selected_command_topic = self._cf_prefix + "/cmd_full_state"
        else:
            selected_command_topic = self._cf_prefix + "/cmd_bodyrate"
        required_resources = (
            ("subscriber", selected_command_topic),
            ("subscriber", self._cf_prefix + "/cmd_stop"),
            ("publisher", self._crazyswarm_log_topic),
            ("service", self._notify_service_name),
            ("service", self._land_service_name),
            ("service", self._emergency_service_name),
        )

        try:
            publishers, subscribers, services = self._ros_master.getSystemState()
            graph_groups = {
                "publisher": publishers,
                "subscriber": subscribers,
                "service": services,
            }
            missing = [
                "{} {}".format(kind, resource)
                for kind, resource in required_resources
                if not self._graph_resource_has_node(
                    graph_groups[kind], resource, self._crazyswarm_server_node
                )
            ]

            server_param_prefix = self._crazyswarm_server_node.rstrip("/")
            server_params = rospy.get_param(server_param_prefix, {})
            log_variables = server_params.get(
                "genericLogTopic_log1_Variables"
            )
            enable_logging = server_params.get("enable_logging")
            enable_logging_pose = server_params.get("enable_logging_pose")
            if log_variables != [
                "stateEstimate.x",
                "stateEstimate.y",
                "stateEstimate.z",
            ]:
                missing.append("log1 schema stateEstimate.x/y/z")
            if enable_logging is not True:
                missing.append("enable_logging=true")
            if enable_logging_pose is not False:
                missing.append("enable_logging_pose=false")

            validation = (
                not missing,
                "ok"
                if not missing
                else "Crazyswarm graph/config mismatch: {}".format(
                    ", ".join(missing)
                ),
            )
        except Exception as exc:
            with self._lock:
                if self._server_graph_received_at is None:
                    self._server_graph_validation = (
                        False,
                        "cannot inspect Crazyswarm ROS graph: {}".format(exc),
                    )
            return

        with self._lock:
            self._server_graph_received_at = time.monotonic()
            self._server_graph_validation = validation

    def _validate_header_stamp_locked(self, stamp, previous_stamp, label):
        if stamp == rospy.Time(0):
            return False, "{} header stamp is zero".format(label)
        ros_now = rospy.Time.now()
        age = (ros_now - stamp).to_sec()
        if age > self._maximum_header_age:
            return False, "{} header stamp is stale".format(label)
        if age < -self._maximum_future_stamp:
            return False, "{} header stamp is in the future".format(label)
        if previous_stamp is not None and stamp <= previous_stamp:
            return False, "{} header stamp is not increasing".format(label)
        return True, "ok"

    def _validate_current_stamp_locked(self, stamp, label):
        if stamp == rospy.Time(0):
            return False, "{} header stamp is zero".format(label)
        age = (rospy.Time.now() - stamp).to_sec()
        if age > self._maximum_header_age:
            return False, "{} header stamp is stale".format(label)
        if age < -self._maximum_future_stamp:
            return False, "{} header stamp is in the future".format(label)
        return True, "ok"

    def _validate_odom_message_locked(self, odom):
        stamp_ok, stamp_reason = self._validate_header_stamp_locked(
            odom.header.stamp, self._last_odom_stamp, "odometry"
        )
        if not stamp_ok:
            return False, stamp_reason
        if self._normalise_frame(odom.header.frame_id) != self._expected_frame:
            return False, "odometry frame is not {}".format(self._expected_frame)

        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        linear = odom.twist.twist.linear
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, linear.x, linear.y, linear.z]
        if not self._finite(values):
            return False, "odometry contains NaN or Inf"

        quaternion_norm = self._norm([q.x, q.y, q.z, q.w])
        if quaternion_norm < 0.90 or quaternion_norm > 1.10:
            return False, "odometry quaternion is not normalized"

        if p.x < self._geofence_min[0] or p.x > self._geofence_max[0]:
            return False, "actual x position is outside the geofence"
        if p.y < self._geofence_min[1] or p.y > self._geofence_max[1]:
            return False, "actual y position is outside the geofence"
        if p.z < self._minimum_valid_odom_altitude or p.z > self._geofence_max[2]:
            return False, "actual z position is outside the odometry limits"
        if self._norm([linear.x, linear.y, linear.z]) > self._maximum_odometry_speed:
            return False, "actual velocity exceeds the configured limit"

        if self._last_valid_odom_position is not None:
            jump = self._norm(
                [
                    p.x - self._last_valid_odom_position[0],
                    p.y - self._last_valid_odom_position[1],
                    p.z - self._last_valid_odom_position[2],
                ]
            )
            if jump > self._maximum_odom_jump:
                return False, "odometry position jump exceeds the configured limit"
        return True, "ok"

    def _validate_odom_locked(self, now, check_timeout=True):
        if self._latest_odom is None or self._odom_received_at is None:
            return False, "no odometry received"
        if check_timeout and now - self._odom_received_at > self._odom_timeout:
            return False, "odometry timeout"
        if not self._odom_message_validation[0]:
            return self._odom_message_validation
        stamp_ok, stamp_reason = self._validate_current_stamp_locked(
            self._latest_odom.header.stamp, "odometry"
        )
        if not stamp_ok:
            return False, stamp_reason
        if self._valid_odom is None or self._valid_odom_received_at is None:
            return False, "no valid odometry received"
        return True, "ok"

    def _validate_deadman_locked(self, now):
        if not self._require_deadman:
            return True, "disabled by configuration"
        if self._deadman_received_at is None:
            return False, "no deadman heartbeat"
        if now - self._deadman_received_at > self._deadman_timeout:
            return False, "deadman heartbeat timeout"
        if not self._deadman_asserted:
            return False, "deadman is not asserted"
        return True, "ok"

    def _validate_attitude_locked(self, now):
        if self._latest_attitude is None or self._attitude_received_at is None:
            return False, "no attitude command received"
        if now - self._attitude_received_at > self._command_timeout:
            return False, "attitude command timeout"
        if not self._attitude_stamp_validation[0]:
            return self._attitude_stamp_validation
        stamp_ok, stamp_reason = self._validate_current_stamp_locked(
            self._latest_attitude.header.stamp, "attitude command"
        )
        if not stamp_ok:
            return False, stamp_reason
        att = self._latest_attitude
        if not (att.type_mask & AttitudeTarget.IGNORE_ATTITUDE):
            return False, "attitude command is not a body-rate command"
        rates = [att.body_rate.x, att.body_rate.y, att.body_rate.z]
        if not self._finite(rates + [att.thrust]):
            return False, "attitude command contains NaN or Inf"
        if self._norm(rates) > self._maximum_body_rate:
            return False, "attitude command body rate exceeds the configured limit"
        if att.thrust < self._minimum_thrust or att.thrust > self._maximum_thrust:
            return False, "attitude command thrust is outside the configured range"
        return True, "ok"

    def _validate_command_locked(
        self, now, check_jump=True, check_tracking_error=True
    ):
        if self._latest_cmd is None or self._cmd_received_at is None:
            return False, "no EGO command received"
        if now - self._cmd_received_at > self._command_timeout:
            return False, "EGO command timeout"

        cmd = self._latest_cmd
        if not self._command_stamp_validation[0]:
            return self._command_stamp_validation
        stamp_ok, stamp_reason = self._validate_current_stamp_locked(
            cmd.header.stamp, "command"
        )
        if not stamp_ok:
            return False, stamp_reason
        if self._normalise_frame(cmd.header.frame_id) != self._expected_frame:
            return False, "command frame is not {}".format(self._expected_frame)
        if cmd.trajectory_flag != PositionCommand.TRAJECTORY_STATUS_READY:
            return False, "trajectory is not READY"

        p = cmd.position
        v = cmd.velocity
        a = cmd.acceleration
        values = [
            p.x,
            p.y,
            p.z,
            v.x,
            v.y,
            v.z,
            a.x,
            a.y,
            a.z,
            cmd.yaw,
            cmd.yaw_dot,
        ]
        if not self._finite(values):
            return False, "command contains NaN or Inf"

        position = [p.x, p.y, p.z]
        if any(
            value < low or value > high
            for value, low, high in zip(position, self._geofence_min, self._geofence_max)
        ):
            return False, "command is outside the geofence"
        if self._norm([v.x, v.y, v.z]) > self._maximum_velocity:
            return False, "command velocity exceeds the configured limit"
        if self._norm([a.x, a.y, a.z]) > self._maximum_acceleration:
            return False, "command acceleration exceeds the configured limit"
        if abs(cmd.yaw_dot) > self._maximum_yaw_rate:
            return False, "command yaw rate exceeds the configured limit"

        odom_ok, odom_reason = self._validate_odom_locked(now)
        if not odom_ok:
            return False, odom_reason
        if check_tracking_error:
            actual = self._valid_odom.pose.pose.position
            position_error = self._norm(
                [p.x - actual.x, p.y - actual.y, p.z - actual.z]
            )
            if position_error > self._maximum_position_error:
                return False, "command-to-odometry error exceeds the configured limit"

        if check_jump and self._last_accepted_cmd_position is not None:
            jump = self._norm(
                [
                    position[index] - self._last_accepted_cmd_position[index]
                    for index in range(3)
                ]
            )
            if jump > self._maximum_command_jump:
                return False, "command position jump exceeds the configured limit"
        return True, "ok"

    def _validate_active_flight_envelope_locked(self):
        if self._valid_odom is None:
            return False, "no valid odometry received"
        position = self._valid_odom.pose.pose.position
        values = [position.x, position.y, position.z]
        if any(
            value < low or value > high
            for value, low, high in zip(values, self._geofence_min, self._geofence_max)
        ):
            return False, "actual position is outside the active-flight geofence"
        return True, "ok"

    def _validate_takeover_locked(self):
        if self._latest_cmd is None or self._valid_odom is None:
            return False, "command and odometry are required for control takeover"

        command = self._latest_cmd
        actual = self._valid_odom
        command_position = command.position
        actual_position = actual.pose.pose.position
        position_error = self._norm(
            [
                command_position.x - actual_position.x,
                command_position.y - actual_position.y,
                command_position.z - actual_position.z,
            ]
        )
        if position_error > self._takeover_max_position_error:
            return False, "control takeover position error exceeds the configured limit"

        actual_yaw = self._yaw_from_quaternion(actual.pose.pose.orientation)
        if self._angle_error(command.yaw, actual_yaw) > self._takeover_max_yaw_error:
            return False, "control takeover yaw error exceeds the configured limit"

        command_velocity = command.velocity
        if (
            self._norm([command_velocity.x, command_velocity.y, command_velocity.z])
            > self._takeover_max_speed
        ):
            return False, "control takeover command velocity exceeds the configured limit"

        actual_velocity = actual.twist.twist.linear
        if (
            self._norm([actual_velocity.x, actual_velocity.y, actual_velocity.z])
            > self._takeover_max_speed
        ):
            return False, "control takeover aircraft velocity exceeds the configured limit"
        return True, "ok"

    def _validate_crazyswarm_log_locked(self, now):
        if not self._require_crazyswarm_log:
            return True, "disabled by configuration"
        if self._crazyswarm_log_received_at is None:
            return False, "no Crazyswarm estimator log received"
        log_age = now - self._crazyswarm_log_received_at
        if log_age > self._crazyswarm_log_timeout:
            return False, "Crazyswarm estimator log timeout"
        if not self._crazyswarm_log_validation[0]:
            return self._crazyswarm_log_validation
        if self._valid_odom is None or self._latest_crazyswarm_log_position is None:
            return False, "cannot compare Crazyswarm estimator log without valid odometry"
        if log_age > self._maximum_estimator_log_age:
            # The sample is too old to judge: the aircraft may have travelled any
            # distance since it was produced.  The heartbeat timeout above still
            # bounds how long a log outage may last.
            return True, (
                "Crazyswarm estimator log is {:.3f} s old; "
                "position comparison skipped".format(log_age)
            )

        odom_position = self._valid_odom.pose.pose.position
        linear = self._valid_odom.twist.twist.linear
        # The log sample was produced ``log_age`` seconds before ``now``, while
        # the odometry sample used as the reference is itself up to
        # ``odom_timeout`` old.  Comparing both positions directly therefore adds
        # a velocity * age offset that says nothing about estimator quality: the
        # measured /cf2/log1 stream arrives in bursts with 0.3-0.4 s gaps, and at
        # 0.5 m/s such a gap already looks like 0.2 m of divergence.  Shift the
        # odometry position back to the moment the log sample was produced
        # instead of loosening the error limit.
        odom_age = 0.0
        if self._valid_odom_received_at is not None:
            odom_age = max(0.0, now - self._valid_odom_received_at)
        shift = odom_age - log_age
        reference = [
            odom_position.x + linear.x * shift,
            odom_position.y + linear.y * shift,
            odom_position.z + linear.z * shift,
        ]
        error = self._norm(
            [
                self._latest_crazyswarm_log_position[index] - reference[index]
                for index in range(3)
            ]
        )
        if error > self._maximum_estimator_position_error:
            return False, "Crazyswarm estimator and odometry position disagree"
        return True, "ok"

    def _capture_hold_locked(self):
        if self._valid_odom is None:
            return False
        pose = self._valid_odom.pose.pose
        self._hold_setpoint = (
            [pose.position.x, pose.position.y, pose.position.z],
            self._yaw_from_quaternion(pose.orientation),
        )
        return True

    def _clear_takeover_wait_locked(self):
        self._takeover_wait_started_at = None
        self._takeover_wait_baseline_received_at = None
        self._takeover_wait_baseline_trajectory_id = None

    def _begin_takeover_wait_locked(self, now, reason):
        if not self._capture_hold_locked():
            return False
        self._tracking_enabled = False
        self._output_suppressed = False
        self._hold_started_at = None
        self._takeover_wait_started_at = now
        self._takeover_wait_baseline_received_at = self._cmd_received_at
        self._takeover_wait_baseline_trajectory_id = (
            None if self._latest_cmd is None else self._latest_cmd.trajectory_id
        )
        self._set_state_locked("WAITING_FOR_TRAJECTORY", reason)
        return True

    def _has_new_takeover_trajectory_locked(self):
        if self._latest_cmd is None or self._cmd_received_at is None:
            return False
        if (
            self._takeover_wait_baseline_received_at is not None
            and self._cmd_received_at <= self._takeover_wait_baseline_received_at
        ):
            return False
        if self._takeover_wait_baseline_trajectory_id is None:
            return True
        return (
            self._latest_cmd.trajectory_id
            != self._takeover_wait_baseline_trajectory_id
        )

    def _enter_tracking_locked(self, reason):
        command_position = self._latest_cmd.position
        self._tracking_enabled = True
        self._output_suppressed = False
        self._clear_takeover_wait_locked()
        self._server_disconnected_at = None
        self._server_disconnect_recovery_blocked = False
        self._hold_setpoint = None
        self._hold_started_at = None
        self._last_accepted_cmd_position = [
            command_position.x,
            command_position.y,
            command_position.z,
        ]
        self._set_state_locked("TRACKING", reason)

    def _handoff_to_bodyrate(self):
        """Prepare the server gate; only the first validated packet takes over.

        Official 2026.04 ignores enHighLevel. Avoid a notify/zero-setpoint gap
        before take-over, and require the server's guarded landing capability.
        """
        if self._mode != "bodyrate" or self._bodyrate_control_started:
            return True, "already handed off"
        if not getattr(self, "_bodyrate_handoff_enabled", False):
            return True, "bodyrate handoff disabled"
        if getattr(self, "_bodyrate_handoff_done", False):
            return True, "already handed off"

        try:
            rospy.wait_for_service(self._begin_bodyrate_service_name, timeout=self._service_timeout)
        except Exception as exc:
            return False, "guarded bodyrate server unavailable: {}".format(exc)
        ok, response, error, _ = self._call_service_with_timeout(
            "prepare guarded bodyrate session", self._begin_bodyrate_proxy,
        )
        if not ok:
            return False, error
        if not response.success:
            return False, response.message
        self._bodyrate_handoff_done = True
        return True, "guarded server prepared; first validated bodyrate packet takes control"

    def _flight_entry_status_callback(self,msg):
        try:
            value=json.loads(msg.data)
            state=value['state'];confirmed=value['confirmed'];ever=value['ever_confirmed']
            if not isinstance(state,str) or type(confirmed)is not bool or type(ever)is not bool:return
        except (ValueError,TypeError,KeyError):return
        with self._lock:
            self._bodyrate_entry_state=state
            self._bodyrate_entry_confirmed=confirmed
            self._bodyrate_entry_ever_confirmed=self._bodyrate_entry_ever_confirmed or ever

    def _server_landing_callback(self, msg):
        with self._lock:
            self._server_landing_stage = msg.data
            self._server_landing_stage_received_at = time.monotonic()
            if (self._mode == "bodyrate" and self._state == "LANDING" and
                    msg.data in ("FALLBACK_POSITION_HOLD", "SUPERVISOR_LOCKED")):
                self._converge_landing_attempt_locked(
                    self._active_landing_token, "LAND_FAILED",
                    "server landing stage={}; verify aircraft, retry land only from safe hold".format(msg.data), True)

    def _bodyrate_safety_callback(self, msg):
        """A bounded tracker fault requests the existing guarded landing path."""
        with self._lock:
            if (self._shadow or self._mode != "bodyrate" or
                    not self._bodyrate_control_started or self._state != "TRACKING" or
                    self._emergency_latched):
                return
            reason = "bounded bodyrate tracker: " + msg.data[:160]
            token = self._begin_land_locked(reason)
        if token is not None:
            threading.Thread(target=self._execute_land, args=(reason, token), daemon=True).start()

    def _execute_guarded_bodyrate_land(self, reason, token):
        """The server owns drain/gating/firmware ACK and position-hold recovery."""
        try:
            rospy.wait_for_service(self._land_service_name, timeout=self._service_timeout)
        except Exception as exc:
            with self._lock:
                self._converge_land_preflight_failure_locked(token, "land unavailable: {}".format(exc))
            return False, "guarded land service unavailable"
        with self._lock:
            if not self._landing_attempt_current_locked(token) or self._emergency_latched:
                return False, "landing superseded"
            self._output_suppressed = True
            self._server_landing_stage = "REQUESTED"
            self._server_landing_stage_received_at = time.monotonic()
        started = time.monotonic()
        ok, _, error, timed_out = self._call_service_with_timeout(
            "guarded bodyrate land",
            lambda: self._land_proxy(0, self._land_height, rospy.Duration(self._land_duration)))
        with self._lock:
            if not self._landing_attempt_current_locked(token) or self._emergency_latched:
                return False, "landing superseded"
            if not ok and not timed_out:
                self._converge_landing_attempt_locked(
                    token, "LAND_FAILED", "guarded land failed; inspect server landing_status: {}".format(error), True)
                return False, error
            self._landing_command_sent_at = started
            self._set_state_locked("LANDING", reason + "; awaiting onboard target and touchdown evidence")
            if self._server_landing_stage in ("FALLBACK_POSITION_HOLD", "SUPERVISOR_LOCKED"):
                self._converge_landing_attempt_locked(
                    token, "LAND_FAILED", "server landing stage=" + self._server_landing_stage, True)
                return False, self._server_landing_stage
        if timed_out:
            return False, "land RPC timed out; do not resume bodyrate, inspect server landing_status"
        return True, "firmware land accepted; await HIGH_LEVEL_CONFIRMED and touchdown"

    def _enter_hold_locked(self, reason):
        self._tracking_enabled = False
        self._last_accepted_cmd_position = None
        self._clear_takeover_wait_locked()
        if self._capture_hold_locked():
            self._hold_started_at = time.monotonic()
            self._set_state_locked("HOLDING", reason)
        else:
            self._hold_started_at = None
            self._set_state_locked("FAULT", reason + "; no hold position available")

    def _set_state_locked(self, state, reason):
        changed = state != self._state or reason != self._reason
        self._state = state
        self._reason = reason
        if changed:
            self._publish_state_locked()
            rospy.logwarn("bridge state=%s: %s", state, reason)

    def _publish_state_locked(self):
        self._state_pub.publish(String(data=self._state))

    def _actual_publisher(self):
        if self._mode == "position":
            return self._actual_position_pub
        if self._mode == "full_state":
            return self._actual_full_state_pub
        return self._actual_bodyrate_pub

    def _validate_server_graph_locked(self, now):
        if self._server_graph_received_at is None:
            return False, "Crazyswarm ROS graph has not been checked"
        if now - self._server_graph_received_at > self._server_graph_timeout:
            return False, "Crazyswarm ROS graph check is stale"
        return self._server_graph_validation

    def _validate_crazyswarm_connection_locked(self, now=None):
        if self._actual_publisher().get_num_connections() == 0:
            return False, "no TCPROS subscriber on the selected command topic"
        return self._validate_server_graph_locked(
            time.monotonic() if now is None else now
        )

    def _crazyswarm_command_connected_locked(self, now=None):
        connected, _ = self._validate_crazyswarm_connection_locked(now)
        return connected

    def _validate_crazyswarm_tf_locked(self):
        if not self._require_crazyswarm_tf:
            return True, "disabled by configuration"
        if self._valid_odom is None:
            return False, "cannot compare Crazyswarm TF without valid odometry"
        try:
            transform = self._tf_buffer.lookup_transform(
                self._expected_frame,
                self._crazyswarm_child_frame,
                rospy.Time(0),
                rospy.Duration(0.0),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as exc:
            return False, "Crazyswarm TF unavailable: {}".format(exc)

        stamp_ok, stamp_reason = self._validate_current_stamp_locked(
            transform.header.stamp, "Crazyswarm TF"
        )
        if not stamp_ok:
            return False, stamp_reason
        tf_age = (rospy.Time.now() - transform.header.stamp).to_sec()
        if tf_age > self._crazyswarm_tf_timeout:
            return False, "Crazyswarm TF timeout"

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        if not self._finite(
            [
                translation.x,
                translation.y,
                translation.z,
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w,
            ]
        ):
            return False, "Crazyswarm TF contains NaN or Inf"
        rotation_norm = self._norm([rotation.x, rotation.y, rotation.z, rotation.w])
        if rotation_norm < 0.90 or rotation_norm > 1.10:
            return False, "Crazyswarm TF quaternion is not normalized"

        odom_position = self._valid_odom.pose.pose.position
        error = self._norm(
            [
                translation.x - odom_position.x,
                translation.y - odom_position.y,
                translation.z - odom_position.z,
            ]
        )
        if error > self._maximum_crazyswarm_tf_error:
            return False, "Crazyswarm TF and odometry position disagree"
        tf_yaw = self._yaw_from_quaternion(rotation)
        odom_yaw = self._yaw_from_quaternion(self._valid_odom.pose.pose.orientation)
        yaw_error = abs(
            math.atan2(math.sin(tf_yaw - odom_yaw), math.cos(tf_yaw - odom_yaw))
        )
        if yaw_error > self._maximum_crazyswarm_tf_yaw_error:
            return False, "Crazyswarm TF and odometry yaw disagree"
        return True, "ok"

    def _build_messages(self, position, velocity, acceleration, yaw, yaw_dot):
        stamp = rospy.Time.now()

        position_msg = Position()
        position_msg.header.stamp = stamp
        position_msg.header.frame_id = self._expected_frame
        position_msg.x, position_msg.y, position_msg.z = position
        # The local Crazyswarm C++ CRTP position packet expects yaw in degrees.
        position_msg.yaw = math.degrees(yaw)

        full_state_msg = FullState()
        full_state_msg.header.stamp = stamp
        full_state_msg.header.frame_id = self._expected_frame
        full_state_msg.pose.position.x = position[0]
        full_state_msg.pose.position.y = position[1]
        full_state_msg.pose.position.z = position[2]
        full_state_msg.pose.orientation.z = math.sin(0.5 * yaw)
        full_state_msg.pose.orientation.w = math.cos(0.5 * yaw)
        full_state_msg.twist.linear.x = velocity[0]
        full_state_msg.twist.linear.y = velocity[1]
        full_state_msg.twist.linear.z = velocity[2]
        full_state_msg.twist.angular.z = yaw_dot
        full_state_msg.acc.x = acceleration[0]
        full_state_msg.acc.y = acceleration[1]
        full_state_msg.acc.z = acceleration[2]
        return position_msg, full_state_msg

    def _bodyrate_message(self, rate, thrust):
        msg = AttitudeTarget()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self._expected_frame
        msg.type_mask = AttitudeTarget.IGNORE_ATTITUDE
        limit = self._maximum_body_rate
        msg.body_rate.x = max(-limit, min(limit, rate[0]))
        msg.body_rate.y = max(-limit, min(limit, rate[1]))
        msg.body_rate.z = max(-limit, min(limit, rate[2]))
        msg.thrust = max(self._minimum_thrust, min(self._maximum_thrust, thrust))
        return msg

    def _publish_setpoint(self, position_msg, full_state_msg, actual, bodyrate_msg=None):
        self._preview_position_pub.publish(position_msg)
        self._preview_full_state_pub.publish(full_state_msg)
        if bodyrate_msg is not None:
            self._preview_bodyrate_pub.publish(bodyrate_msg)
        if not actual:
            return
        if self._mode == "bodyrate":
            if bodyrate_msg is not None:
                self._bodyrate_control_started = True
                self._actual_bodyrate_pub.publish(bodyrate_msg)
            return
        if self._mode == "position":
            self._actual_position_pub.publish(position_msg)
        else:
            self._actual_full_state_pub.publish(full_state_msg)

    def _call_service_with_timeout(self, label, call):
        result = {}
        completed = threading.Event()

        def worker():
            try:
                result["response"] = call()
            except BaseException as exc:  # Keep a blocked/broken ROS RPC off the control timer.
                result["error"] = exc
            finally:
                completed.set()

        threading.Thread(target=worker, daemon=True).start()
        if not completed.wait(self._service_timeout):
            return (
                False,
                None,
                "{} RPC timed out after {:.2f} s".format(
                    label, self._service_timeout
                ),
                True,
            )
        if "error" in result:
            return False, None, "{} RPC failed: {}".format(label, result["error"]), False
        return True, result.get("response"), "ok", False

    def _landing_attempt_current_locked(self, token):
        return token is not None and token == self._active_landing_token

    def _invalidate_landing_attempt_locked(self):
        self._landing_generation += 1
        self._active_landing_token = None
        self._landing_transition_active = False
        self._landing_attempt_started_suppressed = False
        self._landing_attempt_origin_state = None
        self._landing_command_sent_at = None
        self._touchdown_candidate_since = None
        self._touchdown_candidate_position = None

    def _converge_landing_attempt_locked(
        self, token, state, reason, output_suppressed
    ):
        if not self._landing_attempt_current_locked(token):
            return False
        self._invalidate_landing_attempt_locked()
        self._tracking_enabled = False
        self._output_suppressed = output_suppressed
        self._hold_started_at = time.monotonic() if state == "HOLDING" else None
        self._set_state_locked(state, reason)
        return True

    def _begin_land_locked(self, reason):
        if (
            self._landing_transition_active
            or self._emergency_latched
            or self._state
            in (
                "LANDING",
                "TOUCHDOWN_UNVERIFIED",
                "MOTOR_STOP_REQUESTED",
                "MOTOR_STOP_SENT_UNVERIFIED",
                "SERVER_DISCONNECT_PENDING",
                "EMERGENCY_REQUESTED",
                "EMERGENCY",
                "EMERGENCY_FAILED",
            )
        ):
            return None
        self._landing_generation += 1
        token = self._landing_generation
        self._active_landing_token = token
        self._landing_transition_active = True
        self._landing_attempt_started_suppressed = self._output_suppressed
        self._landing_attempt_origin_state = self._state
        self._landing_command_sent_at = None
        self._touchdown_candidate_since = None
        self._touchdown_candidate_position = None
        self._tracking_enabled = False
        self._clear_takeover_wait_locked()
        self._hold_started_at = None
        if self._hold_setpoint is None:
            self._capture_hold_locked()
        self._set_state_locked("LAND_REQUESTED", reason)
        return token

    def _monitor_server_connection_locked(self, now):
        if self._state == "SERVER_DISCONNECT_PENDING":
            if (
                self._server_disconnected_at is not None
                and now - self._server_disconnected_at
                >= self._server_disconnect_timeout
            ):
                self._set_state_locked(
                    "SERVER_LOST",
                    "Crazyswarm command subscriber disconnected; explicit recovery is required",
                )
            return False

        if self._state not in self.SERVER_MONITORED_STATES:
            return True
        connection_ok, connection_reason = (
            self._validate_crazyswarm_connection_locked(now)
        )
        if connection_ok:
            self._server_disconnected_at = None
            return True

        origin_state = self._state
        self._server_disconnected_at = now
        self._server_disconnect_recovery_blocked = (
            self._output_suppressed
            or origin_state
            in ("LAND_REQUESTED", "LANDING", "LANDING_UNCONFIRMED", "LAND_FAILED")
        )
        self._tracking_enabled = False
        self._output_suppressed = True
        self._clear_takeover_wait_locked()
        self._hold_started_at = None
        self._invalidate_landing_attempt_locked()
        self._set_state_locked(
            "SERVER_DISCONNECT_PENDING",
            "Crazyswarm server connection lost: {}; output is latched off".format(
                connection_reason
            ),
        )
        return False

    def _update_landing_state_locked(self, now):
        token = self._active_landing_token
        if (
            self._state != "LANDING"
            or self._landing_command_sent_at is None
            or not self._landing_attempt_current_locked(token)
        ):
            return
        elapsed = now - self._landing_command_sent_at
        odom_ok, _ = self._validate_odom_locked(now)
        touchdown_candidate = False
        if odom_ok:
            position = self._valid_odom.pose.pose.position
            velocity = self._valid_odom.twist.twist.linear
            touchdown_candidate = (
                position.z <= self._land_height + self._landing_altitude_tolerance
                and self._norm([velocity.x, velocity.y, velocity.z])
                <= self._landing_speed_tolerance
            )
            if (self._mode == "bodyrate" and getattr(self, "_bodyrate_handoff_done", False)
                    and self._server_landing_stage != "HIGH_LEVEL_CONFIRMED"):
                touchdown_candidate = False

        if touchdown_candidate:
            current_position = [position.x, position.y, position.z]
            candidate_moved = (
                self._touchdown_candidate_position is not None
                and self._norm(
                    [
                        current_position[index]
                        - self._touchdown_candidate_position[index]
                        for index in range(3)
                    ]
                )
                > self._touchdown_position_tolerance
            )
            if self._touchdown_candidate_since is None or candidate_moved:
                self._touchdown_candidate_since = now
                self._touchdown_candidate_position = current_position
            stable_for = now - self._touchdown_candidate_since
            if (
                elapsed >= self._land_duration
                and stable_for >= self._touchdown_confirmation_duration
            ):
                self._converge_landing_attempt_locked(
                    token,
                    "TOUCHDOWN_UNVERIFIED",
                    "sustained low altitude and low 3D speed observed; "
                    "motor stop and DISARM remain unverified",
                    True,
                )
                return
        else:
            self._touchdown_candidate_since = None
            self._touchdown_candidate_position = None

        if elapsed >= self._land_duration + self._landing_confirmation_timeout:
            self._converge_landing_attempt_locked(
                token,
                "LANDING_UNCONFIRMED",
                "land command completed but sustained touchdown was not confirmed; "
                "land may be retried",
                True,
            )

    def _command_timer_callback(self, _event):
        landing_token = None
        land_reason = ""
        with self._lock:
            now = time.monotonic()

            if self._shadow:
                valid, _ = self._validate_command_locked(
                    now,
                    check_jump=False,
                    check_tracking_error=self._shadow_validate_tracking_error,
                )
                if valid:
                    cmd = self._latest_cmd
                    messages = self._build_messages(
                        [cmd.position.x, cmd.position.y, cmd.position.z],
                        [cmd.velocity.x, cmd.velocity.y, cmd.velocity.z],
                        [cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z],
                        cmd.yaw,
                        cmd.yaw_dot,
                    )
                    bodyrate_msg = None
                    if self._mode == "bodyrate" and self._latest_attitude is not None:
                        att = self._latest_attitude
                        bodyrate_msg = self._bodyrate_message(
                            [att.body_rate.x, att.body_rate.y, att.body_rate.z],
                            att.thrust,
                        )
                    self._publish_setpoint(*messages, actual=False, bodyrate_msg=bodyrate_msg)
                return

            if not self._monitor_server_connection_locked(now):
                return
            self._update_landing_state_locked(now)
            if self._output_suppressed:
                return

            if self._state == "WAITING_FOR_TRAJECTORY":
                odom_ok, odom_reason = self._validate_odom_locked(now)
                tf_ok, tf_reason = self._validate_crazyswarm_tf_locked()
                log_ok, log_reason = self._validate_crazyswarm_log_locked(now)
                envelope_ok, envelope_reason = (
                    self._validate_active_flight_envelope_locked()
                )
                if not odom_ok or not tf_ok or not log_ok or not envelope_ok:
                    if not odom_ok:
                        land_reason = odom_reason
                    elif not tf_ok:
                        land_reason = tf_reason
                    elif not log_ok:
                        land_reason = log_reason
                    else:
                        land_reason = envelope_reason
                    landing_token = self._begin_land_locked(land_reason)
                else:
                    deadman_ok, deadman_reason = self._validate_deadman_locked(now)
                    if not deadman_ok:
                        self._enter_hold_locked(deadman_reason)
                    elif (
                        self._takeover_wait_started_at is None
                        or now - self._takeover_wait_started_at
                        >= self._takeover_wait_timeout
                    ):
                        land_reason = (
                            "no takeover-safe new EGO trajectory arrived before timeout"
                        )
                        landing_token = self._begin_land_locked(land_reason)
                    elif self._has_new_takeover_trajectory_locked():
                        command_ok, command_reason = self._validate_command_locked(
                            now, check_jump=False
                        )
                        takeover_ok, takeover_reason = (
                            self._validate_takeover_locked()
                            if command_ok
                            else (False, command_reason)
                        )
                        attitude_ok, attitude_reason = (
                            self._validate_attitude_locked(now)
                            if self._mode == "bodyrate"
                            else (True, "ok")
                        )
                        if command_ok and takeover_ok and attitude_ok:
                            handoff_ok, handoff_reason = self._handoff_to_bodyrate()
                            if handoff_ok:
                                self._enter_tracking_locked(
                                    "new EGO trajectory accepted after hold takeover; {}".format(
                                        handoff_reason
                                    )
                                )
                            else:
                                self._set_state_locked(
                                    "WAITING_FOR_TRAJECTORY",
                                    "bodyrate handoff failed: {}".format(handoff_reason),
                                )
                        else:
                            self._set_state_locked(
                                "WAITING_FOR_TRAJECTORY",
                                "new trajectory is not takeover-safe: {}".format(
                                    attitude_reason
                                    if (command_ok and takeover_ok)
                                    else takeover_reason
                                ),
                            )

            if self._state == "TRACKING" and self._tracking_enabled:
                odom_ok, odom_reason = self._validate_odom_locked(now)
                tf_ok, tf_reason = self._validate_crazyswarm_tf_locked()
                log_ok, log_reason = self._validate_crazyswarm_log_locked(now)
                envelope_ok, envelope_reason = (
                    self._validate_active_flight_envelope_locked()
                )
                if not odom_ok or not tf_ok or not log_ok or not envelope_ok:
                    if not odom_ok:
                        land_reason = odom_reason
                    elif not tf_ok:
                        land_reason = tf_reason
                    elif not log_ok:
                        land_reason = log_reason
                    else:
                        land_reason = envelope_reason
                    landing_token = self._begin_land_locked(land_reason)
                else:
                    deadman_ok, deadman_reason = self._validate_deadman_locked(now)
                    command_ok, command_reason = self._validate_command_locked(now)
                    attitude_ok, attitude_reason = (
                        self._validate_attitude_locked(now)
                        if self._mode == "bodyrate"
                        else (True, "ok")
                    )
                    if not deadman_ok:
                        self._enter_hold_locked(deadman_reason)
                    elif not command_ok:
                        self._enter_hold_locked(command_reason)
                    elif not attitude_ok:
                        self._enter_hold_locked(attitude_reason)
                    else:
                        cmd = self._latest_cmd
                        position = [cmd.position.x, cmd.position.y, cmd.position.z]
                        messages = self._build_messages(
                            position,
                            [cmd.velocity.x, cmd.velocity.y, cmd.velocity.z],
                            [cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z],
                            cmd.yaw,
                            cmd.yaw_dot,
                        )
                        self._last_accepted_cmd_position = position
                        bodyrate_msg = None
                        if self._mode == "bodyrate":
                            att = self._latest_attitude
                            bodyrate_msg = self._bodyrate_message(
                                [att.body_rate.x, att.body_rate.y, att.body_rate.z],
                                att.thrust,
                            )
                        self._publish_setpoint(
                            *messages, actual=True, bodyrate_msg=bodyrate_msg
                        )

            if self._state == "HOLDING":
                odom_ok, odom_reason = self._validate_odom_locked(now)
                tf_ok, tf_reason = self._validate_crazyswarm_tf_locked()
                log_ok, log_reason = self._validate_crazyswarm_log_locked(now)
                envelope_ok, envelope_reason = (
                    self._validate_active_flight_envelope_locked()
                )
                if not odom_ok or not tf_ok or not log_ok or not envelope_ok:
                    if not odom_ok:
                        land_reason = odom_reason
                    elif not tf_ok:
                        land_reason = tf_reason
                    elif not log_ok:
                        land_reason = log_reason
                    else:
                        land_reason = envelope_reason
                    landing_token = self._begin_land_locked(land_reason)
                elif (
                    self._hold_started_at is not None
                    and now - self._hold_started_at >= self._hold_land_timeout
                ):
                    land_reason = "HOLD timeout expired; automatic landing requested"
                    landing_token = self._begin_land_locked(land_reason)

            if self._state in (
                "WAITING_FOR_TRAJECTORY",
                "HOLDING",
                "LAND_REQUESTED",
            ) and self._hold_setpoint:
                position, yaw = self._hold_setpoint
                messages = self._build_messages(
                    position, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], yaw, 0.0
                )
                bodyrate_msg = None
                if self._mode == "bodyrate":
                    bodyrate_msg = self._bodyrate_message([0.0, 0.0, 0.0], self._hold_thrust)
                self._publish_setpoint(
                    *messages,
                    actual=(self._mode != "bodyrate" or self._bodyrate_control_started),
                    bodyrate_msg=bodyrate_msg,
                )

        if landing_token is not None:
            threading.Thread(
                target=self._execute_land,
                args=(land_reason, landing_token),
                daemon=True,
            ).start()

    def _wait_for_safety_services(self):
        try:
            rospy.wait_for_service(
                self._notify_service_name, timeout=self._service_timeout
            )
            if self._mode == "bodyrate" and getattr(
                self, "_bodyrate_handoff_enabled", False
            ):
                rospy.wait_for_service(
                    self._begin_bodyrate_service_name, timeout=self._service_timeout
                )
            rospy.wait_for_service(
                self._land_service_name, timeout=self._service_timeout
            )
            rospy.wait_for_service(
                self._emergency_service_name, timeout=self._service_timeout
            )
        except (rospy.ROSException, rospy.ROSInterruptException):
            return False
        return True

    def _validate_live_preconditions_locked(self, now):
        if not self._geofence_configured:
            return (
                False,
                "geofence_configured is false; measure and configure the flight volume first",
            )
        connection_ok, reason = self._validate_crazyswarm_connection_locked(now)
        if not connection_ok:
            return (
                False,
                "Crazyswarm server connection is not verified: {}".format(reason),
            )
        for validation in (
            lambda: self._validate_odom_locked(now),
            self._validate_active_flight_envelope_locked,
            lambda: self._validate_deadman_locked(now),
            self._validate_crazyswarm_tf_locked,
            lambda: self._validate_crazyswarm_log_locked(now),
        ):
            valid, reason = validation()
            if not valid:
                return False, reason
        if self._mode == "bodyrate":
            attitude_ok, attitude_reason = self._validate_attitude_locked(now)
            if not attitude_ok:
                return False, attitude_reason
        if self._valid_odom.pose.pose.position.z < self._minimum_tracking_altitude:
            return (
                False,
                "aircraft altitude is below minimum_tracking_altitude; take off first",
            )
        return True, "ok"

    def _prepare_takeover_callback(self, _request):
        if self._shadow:
            return TriggerResponse(
                False, "shadow_mode blocks low-level takeover preparation"
            )
        if not self._wait_for_safety_services():
            return TriggerResponse(False, "Crazyswarm safety services are unavailable")

        with self._lock:
            if self._emergency_latched:
                return TriggerResponse(
                    False, "emergency is latched; restart the complete flight stack"
                )
            if self._state == "WAITING_FOR_TRAJECTORY":
                return TriggerResponse(
                    True,
                    "waiting for a new EGO trajectory before timeout",
                )
            if self._state == "TRACKING" and self._tracking_enabled:
                return TriggerResponse(False, "EGO command tracking is already enabled")
            if self._landing_transition_active or self._state in (
                "LANDING",
                "TOUCHDOWN_UNVERIFIED",
                "MOTOR_STOP_REQUESTED",
                "MOTOR_STOP_SENT_UNVERIFIED",
                "LANDING_UNCONFIRMED",
                "LAND_FAILED",
                "SERVER_DISCONNECT_PENDING",
                "FAULT",
            ):
                return TriggerResponse(
                    False,
                    "cannot prepare takeover in state {}".format(self._state),
                )
            if self._state == "SERVER_LOST" and self._server_disconnect_recovery_blocked:
                return TriggerResponse(
                    False,
                    "server disconnected during a landing-safe state; retry land instead",
                )

            now = time.monotonic()
            valid, reason = self._validate_live_preconditions_locked(now)
            if not valid:
                return TriggerResponse(False, reason)
            self._invalidate_landing_attempt_locked()
            self._server_disconnected_at = None
            self._server_disconnect_recovery_blocked = False
            reason = (
                "high-level hover retained; waiting for a validated new our-IPC trajectory"
                if self._mode == "bodyrate" and not self._bodyrate_control_started
                else "low-level hold active; waiting for a new EGO trajectory"
            )
            if not self._begin_takeover_wait_locked(now, reason):
                self._output_suppressed = True
                self._set_state_locked(
                    "FAULT", "cannot capture a position for takeover hold"
                )
                return TriggerResponse(False, "cannot capture a safe hold position")
            return TriggerResponse(
                True,
                "{}; send a new trajectory within {:.1f} s".format(
                    reason, self._takeover_wait_timeout
                ),
            )

    def _enable_callback(self, request):
        if request.data and not self._shadow:
            if not self._wait_for_safety_services():
                return SetBoolResponse(False, "Crazyswarm safety services are unavailable")

        with self._lock:
            if not request.data:
                if self._state in ("TRACKING", "WAITING_FOR_TRAJECTORY"):
                    self._enter_hold_locked("tracking disabled by operator")
                    return SetBoolResponse(
                        True,
                        "tracking disabled; holding briefly before automatic landing",
                    )
                self._tracking_enabled = False
                return SetBoolResponse(True, "tracking is already disabled")

            if self._shadow:
                return SetBoolResponse(
                    False, "shadow_mode is active; restart with shadow_mode:=false"
                )
            if self._emergency_latched:
                return SetBoolResponse(
                    False, "emergency is latched; restart the complete flight stack"
                )
            if self._state == "TRACKING" and self._tracking_enabled:
                return SetBoolResponse(True, "EGO command tracking is already enabled")
            if self._state == "WAITING_FOR_TRAJECTORY":
                return SetBoolResponse(
                    True,
                    "low-level hold is active; send a new EGO trajectory before timeout",
                )
            if self._landing_transition_active or self._state in (
                "LANDING",
                "TOUCHDOWN_UNVERIFIED",
                "MOTOR_STOP_REQUESTED",
                "MOTOR_STOP_SENT_UNVERIFIED",
                "LANDING_UNCONFIRMED",
                "LAND_FAILED",
                "SERVER_DISCONNECT_PENDING",
                "FAULT",
            ):
                return SetBoolResponse(
                    False, "cannot enable tracking in state {}".format(self._state)
                )
            if self._state == "SERVER_LOST" and self._server_disconnect_recovery_blocked:
                return SetBoolResponse(
                    False,
                    "server disconnected during a landing-safe state; "
                    "retry land instead of restoring output",
                )
            now = time.monotonic()
            valid, reason = self._validate_live_preconditions_locked(now)
            if not valid:
                return SetBoolResponse(False, reason)

            command_ok, command_reason = self._validate_command_locked(
                now, check_jump=False
            )
            if not command_ok:
                return SetBoolResponse(False, command_reason)
            takeover_ok, takeover_reason = self._validate_takeover_locked()
            if not takeover_ok:
                return SetBoolResponse(False, takeover_reason)
            self._invalidate_landing_attempt_locked()
            self._server_disconnected_at = None
            self._server_disconnect_recovery_blocked = False
            handoff_ok, handoff_reason = self._handoff_to_bodyrate()
            if not handoff_ok:
                return SetBoolResponse(False, "bodyrate handoff failed: {}".format(handoff_reason))
            self._enter_tracking_locked("enabled by operator")
            return SetBoolResponse(True, "EGO command tracking enabled")

    def _land_callback(self, _request):
        if self._shadow:
            return TriggerResponse(False, "shadow_mode blocks land service forwarding")
        success, message = self._execute_land("land requested by operator")
        return TriggerResponse(success, message)

    def _stop_after_touchdown_callback(self, _request):
        with self._lock:
            if self._shadow:
                return TriggerResponse(
                    False, "shadow_mode blocks motor-stop forwarding"
                )
            if self._emergency_latched:
                return TriggerResponse(False, "emergency is already latched")
            if self._state not in (
                "TOUCHDOWN_UNVERIFIED",
                "MOTOR_STOP_SENT_UNVERIFIED",
            ):
                return TriggerResponse(
                    False,
                    "motor stop is allowed only after sustained touchdown confirmation",
                )
            odom_ok, odom_reason = self._validate_odom_locked(time.monotonic())
            if not odom_ok:
                return TriggerResponse(False, "fresh touchdown odometry required: " + odom_reason)
            p = self._valid_odom.pose.pose.position
            v = self._valid_odom.twist.twist.linear
            if (p.z > self._land_height + self._landing_altitude_tolerance or
                    self._norm([v.x, v.y, v.z]) > self._landing_speed_tolerance):
                return TriggerResponse(False, "aircraft is no longer at low altitude and low speed")
            graph_ok, graph_reason = self._validate_server_graph_locked(
                time.monotonic()
            )
            if not graph_ok:
                return TriggerResponse(
                    False,
                    "Crazyswarm server identity is not verified: {}".format(
                        graph_reason
                    ),
                )
            if self._cmd_stop_pub.get_num_connections() == 0:
                return TriggerResponse(
                    False,
                    "Crazyswarm is not subscribed to {}/cmd_stop".format(
                        self._cf_prefix
                    ),
                )
            self._tracking_enabled = False
            self._output_suppressed = True
            self._set_state_locked(
                "MOTOR_STOP_REQUESTED",
                "touchdown confirmed; sending or repeating motor-stop packets",
            )

        for index in range(self._motor_stop_repeat_count):
            self._cmd_stop_pub.publish(EmptyMsg())
            if (
                index + 1 < self._motor_stop_repeat_count
                and self._motor_stop_repeat_interval > 0.0
            ):
                time.sleep(self._motor_stop_repeat_interval)

        with self._lock:
            if self._emergency_latched:
                return TriggerResponse(False, "emergency took priority over motor stop")
            if self._state != "MOTOR_STOP_REQUESTED":
                return TriggerResponse(False, "motor-stop transition was superseded")
            self._set_state_locked(
                "MOTOR_STOP_SENT_UNVERIFIED",
                "motor-stop packets sent; verify the motors, then stop Crazyswarm to DISARM",
            )
        return TriggerResponse(
            True, "motor-stop packets sent; physical motor stop is not electronically confirmed"
        )

    def _converge_land_preflight_failure_locked(self, token, reason):
        if not self._landing_attempt_current_locked(token):
            return False
        started_suppressed = self._landing_attempt_started_suppressed
        origin_state = self._landing_attempt_origin_state
        if started_suppressed:
            return self._converge_landing_attempt_locked(
                token, "LAND_FAILED", reason, True
            )
        if origin_state in ("TRACKING", "HOLDING"):
            if self._hold_setpoint is not None or self._capture_hold_locked():
                return self._converge_landing_attempt_locked(
                    token, "HOLDING", reason, False
                )
            return self._converge_landing_attempt_locked(
                token, "FAULT", reason + "; no safe hold setpoint is available", True
            )
        return self._converge_landing_attempt_locked(
            token, origin_state or "IDLE", reason, False
        )

    def _execute_land(self, reason, token=None):
        # For an operator request, check service availability before publishing
        # LAND_REQUESTED (which freezes our-IPC). Keep validated tracking running if
        # the request cannot even reach the server. Automatic attempts already
        # have a state token and retain their existing failure handling.
        if (token is None and self._mode == "bodyrate" and
                getattr(self, "_bodyrate_handoff_done", False)):
            with self._lock:
                if self._emergency_latched:
                    return False, "emergency is latched"
            try:
                rospy.wait_for_service(self._land_service_name, timeout=self._service_timeout)
            except Exception as exc:
                return False, "land service unavailable; existing control retained: {}".format(exc)
        with self._lock:
            if self._emergency_latched:
                return False, "emergency is latched; land transition is blocked"
            if token is None:
                if self._landing_transition_active:
                    return False, "landing transition is already active"
                if not self._crazyswarm_command_connected_locked():
                    return False, "Crazyswarm command subscriber is unavailable"
                token = self._begin_land_locked(reason)
                if token is None:
                    return False, "cannot start landing in state {}".format(self._state)
            elif not self._landing_attempt_current_locked(token):
                return False, "landing transition was superseded"

            if not self._crazyswarm_command_connected_locked():
                self._monitor_server_connection_locked(time.monotonic())
                return False, "Crazyswarm disconnected before landing transition"

        if self._mode == "bodyrate" and getattr(self, "_bodyrate_handoff_done", False):
            return self._execute_guarded_bodyrate_land(reason, token)

        try:
            rospy.wait_for_service(self._notify_service_name, timeout=self._service_timeout)
            rospy.wait_for_service(self._land_service_name, timeout=self._service_timeout)
        except Exception as exc:
            with self._lock:
                self._converge_land_preflight_failure_locked(
                    token, "land services unavailable: {}".format(exc)
                )
            return False, "Crazyswarm land services are unavailable"

        with self._lock:
            if not self._landing_attempt_current_locked(token):
                return False, "landing transition was superseded while waiting for services"
            if self._emergency_latched:
                return False, "emergency took priority over landing"
            if not self._crazyswarm_command_connected_locked():
                self._monitor_server_connection_locked(time.monotonic())
                return False, "Crazyswarm disconnected before landing transition"
            self._output_suppressed = True

        if self._setpoint_drain_time > 0.0:
            time.sleep(self._setpoint_drain_time)

        with self._lock:
            if not self._landing_attempt_current_locked(token):
                return False, "landing transition was superseded while draining setpoints"
            if self._emergency_latched:
                return False, "emergency took priority over landing"
            if not self._crazyswarm_command_connected_locked():
                self._monitor_server_connection_locked(time.monotonic())
                return False, "Crazyswarm disconnected while draining setpoints"

        notify_ok, _, notify_error, _ = self._call_service_with_timeout(
            "notify_setpoints_stop",
            lambda: self._notify_proxy(0, self._notify_valid_ms),
        )
        with self._lock:
            if not self._landing_attempt_current_locked(token):
                return False, "landing transition was superseded during notification"
            if self._emergency_latched:
                return False, "emergency took priority during notification"
            if not notify_ok:
                self._converge_landing_attempt_locked(
                    token,
                    "LAND_FAILED",
                    "low-level output stopped but {}".format(notify_error),
                    True,
                )
                return False, notify_error
            if not self._crazyswarm_command_connected_locked():
                self._monitor_server_connection_locked(time.monotonic())
                return False, "Crazyswarm disconnected after setpoint notification"

        land_call_started_at = time.monotonic()
        land_ok, _, land_error, land_timed_out = self._call_service_with_timeout(
            "land",
            lambda: self._land_proxy(
                0, self._land_height, rospy.Duration(self._land_duration)
            ),
        )

        with self._lock:
            if not self._landing_attempt_current_locked(token):
                return False, "landing command completed after its attempt was superseded"
            if self._emergency_latched:
                return False, "emergency took priority over landing completion"
            if not land_ok and not land_timed_out:
                self._converge_landing_attempt_locked(
                    token,
                    "LAND_FAILED",
                    "low-level output stopped but {}".format(land_error),
                    True,
                )
                return False, land_error
            self._landing_command_sent_at = land_call_started_at
            if land_timed_out:
                self._set_state_locked(
                    "LANDING",
                    "{}; land RPC response timed out, so command outcome is unknown".format(
                        reason
                    ),
                )
                return False, "{}; monitoring odometry for touchdown".format(land_error)
            self._set_state_locked("LANDING", reason)
        return True, "streaming stopped; Crazyswarm land command sent"

    def _emergency_callback(self, _request):
        with self._lock:
            if self._emergency_latched:
                if self._state == "EMERGENCY":
                    return TriggerResponse(
                        True, "swarm-wide emergency is already latched"
                    )
                if self._state != "EMERGENCY_FAILED":
                    return TriggerResponse(
                        False,
                        "swarm-wide emergency request is already in progress ({})".format(
                            self._state
                        ),
                    )
            else:
                self._emergency_latched = True
            self._tracking_enabled = False
            self._output_suppressed = True
            self._clear_takeover_wait_locked()
            self._hold_started_at = None
            self._invalidate_landing_attempt_locked()
            self._set_state_locked(
                "EMERGENCY_REQUESTED", "swarm-wide emergency requested by operator"
            )

        try:
            rospy.wait_for_service(
                self._emergency_service_name, timeout=self._service_timeout
            )
        except (rospy.ROSException, rospy.ROSInterruptException) as exc:
            with self._lock:
                self._set_state_locked(
                    "EMERGENCY_FAILED",
                    "swarm-wide emergency is latched but service failed: {}".format(exc),
                )
            return TriggerResponse(False, "emergency service failed: {}".format(exc))

        emergency_ok, _, emergency_error, _ = self._call_service_with_timeout(
            "emergency", self._emergency_proxy
        )
        if not emergency_ok:
            with self._lock:
                self._set_state_locked(
                    "EMERGENCY_FAILED",
                    "swarm-wide emergency is latched but {}".format(emergency_error),
                )
            return TriggerResponse(False, emergency_error)

        with self._lock:
            self._set_state_locked("EMERGENCY", "swarm-wide emergency sent by operator")
        return TriggerResponse(True, "Crazyswarm swarm-wide emergency command sent")

    def _status_timer_callback(self, _event):
        if rospy.is_shutdown():
            return
        with self._lock:
            now = time.monotonic()
            odom_valid, odom_validation = self._validate_odom_locked(now)
            command_valid, command_validation = self._validate_command_locked(
                now,
                check_jump=False,
                check_tracking_error=(
                    self._shadow_validate_tracking_error if self._shadow else True
                ),
            )
            deadman_valid, deadman_validation = self._validate_deadman_locked(now)
            tf_valid, tf_validation = self._validate_crazyswarm_tf_locked()
            log_valid, log_validation = self._validate_crazyswarm_log_locked(now)
            envelope_valid, envelope_validation = (
                self._validate_active_flight_envelope_locked()
            )
            takeover_valid, takeover_validation = self._validate_takeover_locked()
            graph_valid, graph_validation = self._validate_server_graph_locked(now)
            connection_valid, connection_validation = (
                self._validate_crazyswarm_connection_locked(now)
            )
            status = {
                "state": self._state,
                "reason": self._reason,
                "mode": self._mode,
                "shadow_mode": self._shadow,
                "geofence_configured": self._geofence_configured,
                "tracking_enabled": self._tracking_enabled,
                "bodyrate_entry_state": self._bodyrate_entry_state,
                "bodyrate_entry_confirmed": self._bodyrate_entry_confirmed,
                "bodyrate_entry_ever_confirmed": self._bodyrate_entry_ever_confirmed,
                "bodyrate_control_started": self._bodyrate_control_started,
                "output_suppressed": self._output_suppressed,
                "emergency_latched": self._emergency_latched,
                "crazyswarm_server_node": self._crazyswarm_server_node,
                "crazyswarm_graph_valid": graph_valid,
                "crazyswarm_graph_validation": graph_validation,
                "crazyswarm_graph_age": self._age(
                    self._server_graph_received_at, now
                ),
                "crazyswarm_command_connected": connection_valid,
                "crazyswarm_connection_validation": connection_validation,
                "crazyswarm_cmd_stop_connected": self._cmd_stop_pub.get_num_connections()
                > 0,
                "command_age": self._age(self._cmd_received_at, now),
                "odom_age": self._age(self._odom_received_at, now),
                "valid_odom_age": self._age(self._valid_odom_received_at, now),
                "deadman_age": self._age(self._deadman_received_at, now),
                "deadman_asserted": self._deadman_asserted,
                "odom_valid": odom_valid,
                "odom_validation": odom_validation,
                "command_valid": command_valid,
                "command_validation": command_validation,
                "deadman_valid": deadman_valid,
                "deadman_validation": deadman_validation,
                "crazyswarm_tf_valid": tf_valid,
                "crazyswarm_tf_validation": tf_validation,
                "crazyswarm_log_age": self._age(
                    self._crazyswarm_log_received_at, now
                ),
                "crazyswarm_log_valid": log_valid,
                "crazyswarm_log_validation": log_validation,
                "active_flight_envelope_valid": envelope_valid,
                "active_flight_envelope_validation": envelope_validation,
                "takeover_valid": takeover_valid,
                "takeover_validation": takeover_validation,
                "takeover_wait_age": self._age(
                    self._takeover_wait_started_at, now
                ),
                "takeover_wait_baseline_trajectory_id": (
                    self._takeover_wait_baseline_trajectory_id
                ),
                "landing_attempt_active": self._landing_transition_active,
                "landing_generation": self._landing_generation,
                "server_landing_stage": self._server_landing_stage,
                "server_landing_stage_age": self._age(self._server_landing_stage_received_at, now),
            }
        self._publish_status_message(status)

    def _publish_status_message(self,status):
        if rospy.is_shutdown():
            return
        try:
            self._status_pub.publish(String(data=json.dumps(status,sort_keys=True)))
        except rospy.ROSException:
            if not rospy.is_shutdown():
                raise

    def _shutdown_callback(self):
        for name in ("_command_timer","_status_timer","_server_graph_timer"):
            timer=getattr(self,name,None)
            if timer is not None:
                timer.shutdown()
        with self._lock:
            if not self._shadow and self._state not in self.SHUTDOWN_SAFE_STATES:
                rospy.logerr(
                    "Bridge is shutting down in state %s. Complete land, "
                    "stop_after_touchdown, and Crazyswarm DISARM first.",
                    self._state,
                )


if __name__ == "__main__":
    rospy.init_node("ego_crazyswarm_bridge")
    try:
        EgoCrazyswarmBridge()
        rospy.spin()
    except rospy.ROSInitException as exc:
        rospy.logfatal("Failed to initialize EGO-Crazyswarm bridge: %s", exc)
