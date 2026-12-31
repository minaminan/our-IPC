cmake_minimum_required(VERSION 3.0.2)
project(our_ipc_cf2_support)

find_package(catkin REQUIRED COMPONENTS
  rospy
  mavros_msgs
  geometry_msgs
  nav_msgs
  quadrotor_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  ctbr_runtime/ego_crazyswarm_bridge.py
  scripts/process_exit_monitor.py
  scripts/rc_mode_switch.py
  scripts/land_watchdog.py
  scripts/f1_deadline_guard.py
  scripts/rviz_goal_bridge.py
  scripts/checked_frontend_goal.py
  scripts/gate_session.py
  scripts/task_hover_observer.py
  scripts/geofence_marker.py
  scripts/goal_relay_2d.py
  scripts/mocap_health.py
  scripts/mocap_stream_watchdog.py
  scripts/world_vertical_tilt_check.py
  scripts/diagnose_cf2_frame_alignment.py
  scripts/analyze_cf2_attitude_alignment.py
  scripts/calibrate_hover_seed.py
  scripts/recalibrate_hover_workpoint.py
  scripts/check_obstacle_layout.py
  scripts/bodyrate_symbol_test.py
  scripts/check_cf2_radio_log.py
  scripts/link_quality_report.py
  scripts/task_f0_ground_check.py
  scripts/analyze_flight_bag.py
  scripts/analyze_cf2_landing_bag.py
  scripts/cf2_g01_session.py
  scripts/analyze_cf2_g01.py
  scripts/analyze_run.py
  scripts/calibrate_r_track.py
  scripts/disturbance_test.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY ctbr_runtime/src ctbr_runtime/include
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/ctbr_runtime
)

install(PROGRAMS
  ctbr_runtime/build_ctbr_runtime.sh
  ctbr_runtime/run_ctbr_server.sh
  scripts/cf_arm_mocap_wrapper.sh
  scripts/nokov_id_probe.sh
  scripts/run_sim_one.sh
  scripts/demo_sim.sh
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts
)

install(FILES scripts/env.sh ctbr_runtime/README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts
)
