cmake_minimum_required(VERSION 3.0.2)
project(our_ipc)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_BUILD_TYPE "Release")

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

find_package(OsqpEigen REQUIRED)
find_package(yaml-cpp REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  std_msgs
  quadrotor_msgs
  eigen_conversions
  visualization_msgs
  sensor_msgs
  pcl_ros
  mavros
  rosfmt
)

catkin_package(

)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(our_ipc_node
  src/main.cpp
  src/planner.cpp
  include/astar.cpp
  include/mpc.cpp
  include/local_astar.cpp
  include/sfc_cache.cpp
)
target_compile_definitions(our_ipc_node PRIVATE OUR_IPC_TASK_RECOVERY_TEST)
add_dependencies(our_ipc_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(our_ipc_node
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
  ${PCL_LIBRARIES}
  -ldw
  tbb
  OsqpEigen::OsqpEigen
)

add_executable(fast_avoid
  test/fast_avoid.cpp
)
add_dependencies(fast_avoid ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(fast_avoid
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)

# TrackingController attitude feedback and execution protection unit test
add_executable(tracking_controller_test
  test/tracking_controller_test.cpp
)

if(CATKIN_ENABLE_TESTING)
  add_test(NAME tracking_controller_test COMMAND tracking_controller_test)

  add_executable(tube_shrink_test test/tube_shrink_test.cpp include/sfc_cache.cpp)
  add_test(NAME tube_shrink_test COMMAND tube_shrink_test)

  add_executable(task_state_estimator_test test/task_state_estimator_test.cpp)
  add_test(NAME task_state_estimator_test COMMAND task_state_estimator_test)

  add_executable(mpc_plan_reuse_test test/mpc_plan_reuse_test.cpp include/mpc.cpp)
  target_link_libraries(mpc_plan_reuse_test OsqpEigen::OsqpEigen ${catkin_LIBRARIES})
  add_test(NAME mpc_plan_reuse_test COMMAND mpc_plan_reuse_test)

  foreach(contract simulation_budget_alignment_test tube_feasibility_window_test tube_budget_reuse_test)
    add_executable(${contract} test/${contract}.cpp include/sfc_cache.cpp)
    add_test(NAME ${contract} COMMAND ${contract})
  endforeach()

  add_executable(task_ctbr_safety_test test/task_ctbr_safety_test.cpp)
  add_test(NAME task_ctbr_safety_test COMMAND task_ctbr_safety_test)

  add_executable(mpc_solution_guard_test test/mpc_solution_guard_test.cpp include/mpc.cpp)
  target_link_libraries(mpc_solution_guard_test OsqpEigen::OsqpEigen ${catkin_LIBRARIES})
  add_test(NAME mpc_solution_guard_test COMMAND mpc_solution_guard_test)

  add_executable(bodyrate_reference_model_test test/bodyrate_reference_model_test.cpp)
  add_test(NAME bodyrate_reference_model_test COMMAND bodyrate_reference_model_test)
endif()
