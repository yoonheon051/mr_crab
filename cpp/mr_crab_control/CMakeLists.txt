cmake_minimum_required(VERSION 3.16)
project(mr_crab_control LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# 계산 (ROS 와 무관): 시험·재생 도구가 그대로 쓴다
add_library(follow_core STATIC src/omx_planar.cpp src/follow_core.cpp src/teleop_core.cpp
  src/go_home_core.cpp src/dance_core.cpp src/rc100_core.cpp src/music_core.cpp)
target_include_directories(follow_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(follow_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(hand_follow_controller src/hand_follow_controller.cpp)
target_link_libraries(hand_follow_controller PRIVATE
  follow_core
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})

add_executable(hand_teleop_controller src/hand_teleop_controller.cpp)
target_link_libraries(hand_teleop_controller PRIVATE
  follow_core
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})

add_executable(go_home src/go_home.cpp)
target_link_libraries(go_home PRIVATE
  follow_core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${control_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

add_executable(dance src/dance.cpp)
target_link_libraries(dance PRIVATE
  follow_core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${control_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

# RC-100 조종기로 팔 움직이기 (rc100_teleop.sh)
add_executable(rc100_teleop src/rc100_teleop.cpp)
target_link_libraries(rc100_teleop PRIVATE
  follow_core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${control_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})

add_executable(music_dance src/music_dance.cpp)
target_link_libraries(music_dance PRIVATE
  follow_core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${control_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

# 관측 CSV 를 다시 돌려 보는 도구 (test/compare_with_python.py 가 씀)
add_executable(replay_follow test/replay_main.cpp)
target_link_libraries(replay_follow PRIVATE follow_core)

install(TARGETS hand_follow_controller hand_teleop_controller go_home dance music_dance rc100_teleop replay_follow DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  add_executable(test_follow_core test/test_follow_core.cpp)
  target_link_libraries(test_follow_core PRIVATE follow_core)
  ament_add_test(test_follow_core
    COMMAND $<TARGET_FILE:test_follow_core>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  add_executable(test_rc100_core test/test_rc100_core.cpp)
  target_link_libraries(test_rc100_core PRIVATE follow_core)
  ament_add_test(test_rc100_core
    COMMAND $<TARGET_FILE:test_rc100_core>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()
