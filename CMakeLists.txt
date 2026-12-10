cmake_minimum_required(VERSION 3.16)
project(bubble_rob_control LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)                 # use 20 on Lyrical
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)      # the static ZeroMQ client goes into a .so

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

set(ZMQ_CLIENT_DIR $ENV{COPPELIASIM_ROOT_DIR}/programming/zmqRemoteApi/clients/cpp)
add_subdirectory(${ZMQ_CLIENT_DIR} ${CMAKE_BINARY_DIR}/zmq_client EXCLUDE_FROM_ALL)

# hardware plugin
add_library(bubble_rob_system SHARED src/bubble_rob_system.cpp)
target_include_directories(bubble_rob_system PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(bubble_rob_system
  PUBLIC
    hardware_interface::hardware_interface pluginlib::pluginlib
    rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle
  PRIVATE RemoteAPIClient)
target_include_directories(bubble_rob_system PRIVATE ${ZMQ_CLIENT_DIR})   # RemoteAPIClient.h
pluginlib_export_plugin_description_file(hardware_interface bubble_rob_control.xml)

# obstacle avoider node (Step 6)
add_executable(obstacle_avoider src/obstacle_avoider.cpp)
target_include_directories(obstacle_avoider PRIVATE include)   # obstacle_avoider_logic.hpp
target_link_libraries(obstacle_avoider
  rclcpp::rclcpp ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS})

install(TARGETS bubble_rob_system LIBRARY DESTINATION lib)
install(TARGETS obstacle_avoider DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY urdf config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # linters: the test_depends of ament_lint_common in package.xml
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  find_package(nav_msgs REQUIRED)

  # unit tests: plain C++, no ROS communication
  ament_add_gtest(test_obstacle_avoider_logic test/test_obstacle_avoider_logic.cpp)
  target_include_directories(test_obstacle_avoider_logic PRIVATE include)

  ament_add_gtest(test_wheel_angle test/test_wheel_angle.cpp)
  target_include_directories(test_wheel_angle PRIVATE include)

  # hardware plugin: pluginlib loads the installed plugin, as controller_manager does
  ament_add_gtest(test_bubble_rob_system test/test_bubble_rob_system.cpp)
  target_link_libraries(test_bubble_rob_system
    hardware_interface::hardware_interface
    ros2_control_test_assets::ros2_control_test_assets)

  # component test: obstacle_avoider alone; the GTest client is started by the launch test
  ament_add_gtest_executable(test_obstacle_avoider_node test/test_obstacle_avoider_node.cpp)
  target_link_libraries(test_obstacle_avoider_node
    rclcpp::rclcpp ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS})
  add_launch_test(test/test_obstacle_avoider.launch.py
    TIMEOUT 90
    ARGS "test_binary_dir:=${CMAKE_CURRENT_BINARY_DIR}")

  # integration test: bubble_rob.launch.py with mock hardware
  ament_add_gtest_executable(test_bringup test/test_bringup.cpp)
  target_link_libraries(test_bringup
    rclcpp::rclcpp ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS})
  add_launch_test(test/test_bringup.launch.py
    TIMEOUT 150
    ARGS "test_binary_dir:=${CMAKE_CURRENT_BINARY_DIR}" "hardware:=mock")
endif()

ament_package()