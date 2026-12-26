cmake_minimum_required(VERSION 3.16)
project(lle_dfsm)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

# ros2_control controller plugin: lle_dfsm/DfsmController
add_library(dfsm_controller SHARED src/dfsm_controller.cpp)
target_include_directories(dfsm_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(dfsm_controller controller_interface hardware_interface pluginlib
  rclcpp rclcpp_lifecycle realtime_tools std_msgs)
pluginlib_export_plugin_description_file(controller_interface dfsm_controller_plugin.xml)

install(TARGETS dfsm_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

# Python package: Bayesian range search, offline paper model, Gazebo trial runner
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/bo_range_search scripts/dfsm_trials
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_dfsm_core test/test_dfsm_core.cpp)
  target_include_directories(test_dfsm_core PRIVATE include)
  ament_add_gtest(test_trial_request test/test_trial_request.cpp ENV ROS_LOCALHOST_ONLY=1)
  target_link_libraries(test_trial_request dfsm_controller)
  ament_add_pytest_test(test_dfsm_python test
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 600)
endif()

ament_export_include_directories(include)
ament_export_libraries(dfsm_controller)
ament_export_dependencies(controller_interface hardware_interface rclcpp rclcpp_lifecycle
  realtime_tools std_msgs)
ament_package()
