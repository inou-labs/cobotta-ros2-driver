cmake_minimum_required(VERSION 3.8)
project(cobotta_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/bcap.cpp
  src/tcp_socket.cpp
  src/bcap_link.cpp
  src/config.cpp
  src/arm_policy.cpp
  src/cobotta_system.cpp
  src/board.cpp
  src/cobotta_hand.cpp
  src/cobotta_io.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} hardware_interface pluginlib rclcpp rclcpp_lifecycle)

pluginlib_export_plugin_description_file(hardware_interface cobotta_driver.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # Every test runs without a robot: the controller is played by test/fake_cobotta.cpp on
  # 127.0.0.1. Nothing in the default test run opens a connection to a real arm.
  find_package(ament_cmake_gtest REQUIRED)

  add_library(fake_cobotta STATIC test/fake_cobotta.cpp)
  target_include_directories(fake_cobotta PUBLIC include test)
  target_link_libraries(fake_cobotta ${PROJECT_NAME})

  ament_add_gtest(test_bcap test/test_bcap.cpp)
  target_link_libraries(test_bcap ${PROJECT_NAME})

  ament_add_gtest(test_bcap_link test/test_bcap_link.cpp)
  target_link_libraries(test_bcap_link ${PROJECT_NAME})

  ament_add_gtest(test_arm_policy test/test_arm_policy.cpp)
  target_include_directories(test_arm_policy PRIVATE test)
  target_link_libraries(test_arm_policy ${PROJECT_NAME})

  ament_add_gtest(test_cobotta_system test/test_cobotta_system.cpp TIMEOUT 120)
  target_link_libraries(test_cobotta_system ${PROJECT_NAME} fake_cobotta)

  ament_add_gtest(test_cobotta_hand test/test_cobotta_hand.cpp TIMEOUT 120)
  target_link_libraries(test_cobotta_hand ${PROJECT_NAME} fake_cobotta)
  ament_add_gtest(test_cobotta_io test/test_cobotta_io.cpp TIMEOUT 120)
  target_link_libraries(test_cobotta_io ${PROJECT_NAME} fake_cobotta)

  # The fake on its own, for running a whole bringup against it. Built with the tests, never
  # installed.
  add_executable(fake_cobotta_server test/fake_cobotta_main.cpp)
  target_link_libraries(fake_cobotta_server fake_cobotta)

  # A real controller_manager and joint_trajectory_controller against the fake.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_jtc_with_fake.py
    TIMEOUT 180
    ENV FAKE_COBOTTA=$<TARGET_FILE:fake_cobotta_server> ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
