cmake_minimum_required(VERSION 3.8)
project(cobotta_controllers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(cobotta_msgs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(${PROJECT_NAME} SHARED src/cobotta_controller.cpp src/cobotta_io_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}
  cobotta_msgs controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle
  realtime_tools)

pluginlib_export_plugin_description_file(controller_interface cobotta_controllers.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  # The fake COBOTTA is cobotta_driver's test program, not installed: it is found in the build
  # tree beside this package's (colcon's default layout).
  add_launch_test(test/test_controller_with_fake.py
    TIMEOUT 180
    ENV FAKE_COBOTTA=${CMAKE_BINARY_DIR}/../cobotta_driver/fake_cobotta_server
        ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(cobotta_msgs controller_interface hardware_interface rclcpp
  rclcpp_lifecycle realtime_tools)
ament_package()
