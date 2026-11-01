cmake_minimum_required(VERSION 3.16)
project(livox_mid360_sim CXX)

# Default to Release on embedded boards: colcon otherwise builds with no
# optimisation, which matters on an RK3588/Jetson class CPU.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(livox_clean src/livox_clean.cpp)
target_compile_features(livox_clean PRIVATE cxx_std_17)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(livox_clean PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Linking the generated message targets differs between ROS 2 releases:
#   * Humble/Jazzy/Lyrical (rosidl >= 4) export ${sensor_msgs_TARGETS};
#   * older releases only provide ament_target_dependencies;
#   * the typesupport target is the portable last-resort fallback.
target_link_libraries(livox_clean PUBLIC rclcpp::rclcpp)
if(DEFINED sensor_msgs_TARGETS)
  target_link_libraries(livox_clean PUBLIC ${sensor_msgs_TARGETS})
elseif(COMMAND ament_target_dependencies)
  ament_target_dependencies(livox_clean sensor_msgs)
else()
  target_link_libraries(livox_clean PUBLIC
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp)
endif()

install(TARGETS livox_clean
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rclcpp sensor_msgs)
ament_package()
