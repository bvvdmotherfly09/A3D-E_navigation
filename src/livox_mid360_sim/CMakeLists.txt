cmake_minimum_required(VERSION 3.16)
project(livox_mid360_sim)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(livox_clean src/livox_clean.cpp)
target_link_libraries(livox_clean PUBLIC rclcpp::rclcpp ${sensor_msgs_TARGETS})

install(TARGETS livox_clean
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
