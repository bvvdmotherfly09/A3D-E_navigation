cmake_minimum_required(VERSION 3.16)
project(ugv_description)

# Resource-only package: no compilation, so it builds unchanged on x86_64 and
# arm64 (RK3588, Raspberry Pi, Jetson, ...).  All paths are relative to the
# package share directory, which keeps the installed tree relocatable.
find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf rviz
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

ament_package()
