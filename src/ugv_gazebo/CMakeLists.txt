cmake_minimum_required(VERSION 3.16)
project(ugv_gazebo)

# Worlds, bridge configs, launch files and Python utilities.  No compiled
# artifacts, therefore no architecture-specific flags are used.
find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch config models
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

install(PROGRAMS
  scripts/odom_tf.py
  scripts/gen_heightmap.py
  scripts/sim_selftest.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # No compiled tests; keep the option so downstream CI can enable BUILD_TESTING
  # without configuring extra dependencies.
  message(STATUS "ugv_gazebo: tests are run through the a3d_nav package")
endif()

ament_package()
