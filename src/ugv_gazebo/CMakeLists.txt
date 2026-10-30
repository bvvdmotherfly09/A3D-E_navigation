cmake_minimum_required(VERSION 3.16)
project(ugv_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch config models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/odom_tf.py
  scripts/gen_heightmap.py
  scripts/sim_selftest.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
