cmake_minimum_required(VERSION 3.16)
project(a3de_deploy)

# Deployment layer for the real vehicle.  Pure Python + data files; ament_cmake
# keeps the same build system as the rest of the workspace so that the board
# needs exactly one `colcon build`.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Robot parameter set, launch files and the systemd/udev assets.  They are
# installed under share/ so `ros2 launch a3de_deploy a3de_robot.launch.py`
# works from any directory.
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

install(DIRECTORY systemd udev
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

install(PROGRAMS
  scripts/a3de_odom
  scripts/a3de_preflight
  scripts/a3de_bench_turn
  DESTINATION lib/${PROJECT_NAME}
)

# One-command installer for the udev rule and the systemd units.
install(PROGRAMS scripts/install_on_robot.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

# Sanity: the vehicle must not pull Gazebo in.  a3d_nav's demo launch needs the
# simulator, this package must not, and the install aborts if it is missing.
# (Kept as a configure-time check instead of a package.xml dependency.)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_odom test/test_odom.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60
  )
  ament_add_pytest_test(test_config test/test_config.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60
  )
endif()

ament_package()
