cmake_minimum_required(VERSION 3.16)
project(a3d_nav)

# The navigation stack is pure Python, but ament_cmake keeps the whole
# workspace on one build system (ament_cmake + ament_cmake_python).  This is
# the most portable layout for Ubuntu arm64 boards: the same CMake
# configuration, install layout and environment hooks are used everywhere.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install the Python package into lib/python3.x/site-packages and register it
# with the ament index (works for any Python 3 minor version on the board).
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

# Console entry points.  Keeping them as small wrappers avoids depending on
# setuptools/entry-points at runtime and is identical across architectures.
install(PROGRAMS
  scripts/a3d_node
  scripts/a3d_e_node
  scripts/plot_a3d_run
  scripts/plot_a3d_debug
  scripts/lower_bridge
  scripts/lower_emulator
  scripts/a3d_odom
  scripts/enu_bridge
  scripts/surface_builder
  scripts/lio_supervisor
  scripts/goal_router
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_a3d_core test/test_a3d_core.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_a3d_e_core test/test_a3d_e_core.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_scan test/test_scan.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_pose_predictor test/test_pose_predictor.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_gnss_align test/test_gnss_align.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_enu_kf test/test_enu_kf.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_surface_map test/test_surface_map.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_source_v15 test/test_source_v15.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_lower_telem test/test_lower_telem.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60
  )
  ament_add_pytest_test(test_attitude_fallback test/test_attitude_fallback.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60
  )
  ament_add_pytest_test(test_gravity_lpf test/test_gravity_lpf.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_odom test/test_odom.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
endif()

ament_package()
