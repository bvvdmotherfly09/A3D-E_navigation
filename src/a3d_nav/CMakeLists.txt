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
  scripts/gnss_fix
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_a3d_core test/test_a3d_core.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_scan test/test_scan.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_odom_gate test/test_odom_gate.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  # 2026-11-30 实车 bug 的回归测试（见各文件 docstring）：
  #   test_pose_clear   —— 清图/自愈不能把 A3D 位姿清零
  #   test_startup_spin —— 启动自转不能一个 ERR 就宣布完成
  ament_add_pytest_test(test_pose_clear test/test_pose_clear.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  ament_add_pytest_test(test_startup_spin test/test_startup_spin.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  # Host_Computer 分支已在仿真验证过的 A3D-E（D1-D4 脱困）单元测试，原样移植。
  ament_add_pytest_test(test_a3d_e_core test/test_a3d_e_core.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
  # M2：重力方向低通（修复融合地图被抹开）
  ament_add_pytest_test(test_gravity_lpf test/test_gravity_lpf.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120
  )
endif()

ament_package()
