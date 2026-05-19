cmake_minimum_required(VERSION 3.8)
project(3d_lidar_scanner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install launch and URDF/xacro directories
install(
  DIRECTORY launch description
  DESTINATION share/${PROJECT_NAME}
)

# Install the RViz config file (was missing — RViz would silently open without it)
install(
  FILES config.rviz
  DESTINATION share/${PROJECT_NAME}
)

# Install the Python node as an executable
install(
  PROGRAMS
    scripts/scan_to_cloud.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
