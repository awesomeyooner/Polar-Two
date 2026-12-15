cmake_minimum_required(VERSION 3.16)
project(robot_description LANGUAGES C CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# In order to compile external libs
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Dependency list
set(THIS_PACKAGE_INCLUDE_DEPENDS
  ament_cmake
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# Find all dependencies
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Description (urdf, xml, etc)
install(
  DIRECTORY ros2_control urdf rviz launch
  DESTINATION share/${PROJECT_NAME}
)

# Export for AMENT
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
