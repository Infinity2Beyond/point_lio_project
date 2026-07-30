cmake_minimum_required(VERSION 3.8)
project(pd_find_pattern)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL 1.3 REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(marker_interfaces REQUIRED)


link_directories(${PCL_LIBRARY_DIRS})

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


# prefer Ninja + ccache when available (overridable via colcon args)
if(NOT DEFINED CMAKE_CXX_COMPILER_LAUNCHER AND (EXISTS "/usr/bin/ccache"))
  set(CMAKE_CXX_COMPILER_LAUNCHER ccache CACHE STRING "Use ccache if available" FORCE)
  set(CMAKE_C_COMPILER_LAUNCHER ccache CACHE STRING "Use ccache if available" FORCE)
endif()


add_executable(find_pattern src/find_pattern.cpp src/utils.cpp)

# enable precompiled headers to speed up compile of large headers
if (CMAKE_VERSION VERSION_GREATER_EQUAL "3.16")
  target_precompile_headers(find_pattern PRIVATE 
    <memory>
    <vector>
    <string>
    <rclcpp/rclcpp.hpp>
    <sensor_msgs/msg/point_cloud2.hpp>
  )
endif()


ament_target_dependencies(find_pattern rclcpp std_msgs sensor_msgs pcl_ros visualization_msgs marker_interfaces)

target_link_libraries(find_pattern ${PCL_LIBRARIES})

target_include_directories(find_pattern PRIVATE 
  ${PCL_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include  
)


install(TARGETS
  find_pattern
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
