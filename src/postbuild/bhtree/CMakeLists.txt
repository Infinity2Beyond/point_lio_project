cmake_minimum_required(VERSION 3.8)
project(bhtree)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

install(PROGRAMS
  # scripts/example.py
  scripts/autonomy_node.py
  scripts/local_explorer.py
  scripts/go_to_pose.py
  scripts/find_frontier_goal.py
  scripts/random_location.py
  scripts/robot_navigator.py
  scripts/set_param_action.py
  scripts/markers_behaviours.py
  DESTINATION lib/${PROJECT_NAME}
)

# install(DIRECTORY
#   launch
#   DESTINATION share/${PROJECT_NAME}/
# )

ament_package()
