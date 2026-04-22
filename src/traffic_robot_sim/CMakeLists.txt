cmake_minimum_required(VERSION 3.8)
project(traffic_robot_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  traffic_robot_sim/detector_node.py
  traffic_robot_sim/controller_node.py
  traffic_robot_sim/viz_node.py
  traffic_robot_sim/sim_camera_node.py
  traffic_robot_sim/sim_physics_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  worlds
  launch
  models
  urdf
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
