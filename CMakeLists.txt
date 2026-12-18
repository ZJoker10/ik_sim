cmake_minimum_required(VERSION 3.8)
project(ik_sim NONE)

find_package(ament_cmake REQUIRED)

# Executables for `ros2 run ik_sim <node>`
install(
  PROGRAMS
    scripts/mujoco_sim_node.py
    scripts/arm_to_sim_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

# Launch files, MJCF model, and helper scripts used by the launch file.
install(DIRECTORY launch models DESTINATION share/${PROJECT_NAME})
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)
install(FILES README.md requirements.txt DESTINATION share/${PROJECT_NAME})

ament_package()
