cmake_minimum_required(VERSION 3.8)
project(inspire_rh56e2_hand_ssc_glove_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  PROGRAMS
    scripts/fake_tactile_glove_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
