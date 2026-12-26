cmake_minimum_required(VERSION 3.8)
project(mini_submarine)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch urdf worlds rviz config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/motor_driver.py scripts/localization.py scripts/hydrophone_node.py
  scripts/lms_filter.py scripts/leak_classifier.py scripts/camera_node.py
  scripts/event_logger.py scripts/map_export.py scripts/scene_markers.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/common.py DESTINATION lib/${PROJECT_NAME})
ament_package()
