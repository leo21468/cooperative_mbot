cmake_minimum_required(VERSION 3.8)
project(coop_mbot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(coop_interfaces REQUIRED)

add_executable(waypoint_controller src/waypoint_controller.cpp)
ament_target_dependencies(waypoint_controller rclcpp nav_msgs geometry_msgs tf2 tf2_ros coop_interfaces)

install(TARGETS waypoint_controller DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/fake_base.py scripts/click_to_target.py scripts/coop_viz.py scripts/fast_explorer.py scripts/map_share.py scripts/coop.sh scripts/localize_wander.py scripts/save_map.sh DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
