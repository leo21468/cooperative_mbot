cmake_minimum_required(VERSION 3.8)
project(coop_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(coop_interfaces REQUIRED)

include_directories(include)

add_executable(auctioneer src/auctioneer.cpp)
ament_target_dependencies(auctioneer rclcpp coop_interfaces)

add_executable(bidder src/bidder.cpp)
ament_target_dependencies(bidder rclcpp nav_msgs coop_interfaces)

install(TARGETS auctioneer bidder DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/mock_controller.py scripts/record_bag.sh scripts/analyze_bag.py scripts/add_target.sh scripts/pose_sample.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch maps DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_auction_core test/test_auction_core.cpp)
  target_include_directories(test_auction_core PRIVATE include)
endif()

ament_export_include_directories(include)
ament_package()
