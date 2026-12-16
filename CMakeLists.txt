cmake_minimum_required(VERSION 3.8)
project(syncai_dds_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

# The whitelist and the two domains' DDS configuration. No ROS in it, so the
# test links it alone.
add_library(${PROJECT_NAME}_links STATIC src/links.cpp)
target_include_directories(${PROJECT_NAME}_links PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(dds_bridge_node src/dds_bridge_node.cpp)
target_link_libraries(dds_bridge_node ${PROJECT_NAME}_links)
ament_target_dependencies(dds_bridge_node rclcpp)

install(TARGETS dds_bridge_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch params DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_links test/test_links.cpp)
  target_link_libraries(test_links ${PROJECT_NAME}_links)
endif()

ament_package()
