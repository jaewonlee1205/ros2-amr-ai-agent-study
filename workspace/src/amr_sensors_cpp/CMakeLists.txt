cmake_minimum_required(VERSION 3.8)
project(amr_sensors_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 1) ROS 에 의존하지 않는 계산 함수 (헤더 전용 라이브러리)
add_library(scan_utils INTERFACE)
target_include_directories(scan_utils INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 2) ROS 2 노드
add_executable(scan_monitor src/scan_monitor.cpp)
target_link_libraries(scan_monitor scan_utils
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS})

install(TARGETS scan_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

# 3) 단위 테스트
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_utils test/test_scan_utils.cpp)
  target_link_libraries(test_scan_utils scan_utils)
endif()

ament_package()
