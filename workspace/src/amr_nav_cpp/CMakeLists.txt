cmake_minimum_required(VERSION 3.8)
project(amr_nav_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)

# 1) ROS 에 의존하지 않는 A*·inflation 라이브러리
add_library(astar_core STATIC src/astar.cpp src/inflation.cpp)
target_include_directories(astar_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(astar_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 2) Nav2 플래너 플러그인 (공유 라이브러리)
add_library(amr_astar_planner SHARED src/astar_planner.cpp)
target_link_libraries(amr_astar_planner astar_core
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  nav2_core::nav2_core
  nav2_costmap_2d::nav2_costmap_2d_core
  nav2_util::nav2_util_core
  pluginlib::pluginlib
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS})
pluginlib_export_plugin_description_file(nav2_core astar_plugin.xml)

# 3) 오프라인 시험 도구 (ROS 의존 없음)
add_executable(astar_map_tool src/astar_map_tool.cpp)
target_link_libraries(astar_map_tool astar_core)

install(TARGETS astar_core amr_astar_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS astar_map_tool DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES astar_plugin.xml DESTINATION share/${PROJECT_NAME})

# 4) 단위 테스트
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_astar test/test_astar.cpp)
  target_link_libraries(test_astar astar_core)
endif()

ament_package()
