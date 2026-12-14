cmake_minimum_required(VERSION 3.16)
project(singularity_avoidance_controller LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)   # 제어 루프라 기본은 최적화 빌드
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(DEPS
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  geometry_msgs
  std_msgs
  kdl_parser
  orocos_kdl
  urdf
  ament_index_cpp
)
find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
foreach(dep ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

# 계산 라이브러리 (ROS 와 무관: 회피 계산 · 실시간용 KDL 기구학)
add_library(avoidance_core SHARED
  src/avoidance.cpp
  src/arm_kinematics.cpp
  src/line_sim.cpp
)
target_include_directories(avoidance_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)
ament_target_dependencies(avoidance_core PUBLIC orocos_kdl kdl_parser)

# ros2_control 컨트롤러 플러그인
add_library(${PROJECT_NAME} SHARED src/singularity_avoidance_controller.cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC avoidance_core)
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${DEPS})
pluginlib_export_plugin_description_file(controller_interface singularity_avoidance_controller.xml)

# 로봇 없이 회피 계산을 돌려 보는 시뮬레이션 (velocity_demo.py 와 같은 상황, 결과를 표로)
add_executable(line_through_singularity tools/line_through_singularity.cpp)
target_link_libraries(line_through_singularity avoidance_core)

install(TARGETS avoidance_core ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS line_through_singularity RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/twist_demo.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(singularity_analysis_cpp REQUIRED)
  set(M0609_URDF "${CMAKE_CURRENT_SOURCE_DIR}/../my_robot_description/urdf/m0609.urdf.xacro")

  # 회피 계산 (DLS · 감속 · 한계) + 특이점을 지나가는 경로 닫힌 루프 시뮬레이션
  ament_add_gtest(test_avoidance test/test_avoidance.cpp)
  target_link_libraries(test_avoidance avoidance_core)
  ament_target_dependencies(test_avoidance singularity_analysis_cpp)
  target_compile_definitions(test_avoidance PRIVATE SA_M0609_URDF="${M0609_URDF}")

  # 플러그인으로 불러올 수 있는지 (pluginlib)
  ament_add_gtest(test_load_controller test/test_load_controller.cpp)
  ament_target_dependencies(test_load_controller controller_interface pluginlib)
endif()

ament_export_include_directories(include)
ament_export_libraries(avoidance_core ${PROJECT_NAME})
ament_export_dependencies(eigen3_cmake_module Eigen3 ${DEPS})
ament_package()
