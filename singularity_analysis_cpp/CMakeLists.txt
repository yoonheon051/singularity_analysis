cmake_minimum_required(VERSION 3.16)
project(singularity_analysis_cpp LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)   # 실시간 분석이라 기본은 최적화 빌드
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# 계산 라이브러리 (ROS 메시지와 무관: JSON · URDF→KDL 기구학 · 특이점 분석)
add_library(singularity_core
  src/json.cpp
  src/kinematics.cpp
  src/singularity.cpp
)
target_include_directories(singularity_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)
ament_target_dependencies(singularity_core PUBLIC orocos_kdl kdl_parser)
set_target_properties(singularity_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS2 노드
add_executable(analyzer src/analyzer_node.cpp)
target_link_libraries(analyzer singularity_core)
ament_target_dependencies(analyzer rclcpp std_msgs sensor_msgs visualization_msgs)

# 계산 시간 재기 (benchmark/compare.sh 가 Python 판과 비교)
add_executable(bench_analysis benchmark/bench_cpp.cpp)
target_link_libraries(bench_analysis singularity_core)

install(TARGETS singularity_core analyzer bench_analysis
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 같은 저장소의 M0609 URDF 와 Python 판이 만든 기준값으로 비교
  ament_add_gtest(test_singularity test/test_singularity.cpp)
  target_link_libraries(test_singularity singularity_core)
  target_compile_definitions(test_singularity PRIVATE
    SA_M0609_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../my_robot_description/urdf/m0609.urdf.xacro"
    SA_REFERENCE_JSON="${CMAKE_CURRENT_SOURCE_DIR}/test/reference.json"
  )
  ament_add_gtest(test_joint_velocity test/test_joint_velocity.cpp)
  target_link_libraries(test_joint_velocity singularity_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(singularity_core)
ament_export_dependencies(eigen3_cmake_module Eigen3 orocos_kdl kdl_parser)
ament_package()
