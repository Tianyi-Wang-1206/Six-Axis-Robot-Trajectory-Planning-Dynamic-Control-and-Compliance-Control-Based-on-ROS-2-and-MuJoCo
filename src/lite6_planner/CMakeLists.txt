cmake_minimum_required(VERSION 3.8)
project(lite6_planner)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(LITE6_ENABLE_NATIVE_TUNE "Enable -mtune=native scheduling on non-Debug builds without changing ABI" ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall -Wextra -Wpedantic
    "$<$<NOT:$<CONFIG:Debug>>:-O3>"
    "$<$<NOT:$<CONFIG:Debug>>:-DNDEBUG>"
    "$<$<NOT:$<CONFIG:Debug>>:-fno-math-errno>"
    "$<$<NOT:$<CONFIG:Debug>>:-ffp-contract=fast>")
  if(LITE6_ENABLE_NATIVE_TUNE)
    include(CheckCXXCompilerFlag)
    check_cxx_compiler_flag("-mtune=native" COMPILER_SUPPORTS_MTUNE_NATIVE)
    if(COMPILER_SUPPORTS_MTUNE_NATIVE)
      add_compile_options("$<$<NOT:$<CONFIG:Debug>>:-mtune=native>")
    endif()
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(lite6_interfaces REQUIRED)
find_package(lite6_kinematics REQUIRED)
find_package(lite6_studio_planner REQUIRED)
find_package(pinocchio REQUIRED)

add_executable(lite6_planner_node
  src/lite6_planner_node.cpp
  src/motion_planner.cpp
  src/supervisor.cpp)
target_include_directories(lite6_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(lite6_planner_node
  rclcpp rclcpp_action std_msgs trajectory_msgs
  control_msgs ament_index_cpp lite6_interfaces
  lite6_kinematics lite6_studio_planner)
target_link_libraries(lite6_planner_node pinocchio::pinocchio)

install(TARGETS lite6_planner_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp rclcpp_action std_msgs
  trajectory_msgs control_msgs ament_index_cpp lite6_interfaces
  lite6_kinematics lite6_studio_planner)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_debugging_supervisor
    test/test_supervisor.cpp
    src/supervisor.cpp
    src/motion_planner.cpp
    TIMEOUT 120
  )
  if(TARGET test_debugging_supervisor)
    target_include_directories(test_debugging_supervisor PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    ament_target_dependencies(test_debugging_supervisor
      rclcpp rclcpp_action std_msgs trajectory_msgs
      control_msgs ament_index_cpp lite6_interfaces
      lite6_kinematics lite6_studio_planner)
    target_link_libraries(test_debugging_supervisor pinocchio::pinocchio)
  endif()
endif()

ament_package()
