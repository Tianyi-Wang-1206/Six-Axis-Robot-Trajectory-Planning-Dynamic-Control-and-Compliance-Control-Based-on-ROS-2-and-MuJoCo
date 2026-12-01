cmake_minimum_required(VERSION 3.8)
project(lite6_hardware)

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
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(lite6_interfaces REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(Threads REQUIRED)
find_package(glfw3 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

set(MUJOCO_DIR "" CACHE PATH "Path to MuJoCo directory (defaults to bundled workspace mujoco-3.9.0)")
set(_bundled_mujoco_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco-3.9.0")
if(NOT MUJOCO_DIR)
  if(EXISTS "${_bundled_mujoco_dir}/include/mujoco/mujoco.h")
    set(MUJOCO_DIR "${_bundled_mujoco_dir}")
  elseif(DEFINED ENV{MUJOCO_DIR} AND NOT "$ENV{MUJOCO_DIR}" STREQUAL "")
    set(MUJOCO_DIR "$ENV{MUJOCO_DIR}")
  else()
    set(MUJOCO_DIR "${_bundled_mujoco_dir}")
  endif()
endif()
get_filename_component(MUJOCO_DIR "${MUJOCO_DIR}" ABSOLUTE)
set(MUJOCO_INCLUDE_DIR "${MUJOCO_DIR}/include")
unset(MUJOCO_LIBRARY CACHE)
find_library(MUJOCO_LIBRARY
  NAMES mujoco libmujoco.so.3.9.0
  PATHS "${MUJOCO_DIR}/lib"
  NO_DEFAULT_PATH
)
if(NOT EXISTS "${MUJOCO_INCLUDE_DIR}/mujoco/mujoco.h" OR NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR
    "Could not locate MuJoCo headers and shared library under '${MUJOCO_DIR}'. "
    "Expected '${MUJOCO_DIR}/include/mujoco/mujoco.h' and '${MUJOCO_DIR}/lib/libmujoco.so'. "
    "Override with -DMUJOCO_DIR=/path/to/mujoco if using a custom installation.")
endif()
get_filename_component(MUJOCO_REAL_LIBRARY "${MUJOCO_LIBRARY}" REALPATH)
get_filename_component(MUJOCO_LIB_DIR "${MUJOCO_REAL_LIBRARY}" DIRECTORY)

add_library(${PROJECT_NAME} SHARED src/lite6_mujoco_system.cpp src/gripper_control.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${MUJOCO_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
  ament_index_cpp
  diagnostic_msgs
  lite6_interfaces
  realtime_tools
  std_msgs
)
target_link_libraries(${PROJECT_NAME} "${MUJOCO_REAL_LIBRARY}" Threads::Threads yaml-cpp)
set_target_properties(${PROJECT_NAME} PROPERTIES
  BUILD_RPATH "${MUJOCO_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN"
)

add_executable(mujoco_viewer src/mujoco_viewer.cpp)
target_include_directories(mujoco_viewer PRIVATE "${MUJOCO_INCLUDE_DIR}")
ament_target_dependencies(mujoco_viewer rclcpp ament_index_cpp lite6_interfaces)
target_link_libraries(mujoco_viewer "${MUJOCO_REAL_LIBRARY}" glfw Threads::Threads)
set_target_properties(mujoco_viewer PROPERTIES
  BUILD_RPATH "${MUJOCO_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN/.."
)

add_executable(robot_description_publisher src/robot_description_publisher.cpp)
ament_target_dependencies(robot_description_publisher rclcpp std_msgs)

install(TARGETS mujoco_viewer robot_description_publisher DESTINATION lib/${PROJECT_NAME})

pluginlib_export_plugin_description_file(hardware_interface lite6_hardware.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(PROGRAMS "${MUJOCO_REAL_LIBRARY}"
  DESTINATION lib)

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include "${MUJOCO_INCLUDE_DIR}")
ament_export_libraries(${PROJECT_NAME} "${MUJOCO_REAL_LIBRARY}")
ament_export_dependencies(rclcpp hardware_interface pluginlib ament_index_cpp diagnostic_msgs lite6_interfaces realtime_tools std_msgs)

ament_package()
