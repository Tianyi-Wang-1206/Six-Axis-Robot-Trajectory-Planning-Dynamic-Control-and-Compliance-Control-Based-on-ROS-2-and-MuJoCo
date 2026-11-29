cmake_minimum_required(VERSION 3.8)
project(lite6_tests)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY pytest hil scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)
install(FILES pytest.ini
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_action REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(control_msgs REQUIRED)
  find_package(controller_interface REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(hardware_interface REQUIRED)
  find_package(trajectory_msgs REQUIRED)
  find_package(lite6_interfaces REQUIRED)
  find_package(lite6_description REQUIRED)
  find_package(lite6_kinematics REQUIRED)
  find_package(lite6_hardware REQUIRED)
  find_package(lite6_controllers REQUIRED)
  find_package(lite6_planner REQUIRED)
  find_package(lite6_studio_planner REQUIRED)
  find_package(pinocchio REQUIRED)
  find_package(coal REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(Threads REQUIRED)

  add_library(lite6_test_observer SHARED test/support/live_observer.cpp)
  ament_target_dependencies(lite6_test_observer
    ament_index_cpp lite6_interfaces lite6_kinematics lite6_studio_planner)
  target_link_libraries(lite6_test_observer pinocchio::pinocchio)
  install(TARGETS lite6_test_observer LIBRARY DESTINATION lib)

  set(MUJOCO_DIR $ENV{MUJOCO_DIR})
  if(NOT MUJOCO_DIR)
    set(MUJOCO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco-3.9.0")
  endif()
  get_filename_component(MUJOCO_DIR "${MUJOCO_DIR}" ABSOLUTE)
  set(CMAKE_BUILD_RPATH "${MUJOCO_DIR}/lib")
  set(CMAKE_INSTALL_RPATH "${MUJOCO_DIR}/lib")

  # 1. Interfaces, Lock-Free IPC, POSIX SHM, C-Bridge, and Validation Contract Fuzzing
  ament_add_gtest(test_interfaces_ipc
    test/test_interfaces_ipc.cpp
    TIMEOUT 120
  )
  if(TARGET test_interfaces_ipc)
    # Only include header-only simulation_exchange.hpp from lite6_hardware without
    # pulling in MuJoCo/rclcpp/pluginlib shared-library linkage.
    target_include_directories(test_interfaces_ipc PRIVATE ${lite6_hardware_INCLUDE_DIRS})
    ament_target_dependencies(test_interfaces_ipc
      lite6_interfaces
    )
    target_link_libraries(test_interfaces_ipc Threads::Threads rt)
  endif()

  # 2. Analytical Kinematics, Multi-Turn Wrapping, Singularity, and Coal Collision
  ament_add_gtest(test_kinematics_collision
    test/test_kinematics_collision.cpp
    TIMEOUT 120
  )
  if(TARGET test_kinematics_collision)
    ament_target_dependencies(test_kinematics_collision
      ament_index_cpp
      lite6_kinematics
      lite6_description
    )
    target_link_libraries(test_kinematics_collision
      Eigen3::Eigen pinocchio::pinocchio coal::coal Threads::Threads
    )
  endif()

  # 3. Native 3rd-Order OTG, 7-Segment S-Curve, and Multi-Waypoint Joint PVA
  ament_add_gtest(test_otg_scurve_pva
    test/test_otg_scurve_pva.cpp
    TIMEOUT 180
  )
  if(TARGET test_otg_scurve_pva)
    ament_target_dependencies(test_otg_scurve_pva
      ament_index_cpp
      lite6_kinematics
      lite6_studio_planner
    )
    target_link_libraries(test_otg_scurve_pva Eigen3::Eigen pinocchio::pinocchio)
  endif()

  # 4. C3 Curve Geometry, Splines, 3rd-Order TOPP, and Cartesian Direct Collocation
  ament_add_gtest(test_geometry_topp_collocation
    test/test_geometry_topp_collocation.cpp
    TIMEOUT 240
  )
  if(TARGET test_geometry_topp_collocation)
    ament_target_dependencies(test_geometry_topp_collocation
      ament_index_cpp
      lite6_interfaces
      lite6_kinematics
      lite6_studio_planner
    )
    target_link_libraries(test_geometry_topp_collocation Eigen3::Eigen pinocchio::pinocchio)
  endif()

  # 5. DSL Lexer/Parser Security Fuzzing, 5-Stage Compiler, Presets, and Pause Splicing
  ament_add_gtest(test_dsl_compiler_splice
    test/test_dsl_compiler_splice.cpp
    TIMEOUT 240
  )
  if(TARGET test_dsl_compiler_splice)
    ament_target_dependencies(test_dsl_compiler_splice
      ament_index_cpp
      lite6_interfaces
      lite6_kinematics
      lite6_studio_planner
      trajectory_msgs
    )
    target_link_libraries(test_dsl_compiler_splice Eigen3::Eigen pinocchio::pinocchio)
  endif()

  # 6. LuGre Dynamic Friction, Direct MuJoCo GripperControl, and Lite6MujocoSystem Lifecycle/Faults
  ament_add_gtest(test_hardware_physics_lugre_gripper
    test/test_hardware_physics_lugre_gripper.cpp
    TIMEOUT 180
  )
  if(TARGET test_hardware_physics_lugre_gripper)
    target_include_directories(test_hardware_physics_lugre_gripper PRIVATE "${MUJOCO_DIR}/include")
    target_link_directories(test_hardware_physics_lugre_gripper PRIVATE "${MUJOCO_DIR}/lib")
    ament_target_dependencies(test_hardware_physics_lugre_gripper
      rclcpp
      rclcpp_lifecycle
      ament_index_cpp
      diagnostic_msgs
      hardware_interface
      lite6_interfaces
      lite6_kinematics
      lite6_hardware
      lite6_description
    )
    target_link_libraries(test_hardware_physics_lugre_gripper
      mujoco Eigen3::Eigen pinocchio::pinocchio Threads::Threads
    )
  endif()

  # 7. Deterministic In-Process 1 kHz Lite6CTCController White-Box Harness
  ament_add_gtest(test_ctc_controller_unit
    test/test_ctc_controller_unit.cpp
    TIMEOUT 240
  )
  if(TARGET test_ctc_controller_unit)
    ament_target_dependencies(test_ctc_controller_unit
      rclcpp
      rclcpp_action
      rclcpp_lifecycle
      ament_index_cpp
      control_msgs
      controller_interface
      hardware_interface
      trajectory_msgs
      lite6_interfaces
      lite6_controllers
      lite6_description
    )
    target_link_libraries(test_ctc_controller_unit Eigen3::Eigen pinocchio::pinocchio Threads::Threads)
  endif()

  # 8. Tier-2 Python Contract Parity, SHM ABI, TeachingRecording & Synthetic LuGre SysID
  ament_add_pytest_test(test_python_contracts_and_sysid
    pytest/test_python_contracts_and_sysid.py
    TIMEOUT 180
  )

  # 9. Tier-2 Cross-Config Parameter Parity, Presets/DSL Consistency & Headless PyQt5 HMI Suite
  ament_add_pytest_test(test_hmi_and_config_parity
    pytest/test_hmi_and_config_parity.py
    TIMEOUT 180
  )

  # 10. Tier-2 Bringup Launch Contracts & Self-Tests of the V&V Result/Hygiene/Coverage Tooling
  ament_add_pytest_test(test_launch_and_tooling
    pytest/test_launch_and_tooling.py
    TIMEOUT 180
  )
endif()

ament_package()
