cmake_minimum_required(VERSION 3.14)
project(cuip_v2x_emergency_yield)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
foreach(dep rclcpp std_msgs autoware_map_msgs autoware_lanelet2_extension lanelet2_core lanelet2_routing lanelet2_traffic_rules)
  find_package(${dep} REQUIRED)
endforeach()
add_executable(map_observer src/map_observer.cpp)
target_compile_features(map_observer PUBLIC cxx_std_17)
ament_target_dependencies(map_observer rclcpp std_msgs autoware_map_msgs autoware_lanelet2_extension lanelet2_core lanelet2_routing lanelet2_traffic_rules)
install(TARGETS map_observer DESTINATION lib/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})
option(CUIP_INSTALL_SIM_TOOLS "Install CARLA simulation tools" ON)

install(PROGRAMS
  scripts/emergency_yield
  scripts/reset_stop
  DESTINATION lib/${PROJECT_NAME}
)

if(CUIP_INSTALL_SIM_TOOLS)
  install(PROGRAMS
    scripts/integration_runner
    scripts/run_integration.sh
    scripts/inspect_shoulder_runtime
    DESTINATION lib/${PROJECT_NAME}
  )
endif()
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE PATTERN "*.before_*" EXCLUDE)
install(FILES PHASE1_READINESS.md README.md VALIDATION.md INTEGRATION_VALIDATION.md SHOULDER_PULL_OVER.md NATIVE_PULL_OVER.md DESTINATION share/${PROJECT_NAME})
if(CUIP_INSTALL_SIM_TOOLS)
  install(DIRECTORY validation DESTINATION share/${PROJECT_NAME})
endif()
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(policy_and_geometry test/test_core.py)
  ament_add_pytest_test(map_info_projection test/test_map_info_projection.py)
  ament_add_pytest_test(shoulder_screening test/test_shoulder_search.py)
  ament_add_pytest_test(shoulder_safety_diagnostics test/test_safety_diagnostics.py)
  ament_add_pytest_test(generic_shoulders test/test_generic_shoulders.py)
  ament_add_pytest_test(native_pull_over test/test_native_pull_over.py)
  ament_add_pytest_test(native_routing_adapter test/test_routing_adapter.py)
  ament_add_pytest_test(native_node_dry_run test/test_native_node.py)
  ament_add_pytest_test(phase1_readiness test/test_phase1_readiness.py)
  ament_add_pytest_test(runner_lifecycle test/test_runner_lifecycle.py)
  ament_add_pytest_test(ros_integration test/test_ros_integration.py TIMEOUT 90)
endif()
ament_package()
