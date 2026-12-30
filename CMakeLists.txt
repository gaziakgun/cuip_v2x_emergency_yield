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
install(PROGRAMS
  scripts/emergency_yield
  scripts/reset_stop
  scripts/hil_test_station
  scripts/yield_supervisor
  tools/vehicle_hil_approval_values.py
  tools/h2_session_bag_check.py
  tools/h2b_run_analysis.py
  tools/h3_run_analysis.py
  tools/make_speed_limited_map.py
  tools/make_split_map.py
  tools/vehicle/s
  tools/vehicle/start_session.sh
  tools/vehicle/v_auto.sh
  tools/vehicle/end_run.sh
  tools/vehicle/cleanup.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(FILES PHASE1_READINESS.md README.md SHOULDER_PULL_OVER.md NATIVE_PULL_OVER.md DEPLOYMENT.md EV_CLASSIFIER.md ARCH_C.md PARTICIPANTS_DOMAIN5.md H2_TEST_CARD.md GATE_MANUAL_MODE.md H2_REVIEW_PACKAGE.md A2_DEPLOYMENT_PLAN.md H2B_SESSION_COMMANDS.md H3_SESSION_COMMANDS.md PULLOVER_SESSION_COMMANDS.md docs/XM1_DBW_FINDINGS.md DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(policy_and_geometry test/test_core.py)
  ament_add_pytest_test(radius_trigger test/test_radius_trigger.py)
  ament_add_pytest_test(option_a_radius_policy test/test_option_a_radius_policy.py)
  ament_add_pytest_test(deployment_completion test/test_deployment_completion.py)
  ament_add_pytest_test(upstream_and_timing test/test_upstream_and_timing.py)
  ament_add_pytest_test(live_route_format test/test_live_route_format.py)
  ament_add_pytest_test(tick_freshness test/test_tick_freshness.py)
  ament_add_pytest_test(refuge_approach test/test_refuge_approach.py)
  ament_add_pytest_test(map_info_projection test/test_map_info_projection.py)
  ament_add_pytest_test(shoulder_screening test/test_shoulder_search.py)
  ament_add_pytest_test(shoulder_safety_diagnostics test/test_safety_diagnostics.py)
  ament_add_pytest_test(generic_shoulders test/test_generic_shoulders.py)
  ament_add_pytest_test(native_pull_over test/test_native_pull_over.py)
  ament_add_pytest_test(native_routing_adapter test/test_routing_adapter.py)
  ament_add_pytest_test(native_node_dry_run test/test_native_node.py)
  ament_add_pytest_test(phase1_readiness test/test_phase1_readiness.py)
  ament_add_pytest_test(task5g_dynamic_authorization test/test_task5g_dynamic_authorization.py)
  ament_add_pytest_test(no_simulation_dependency test/test_no_simulation_dependency.py)
  ament_add_pytest_test(srm_hold_and_release test/test_srm_hold.py)
  ament_add_pytest_test(retrigger test/test_retrigger.py)
  ament_add_pytest_test(ev_classifier test/test_ev_classifier.py)
  ament_add_pytest_test(ev_inputs test/test_ev_inputs.py)
  ament_add_pytest_test(ev_association test/test_ev_association.py)
  ament_add_pytest_test(ev_split_gate test/test_ev_split_gate.py)
  ament_add_pytest_test(planning_factors test/test_planning_factors.py)
  ament_add_pytest_test(ev_duplicates test/test_ev_duplicates.py)
  ament_add_pytest_test(move_over test/test_move_over.py)
  ament_add_pytest_test(watchdog test/test_watchdog.py)
  ament_add_pytest_test(hil_stop_acknowledgment test/test_hil_stop_acknowledgment.py)
  ament_add_pytest_test(f5_retry_deadline test/test_f5_retry_deadline.py)
  ament_add_pytest_test(supervisor_gate_trust test/test_supervisor_gate_trust.py)
  ament_add_pytest_test(arch_c test/test_arch_c.py)
  ament_add_pytest_test(vehicle_hil_approval test/test_vehicle_hil_approval.py)
  ament_add_pytest_test(h2_session_bag_check test/test_h2_session_bag_check.py)
  ament_add_pytest_test(h2b test/test_h2b.py)
  ament_add_pytest_test(h3_pullover test/test_h3_pullover.py)
  ament_add_pytest_test(h2b_run_analysis test/test_h2b_run_analysis.py)
  # ~60 s of real-gate scenarios: the CTest default (60 s) is too tight.
  ament_add_pytest_test(real_gate_integration test/test_real_gate_integration.py TIMEOUT 180)
  # Opt-in (H1B_COMPLETE_COORDINATOR=1) and isolated only; skipped otherwise. HIL_VALIDATION.md §11.2.
  ament_add_pytest_test(h1b_complete_coordinator test/test_h1b_complete_coordinator.py TIMEOUT 1800)
  ament_add_pytest_test(ev_pullover test/test_ev_pullover.py)
  ament_add_pytest_test(test_dynamic_timing test/test_dynamic_timing.py)
  ament_add_pytest_test(simulator_rear_yield test/test_simulator_rear_yield.py)
  ament_add_pytest_test(shoulder_rules test/test_shoulder_rules.py)
  ament_add_pytest_test(goal_elevation test/test_goal_elevation.py)
  ament_add_pytest_test(approach_tail test/test_approach_tail.py)
  ament_add_pytest_test(nearby_shoulder test/test_nearby_shoulder.py)
  ament_add_pytest_test(rejection_recovery test/test_rejection_recovery.py)
  ament_add_pytest_test(vehicle_deployment_hardening test/test_vehicle_deployment_hardening.py)
  ament_add_pytest_test(vehicle_inspection_tool test/test_vehicle_inspection_tool.py)
  ament_add_pytest_test(make_split_map test/test_make_split_map.py)
  ament_add_pytest_test(hypothetical_shadow test/test_hypothetical_shadow.py)
  ament_add_pytest_test(ros_integration test/test_ros_integration.py TIMEOUT 90)
endif()
ament_package()
