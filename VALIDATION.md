# Validation record — 2026-10-16

- Inspected installed source and the live ROS graph before selecting interfaces.
- Focused policy/parser/tracker/geometry tests: **48 passed**, including offline
  projection round trips using the actual CARLA Python library's native Map.
- Real ROS/DDS integration test on a separate loopback-only domain: **1 passed**.
  Synthetic SRM messages drove the actual coordinator's subscriptions, state machine
  and asynchronous `tier4_control_msgs/srv/SetStop` client. The fixture rejected the
  first stop; retry succeeded. SRM loss held the stop, a positive pass released only
  the coordinator source, and a second encounter with an external route change
  remained held after passage. No CARLA RPC or live vehicle commands were used.
- Native C++/Python package built successfully in the requested Autoware nested
  workspace: one selected package finished in 24.0 seconds. Final `colcon test
  --base-paths src --packages-select cuip_v2x_emergency_yield` passed both CTest
  suites: **48 focused pytest cases + 1 ROS integration case**. `colcon test-result`
  reports **51 tests, 0 errors, 0 failures, 0 skipped** including the two CTest wrappers.
  The installed launch arguments and both executables were also verified.
- Action-disabled live launch received **106 status samples** in a 12-second check.
  Decoded **1509 traversable road lanelets and 1 mapped shoulder** from the live
  binary map. Received the active three-segment map-frame route and its UUID, live
  localization, projector information and the exact station-19 String SRM stream.
  Projection validation succeeded; no rejected SRM or projection error was reported.
  Final SRM receipt age was about 0.057 s. Both launched nodes exited cleanly.
- Live Autoware mode was **STOP**, with Autoware control enabled; ambulance motion
  did not provide a reliable forward velocity during this check. Accordingly no
  maneuver was initiated. **No live vehicle stop/pass/resume sequence was executed**,
  and no shoulder trajectory was planned or executed. CARLA, Autoware, ambulance
  driving and SRM publishing processes were not restarted or modified.

The synthetic ROS test validates coordination and service semantics, not physical
braking distance, perception, collision avoidance, map survey accuracy or a moving
vehicle's behavior. Scenario 1 shoulder movement remains unsupported by this package;
scenarios 2–6 are covered at policy/ROS-fixture level. A moving-vehicle simulation
acceptance run remains necessary to establish physical fallback stop and resume.
