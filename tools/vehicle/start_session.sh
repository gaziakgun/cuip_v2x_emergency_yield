#!/usr/bin/env bash
# start_session.sh <profile> — start the session bag FIRST, verify it records, then print the commands of the
# other terminals (approval check, coordinator launch, station, observer). Profiles: vehicle_hil_h3,
# vehicle_hil_pullover (vehicle_hil_h2b also works). Run it in the approved shell (domain 5, the approved
# CycloneDDS XML) with the workspace sourced.
#
#   BAG_DIR   parent folder of the bag (default ~/v2x_bags)
#   MAP_DIR   the speed-limited map folder to print in the launch line (optional)
#
# The bag is a detached process group; its PID is in /tmp/<profile>_bag.pid and its log in
# /tmp/<profile>_bag.log. Stop it at the end of the session with:  kill -INT -$(cat /tmp/<profile>_bag.pid)
# Refuses (exit 1, bag stopped) if the recorder is not running, has written no bag file, or has not
# subscribed to /localization/kinematic_state within 15 s.
set -u
profile="${1:-}"
case "$profile" in
  vehicle_hil_h3|vehicle_hil_pullover|vehicle_hil_h2b) ;;
  *) echo "usage: start_session.sh vehicle_hil_h3|vehicle_hil_pullover|vehicle_hil_h2b" >&2; exit 2;;
esac
command -v ros2 >/dev/null || { echo "start_session: ros2 not on PATH (source the workspace first)" >&2; exit 2; }
pidfile="/tmp/${profile}_bag.pid"; baglog="/tmp/${profile}_bag.log"
if [ -f "$pidfile" ] && kill -0 "$(cat "$pidfile")" 2>/dev/null; then
  echo "start_session: a bag of this profile is already recording (PID $(cat "$pidfile")); stop it first" >&2; exit 1
fi

# Topics: the H2b list (H2B_SESSION_COMMANDS.md) + the pull-over route/goal topics.
common='/raptor_dbw_interface/(brake_report|accelerator_pedal_report|steering_report|dbw_enabled|fault_actions_report|wheel_speed_report|imu/data_raw|accelerator_pedal_cmd|brake_cmd|steering_cmd|gear_cmd|misc_cmd|global_enable_cmd|enable|disable|can_tx|can_rx)'
common+='|/control/vehicle_cmd_gate/is_stopped|/control/command/control_cmd'
common+='|/v2x/emergency_yield/(status|heartbeat|faults|supervisor/status|supervisor/heartbeat)|/v2x_hil/observations/bsm'
common+='|/localization/kinematic_state|/vehicle/status/velocity_status|/api/operation_mode/state'
common+='|/sensing/imu/imu_data|/sensing/novatel/oem7/imu/data'
common+='|/planning/scenario_planning/(max_velocity_default|max_velocity|current_max_velocity)'
pull='|/planning/mission_planning/route|/api/routing/(state|route)|/planning/scenario_planning/modified_goal'
pull+='|/v2x/emergency_yield/shoulder_candidates|/planning/scenario_planning/trajectory'
pull+='|/vehicle/status/(steering_status|turn_indicators_status)|/control/command/turn_indicators_cmd'
regex="^(${common}"
[ "$profile" = vehicle_hil_pullover ] && regex+="${pull}"
regex+=')$'

stamp=$(date -u +%Y%m%dT%H%MZ)
out="${BAG_DIR:-$HOME/v2x_bags}/${profile}_${stamp}"
mkdir -p "$(dirname "$out")"
setsid ros2 bag record -o "$out" -e "$regex" > "$baglog" 2>&1 < /dev/null &
bag=$!
echo "$bag" > "$pidfile"
echo "bag: $out (PID $bag, log $baglog)"

ok=''
for _ in $(seq 1 30); do
  sleep 0.5
  kill -0 "$bag" 2>/dev/null || break
  if ls "$out"/*.db3 >/dev/null 2>&1 && grep -q "Subscribed to topic '/localization/kinematic_state'" "$baglog"; then ok=1; break; fi
done
if [ -z "$ok" ]; then
  echo "start_session: REFUSED — the bag is not recording (process alive: $(kill -0 "$bag" 2>/dev/null && echo yes || echo no);" \
       "bag file: $(ls "$out"/*.db3 2>/dev/null | head -1 || true); kinematic_state subscribed: no). Last log lines:" >&2
  tail -5 "$baglog" >&2
  kill -INT -"$bag" 2>/dev/null; sleep 2; kill -KILL -"$bag" 2>/dev/null
  rm -f "$pidfile"
  exit 1
fi
echo "bag RECORDING: $(grep -c 'Subscribed to topic' "$baglog") topics so far (others are added when they appear)"

stage=$(case "$profile" in vehicle_hil_h3) echo H3;; vehicle_hil_pullover) echo PULLOVER;; *) echo H2b;; esac)
cat <<EOF

=== ${profile} (stage ${stage}) — next terminals ===
Check (once):  ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py --check --profile ${profile}
               -> 'all approved-mode rules pass'
Map:           Autoware runs on the speed-limited map copy${MAP_DIR:+ (${MAP_DIR})} (see the session doc).
T2 launch:     ros2 launch cuip_v2x_emergency_yield ${profile}.launch.py authorize_hil:=${profile} vehicle_model:=pacifica_vehicle
T3 station:    ros2 run cuip_v2x_emergency_yield hil_test_station --profile ${profile} \\
                 --status-socket /tmp/${profile}_station.sock --command-fifo /tmp/${profile}_cmd \\
                 --log /tmp/${profile}_station.log
T4 observer:   vehicle_test_arch_c_observer --status-socket /tmp/${profile}_station.sock
Commands:      s status | s arm | s ack | ...   (tools/vehicle/s; or type in T3)
Per run:       v_auto.sh   then  end_run.sh   (after B + disengage);  cleanup.sh between runs
Stop the bag:  kill -INT -\$(cat ${pidfile})
EOF
