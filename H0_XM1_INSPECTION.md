# H0: read-only XM1 compatibility inspection

Purpose:
- Identify the command gate that actually runs on XM1: its source revision, installed
  implementation, runtime parameters, service interfaces, topic publishers and QoS.
- Collect what isolated HIL validation needs (`HIL_VALIDATION.md`, sections 7 and 10).

**Read-only.** These commands do not:
- call `set_stop`;
- set any parameter;
- publish any message (no synthetic observation, no mode change, no control command);
- start or stop any process;
- build anything.

| Steps | What they touch |
|---|---|
| 0–6 | Files, git metadata and `/proc` only. No DDS participant |
| 7–10 | Join the vehicle domain as a short-lived **passive observer**: graph queries, QoS queries, subscriptions. `--no-daemon` is used where available, so no background daemon stays behind |
| 11 | **Read-only service calls** into the running Autoware: component list, parameter get/dump. Run them only if approved separately (A1, H0-3) |

Preconditions:
- Autoware is running as for a normal session, with the vehicle stationary.
- Steps 7–11 run in a terminal with the **same** environment as the Autoware launch (step 6 prints it).
- Change nothing in that environment.

Each step writes its output to a file in one directory. Return the archive from step 12.

---

### Step 0: output directory and host

```bash
H0=~/h0_xm1_$(date +%Y%m%d_%H%M%S); mkdir -p "$H0"; cd "$H0"; echo "$H0"
AW=/home/cav/autoware
{ date -Is; hostname; whoami; uname -a; lsb_release -ds; echo "ROS_DISTRO=$ROS_DISTRO"; } 2>&1 | tee 00_host.txt
```

### Step 1: every source repository (revision, number of modified files, path)

```bash
find "$AW/src" -name .git -prune -printf '%h\n' | sort | while read -r r; do
  printf '%s %4s %s\n' "$(git -C "$r" rev-parse --short=12 HEAD)" \
    "$(git --no-optional-locks -C "$r" status --porcelain | wc -l)" "${r#$AW/}"
done 2>&1 | tee 01_repos.txt
```

### Step 2: autoware_launch revision (parameter files; NOT the gate implementation)

```bash
AL=$(dirname "$(grep -rl --include=package.xml '<name>autoware_launch</name>' "$AW/src" | head -1)")
{ echo "autoware_launch package: $AL"
  echo "repo: $(git -C "$AL" rev-parse --show-toplevel)"
  git -C "$AL" rev-parse HEAD
  git -C "$AL" log -1 --format='%cI %s'
  git -C "$AL" remote -v
  git --no-optional-locks -C "$AL" status --porcelain
} 2>&1 | tee 02_autoware_launch.txt
```

### Step 3: vehicle_cmd_gate IMPLEMENTATION source revision (autoware_universe)

```bash
GS=$(dirname "$(grep -rl --include=package.xml '<name>autoware_vehicle_cmd_gate</name>' "$AW/src" | head -1)")
{ echo "gate package: $GS"
  echo "repo: $(git -C "$GS" rev-parse --show-toplevel)"
  echo "repo HEAD: $(git -C "$GS" rev-parse HEAD)"
  echo "last commit touching the gate: $(git -C "$GS" log -1 --format='%H %cI %s' -- .)"
  git -C "$GS" remote -v
  echo "--- uncommitted changes in the gate package:"
  git --no-optional-locks -C "$GS" status --porcelain -- .
  git -C "$GS" diff --stat HEAD -- .
  grep -m1 '<version>' "$GS/package.xml"
  echo "--- compared with the development revision 95a63318c:"
  if git -C "$GS" cat-file -e '95a63318c2f472e55012179e7a8cbec26bdd0ff2^{commit}' 2>/dev/null; then
    git -C "$GS" diff --stat 95a63318c2f472e55012179e7a8cbec26bdd0ff2 HEAD -- . | grep . || echo "no difference in the gate package"
  else
    echo "95a63318c not present in this clone"
  fi
  sha256sum "$GS"/src/*.cpp "$GS"/src/*.hpp
  echo "--- alternative gate package in the source tree:"
  grep -rl --include=package.xml '<name>autoware_control_command_gate</name>' "$AW/src" || echo none
} 2>&1 | tee 03_gate_source.txt
```

### Step 4: installed gate implementation

```bash
IG="$AW/install/autoware_vehicle_cmd_gate"
{ ls -l --time-style=full-iso "$IG/lib/libvehicle_cmd_gate_node.so" "$IG/lib/autoware_vehicle_cmd_gate/"
  readlink -f "$IG/lib/libvehicle_cmd_gate_node.so"
  sha256sum "$IG/lib/libvehicle_cmd_gate_node.so"
  grep -m1 '<version>' "$IG/share/autoware_vehicle_cmd_gate/package.xml"
  ls -d "$AW/install/autoware_control_command_gate" 2>&1
} 2>&1 | tee 04_gate_installed.txt
```

### Step 5: effective parameter files and gate launch arguments

```bash
P="$AW/install/autoware_launch/share/autoware_launch/config/control/vehicle_cmd_gate/vehicle_cmd_gate.param.yaml"
{ sha256sum "$P"; cat "$P"
  sha256sum "$AW/install/autoware_vehicle_cmd_gate/share/autoware_vehicle_cmd_gate/config/vehicle_cmd_gate.param.yaml"
  find "$AW/install" -path '*_description/config/vehicle_info.param.yaml' -exec sha256sum {} \;
  grep -rn --include='*.launch.xml' --include='*.launch.py' \
    -e use_control_command_gate -e check_external_emergency_heartbeat -e vehicle_cmd_gate_param_path \
    "$AW/install/autoware_launch/share/autoware_launch/launch" \
    "$AW/install/tier4_control_launch/share/tier4_control_launch/launch"
} 2>&1 | tee 05_gate_params_files.txt
```

### Step 6: what the running process actually loaded (from /proc; no DDS)

```bash
PID=$(pgrep -f '__node:=control_container' | head -1)
{ echo "--- launch processes:"; pgrep -af 'ros2 launch' || echo none
  echo "control_container pid=$PID"
  ps -o pid,user,lstart,etime -p "$PID"
  tr '\0' ' ' < /proc/$PID/cmdline; echo
  echo "--- DDS environment of the container:"
  tr '\0' '\n' < /proc/$PID/environ | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI|ROS_LOCALHOST_ONLY|ROS_DISTRO)='
  echo "--- gate libraries mapped in the container:"
  grep -E 'vehicle_cmd_gate|control_command_gate' /proc/$PID/maps | awk '{print $6}' | sort -u | while read -r f; do sha256sum "$f"; done
  echo "--- CycloneDDS configuration file (if any):"
  U=$(tr '\0' '\n' < /proc/$PID/environ | sed -n 's/^CYCLONEDDS_URI=//p'); echo "$U"
  case "$U" in file://*) cat "${U#file://}";; esac
} 2>&1 | tee 06_running_process.txt
```

### Step 6b: use exactly the container's DDS environment in this terminal (needed for steps 7–11)

This copies the four variables from the running container. It sets nothing on the vehicle.

```bash
source "$AW/install/setup.bash"
unset ROS_DOMAIN_ID RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_LOCALHOST_ONLY
while IFS= read -r kv; do export "$kv"; done < <(tr '\0' '\n' < /proc/$PID/environ \
  | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI|ROS_LOCALHOST_ONLY)=')
env | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI|ROS_LOCALHOST_ONLY)=' | tee 06b_terminal_env.txt
```

Check that `06b_terminal_env.txt` matches the "DDS environment of the container" lines in
`06_running_process.txt`. If `PID` is empty (Autoware is not running), stop here and report it.

### Step 7: nodes (passive graph query)

```bash
{ ros2 node list --no-daemon | sort
  echo "--- duplicate node names (must be empty):"; ros2 node list --no-daemon | sort | uniq -d
  echo "--- relevant:"; ros2 node list --no-daemon | grep -E 'vehicle_cmd_gate|control_container|control_command_gate|emergency_handler|mrm|duplicated_node|diagnostic_graph|operation_mode|velocity_limit_selector|emergency_yield'
  echo "--- gate node:"; ros2 node info --no-daemon /control/vehicle_cmd_gate
} 2>&1 | tee 07_nodes.txt
```

### Step 8: service interfaces (passive)

```bash
{ ros2 service list -t --no-daemon | grep -E 'vehicle_cmd_gate|/api/autoware/set|/api/operation_mode|pause|external_emergency|emergency_yield'
  ros2 interface show tier4_control_msgs/srv/SetStop
  ros2 interface show tier4_control_msgs/msg/IsStopped
} 2>&1 | tee 08_services.txt
```

### Step 9: topic publishers, subscribers and QoS (passive)

```bash
for t in /control/vehicle_cmd_gate/is_stopped /control/command/control_cmd /control/trajectory_follower/control_cmd \
         /system/fail_safe/mrm_state /system/operation_mode/state /api/operation_mode/state /autoware/engage \
         /control/gate_mode_cmd /localization/kinematic_state /planning/mission_planning/route /api/routing/state \
         /planning/scenario_planning/max_velocity_candidates /planning/scenario_planning/clear_velocity_limit \
         /planning/scenario_planning/max_velocity /vehicle/status/control_mode /v2x/srm /v2x/bsm; do
  echo "===== $t"; ros2 topic info -v --no-daemon "$t"
done 2>&1 | tee 09_topics_qos.txt
```

### Step 10: one sample of the latched state and the command rate (subscriptions only)

```bash
{ echo "--- is_stopped (latched):"
  timeout 10 ros2 topic echo --no-daemon --once --qos-durability transient_local --qos-reliability reliable /control/vehicle_cmd_gate/is_stopped
  echo "--- operation mode:"
  timeout 10 ros2 topic echo --no-daemon --once --qos-durability transient_local --qos-reliability reliable /api/operation_mode/state
  echo "--- MRM state:"
  timeout 10 ros2 topic echo --no-daemon --once /system/fail_safe/mrm_state
  echo "--- effective velocity limit:"
  timeout 10 ros2 topic echo --no-daemon --once --qos-durability transient_local --qos-reliability reliable /planning/scenario_planning/max_velocity
  echo "--- control command rate:"
  timeout 8 ros2 topic hz /control/command/control_cmd
} 2>&1 | tee 10_samples.txt
```

### Step 11 (H0-3, only if approved): read-only service calls into the running Autoware

```bash
{ ros2 component list --no-daemon /control/control_container
  for p in moderate_stop_service_acceleration stop_hold_acceleration emergency_acceleration use_emergency_handling \
           check_external_emergency_heartbeat system_emergency_heartbeat_timeout enable_cmd_limit_filter update_rate \
           stop_check_duration; do
    printf '%s: ' "$p"; ros2 param get --no-daemon /control/vehicle_cmd_gate "$p"
  done
} 2>&1 | tee 11_gate_runtime.txt
ros2 param dump --no-daemon /control/vehicle_cmd_gate > 11_vehicle_cmd_gate_params.yaml 2>&1; wc -l 11_vehicle_cmd_gate_params.yaml
```

### Step 12: archive and return

```bash
cd ~ && tar czf "$H0.tgz" -C "$(dirname "$H0")" "$(basename "$H0")" && ls -l "$H0.tgz"
```

Return `$H0.tgz` together with answers to the DBW questions (`HIL_VALIDATION.md`, section 9.3).

---

## What the results decide

| Question | Answered by | Expected / reference (development machine) |
|---|---|---|
| Which gate implementation runs | steps 3, 4, 6, 11 (`component list`) | `autoware::vehicle_cmd_gate::VehicleCmdGate` in `/control/control_container`; not `autoware_control_command_gate` |
| Gate source revision (distinct from autoware_launch) | step 3 | Last gate commit `3c7389687ba0a66e4ff8bdd2083834a07c004071` (0.48.0), universe HEAD `95a63318c2f472e55012179e7a8cbec26bdd0ff2`, clean |
| autoware_launch revision | step 2 | XM1 reported `6a96351` (dev `78b135d` + 2 commits, no gate change) |
| Installed build matches the source | steps 4, 6 | The library mapped in the container equals the installed one. Binary hashes differ between machines; compare revisions |
| Gate parameters | steps 5, 11 | Parameter file sha256 `af2255ed174a7d58b8a0ba394a8f91a86cc8cb1652faa1c9ce85d031724854aa`; `moderate_stop_service_acceleration` -1.5 |
| Stop interface | step 8 | `/control/vehicle_cmd_gate/set_stop` type `tier4_control_msgs/srv/SetStop` |
| `is_stopped` publisher and QoS | step 9 | One publisher (`vehicle_cmd_gate`), RELIABLE, TRANSIENT_LOCAL, depth 1 |
| No other stop or velocity senders, no duplicate nodes | steps 7, 9 | No unexpected `set_stop` caller sources in `is_stopped`; `uniq -d` empty |
| `/v2x/srm`, `/v2x/bsm` publishers | step 9 | Only the real V2X bridge. No test generator |
