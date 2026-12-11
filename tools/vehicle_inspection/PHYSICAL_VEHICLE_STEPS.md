# Physical-vehicle steps: install → read-only inspection → shadow start

Three **separate** steps. Run each only when the previous one has been reviewed and the next one
is explicitly approved. Nothing here activates the vehicle: there is no `mode:=` and no
`authorize_active:=` anywhere in this file. Placeholders: `<autoware_ws>` is the vehicle's
Autoware workspace, `<vehicle_model>` comes from the inspection report, and `<REVIEWED_COMMIT>` is
the reviewed head of draft PR #4.

Use the shell the vehicle operator uses, with the vehicle's own setup files. Do not change
`ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `ROS_LOCALHOST_ONLY` or the DDS configuration. Do not use sudo.

## Step 1: install (no ROS graph is joined)

Get the source. The repository is private: authenticate with a read-only credential, such as a
deploy key or a `gh auth login` token, and never write a token into a URL or a file in the clone.
```bash
test ! -e ~/emergency_yield_ws && mkdir -p ~/emergency_yield_ws/src    # refuse to reuse an existing workspace
cd ~/emergency_yield_ws/src
git clone --branch feature/vehicle-deployment-hardening --single-branch \
    https://github.com/gaziakgun/cuip_v2x_emergency_yield.git cuip_v2x_emergency_yield
cd cuip_v2x_emergency_yield
git checkout --detach <REVIEWED_COMMIT>
git log -1 --format='%H %s'          # must print <REVIEWED_COMMIT>
git status --porcelain               # must print nothing
(cd tools/vehicle_inspection && sha256sum -c SHA256SUMS)    # both files: OK
```
Build, in a new shell:
```bash
source /opt/ros/humble/setup.bash
source <autoware_ws>/install/setup.bash
cd ~/emergency_yield_ws
colcon build --packages-select cuip_v2x_emergency_yield
sha256sum install/cuip_v2x_emergency_yield/share/cuip_v2x_emergency_yield/config/vehicle_*.yaml
```
Expected configuration hashes (unchanged since `3e9a284`):
```
291843dc2369c15104dea0e45b70ab9d9ba2d7fb59c9aa26a361dbe723d5f978  vehicle_in_lane_stop.yaml
ca82a5d343f6195c18e36b3231f0c177b156b62d4cf0ebc34a0dd25c17bcae03  vehicle_native_pull_over.yaml
c4ce3b583eaf440fb1ed63ad55a5d01b613cdd09194fe8443254af0a51f70206  vehicle_shadow.yaml
```
**Do not run `colcon test` on the vehicle computer.** The unit tests start coordinator nodes in
the current ROS domain, some with actions enabled. The tests are run on a development machine
for the reviewed commit.

Stop here and report: the commit line, `git status`, the checksum results and the configuration hashes.

## Step 2: read-only inspection (the coordinator is NOT started)

New shell, vehicle environment only (this package's install is not needed and not sourced):
```bash
source /opt/ros/humble/setup.bash
source <autoware_ws>/install/setup.bash
T=~/emergency_yield_ws/src/cuip_v2x_emergency_yield/tools/vehicle_inspection
```
2a. Host only (joins no DDS domain):
```bash
python3 $T/ey_vehicle_inspect.py --host-only --autoware-ws <autoware_ws>
```
2b. Graph, QoS and rates. Autoware must be running, started by its operator; vehicle stationary;
safety driver present:
```bash
python3 $T/ey_vehicle_inspect.py --autoware-ws <autoware_ws> --window-s 30
```
2c. With the real SRM/BSM sources transmitting (emergency-vehicle OBU on):
```bash
python3 $T/ey_vehicle_inspect.py --autoware-ws <autoware_ws> --window-s 120
```
Each run prints its report path (`~/ey_vehicle_inspection_<UTC>/report.md`). Stop after each
sub-step and review "Missing evidence" and "Needs attention". Copy the report directories to
the development machine; the SRM/BSM samples are parsed there, offline.

## Step 3: shadow start (passive; needs explicit approval after step 2)

Entry conditions:
- Step 2 is reviewed.
- The report shows no `/v2x/emergency_yield/status` or heartbeat publisher and no `/clock`.
- `vehicle_model` is known.
- Safety driver present, vehicle under its normal control.

Also check the item below on the vehicle first.
- **`/diagnostics`:** in shadow the watchdog supervisor still publishes `/diagnostics`, at ERROR
  level when it raises an alarm. Confirm from step 2's diagnostics, and from the vehicle's
  diagnostic-graph configuration, that an unknown ERROR status does not trigger an MRM. In the
  simulator it did not.

```bash
source /opt/ros/humble/setup.bash
source <autoware_ws>/install/setup.bash
source ~/emergency_yield_ws/install/setup.bash
ros2 launch cuip_v2x_emergency_yield vehicle.launch.py vehicle_model:=<vehicle_model>
```
The log must show `SHADOW: passive, nothing is sent to the vehicle` and
`EXECUTION MODE SHADOW ... commandable interfaces: none`. Then, from a second shell with the same
three `source` lines:
```bash
ros2 node info /emergency_yield              # no set_stop / routing / engage / preferred-lane client;
ros2 node info /emergency_yield_supervisor   # no max_velocity_candidates, clear_velocity_limit,
                                             # lateral_offset or /planning/planning_factors/* publisher
timeout 5 ros2 topic echo --once --full-length /v2x/emergency_yield/status | grep -oE \
  '"(execution_mode|deployment_profile|executed_action)": "?[a-z_]*"?|"violation_count": [0-9]+'
# expected: execution_mode shadow, deployment_profile shadow, executed_action none, violation_count 0
```
Stop: Ctrl-C in the launch terminal (SIGINT). Before each stage B scenario, restart the launch
(shadow cannot finish an encounter; DEPLOYMENT.md, "Known behavioral limitations").

What shadow publishes, all on its own topics:
- `/v2x/emergency_yield/status`, `heartbeat` and `shoulder_candidates`;
- `/v2x/emergency_yield/shadow/planning_factors` and `/v2x/emergency_yield/shadow/virtual_wall`;
- `/v2x/emergency_yield/supervisor/status`;
- `/diagnostics`.

It creates no control client or publisher (`action_authority.py`).

Active modes (`mode:=in_lane_stop authorize_active:=in_lane_stop`) are **not** part of this
procedure. They need stage B passed and a separate written authorization (VEHICLE_TEST_PLAN.md).
