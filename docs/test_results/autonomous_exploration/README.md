# Autonomous office exploration — implementation and test procedure

Prepared November 3, 2026, when the exploration code was built and unit-tested but not yet run
live. The live runs that followed are recorded in the subfolders here and in
[development_20261115](../development_20261115/README.md). Nav2 supplies planning, control and
recovery; SLAM Toolbox supplies mapping. Before this, I had completed three saved-map
navigation trials, including NAV-003 with a 90° target heading.

## What was reused and what is separate

`exploration_mapping.launch.py` starts the existing office Gazebo/robot launch,
existing `mapping.launch.py` and five Nav2 servers with their lifecycle manager.
It starts **no AMCL, no saved-map server and no map loader**. No previous map or
serialized pose graph is provided to SLAM. Existing `navigation.launch.py` remains
the saved-map mode. Stop one mode before starting the other.

| Source | Reused interface/configuration |
| --- | --- |
| `gazebo_robot.launch.py` | Yahboom vendor URDF adapted in memory; spawn world (0,0,0.04725), yaw 0; four-wheel differential-drive plugin; no vendor file edits |
| Drive | `/odom`, `odom→base_link`; Twist `/cmd_vel`; WORLD-source simulated odometry, not a physical odometry model |
| LiDAR | `/scan`, `radar_Link`, 360 samples, 10 Hz, 0.10–12 m simulated range; fixed robot TF via robot_state_publisher |
| `slam_toolbox.yaml` | mapping mode, `/scan`, `/map`, `map→odom`; 0.05 m map, 2 s map update, 0.05 s TF publication; motion thresholds 0.10 m/0.15 rad |
| `nav2_office.yaml` | Same Yahboom radius .13 m + .01 padding, .22 m inflation, .06 m/s and .35 rad/s speed limits, DWB controller, Navfn `GridBased`, behavior tree/recoveries, velocity smoother |
| New overlay | Humble StaticLayer handles changing full maps; `subscribe_to_updates=true` additionally enables optional incremental updates |
| Lifecycle | Navigation manager activates controller_server, planner_server, behavior_server, bt_navigator, velocity_smoother; existing Humble SLAM executable self-configures mapping, no extra SLAM lifecycle manager |
| Frames/time | SLAM `map→odom`; drive `odom→base_link`; RSP `base_link→radar_Link`; all mapping/navigation/recorder nodes use simulation time |

Global costmap tracks unknown and Navfn `allow_unknown=false`; no unknown-as-free
change. SLAM publishes full OccupancyGrid replacements as it expands, which the
StaticLayer consumes, including changed dimensions/origin. Incremental map
updates are optional; absence of `/map_updates` is not itself a failure. The
2 × 2 m odom-frame rolling local costmap still uses scan obstacles/inflation.
The overlay adds no drivetrain, physics, LiDAR, controller or footprint tuning.
Humble does not declare the older ROS 1 `first_map_only` parameter; it is not used.
Its [StaticLayer implementation](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/plugins/static_layer.cpp)
processes replacement maps and resizes when dimensions/origin change.
The office has outer walls, room partitions/doorways and furniture; a hallway
map or termination of exploration does not validate room access or full coverage.

## Established package evaluation and fallback choice

I inspected the current upstream [m-explore-ros2 README](https://github.com/robo-friends/m-explore-ros2),
[package manifest](https://github.com/robo-friends/m-explore-ros2/blob/main/explore/package.xml),
[parameters](https://github.com/robo-friends/m-explore-ros2/blob/main/explore/config/params.yaml),
[goal selection](https://github.com/robo-friends/m-explore-ros2/blob/main/explore/src/explore.cpp)
and [frontier search](https://github.com/robo-friends/m-explore-ros2/blob/main/explore/src/frontier_search.cpp).
It targets Humble and newer, uses NavigateToPose, map/map_updates and TF, and
supports an `explore/resume` Bool topic. Dependencies include rclcpp, Nav2
costmap/messages, explore_lite_msgs, map_msgs and visualization_msgs. Defaults
include progress timeout 30 s, frontier size .75 m, and return-to-initial enabled.
Its BSD license and source copyright notices must be retained if installed.

This environment has no explore_lite installation; cloning the source to a
separate workspace package failed with `Could not resolve host: github.com`.
No third-party package was installed or copied into the custom package. Source
inspection also found that it sends frontier centroids rather than enforcing a
known-free cleared goal. That would need a separate safety integration for this
experiment's requirements. Its build compatibility was **not** tested; no claim
of general incompatibility is made. The Python fallback avoids blocking today's
preparation on network installation and implements the required stricter goal
screening. No upstream exploration code was copied. Multi-robot merging is unused.

## Fallback operation and limits

`frontier_explorer.py` consumes transient-local `/map`, live map/base_link TF and
the installed Humble ComputePathToPose/NavigateToPose actions. It:

1. Labels free cells (0–25) touching unknown cells as frontiers; groups adjacent
   boundary cells (minimum boundary-cell count × resolution of .20 m).
2. Treats unknown, occupied, intermediate and image exterior as blocked for robot
   clearance. Erodes free space using .19 m (.14 padded radius + .05 extra margin),
   with conservative cell-square/connector allowances.
3. Flood-fills four-connected cleared cells from the robot, excluding diagonal
   corner cutting/disconnected rooms. Selects a reachable free viewpoint within
   .70 m of a boundary, at least .30 m grid travel from the robot. Yaw faces the
   nearest frontier cell. Scores balance boundary approach and grid travel; up to eight separated
   viewpoints per boundary preserve alternatives after a failed target.
4. Calls `/compute_path_to_pose` with `GridBased`, `use_start=false`. Requires
   status 4, ≥2 map-frame poses and endpoint within .10 m; records path points,
   length and reported planning time. Rechecks current map target clearance and
   TF before sending `/navigate_to_pose`.
5. Owns only one pending/active action at a time; waits for terminal navigation
   result. Failures are excluded within .35 m for the rest of the run; successful
   viewpoints cool down 120 simulation seconds. Plans and navigation outcomes
   have separate counters. Logs maximum observed recovery count per goal.
6. Stops on operator service, 900 simulation seconds, 20 sent navigation goals,
   60 selected candidates, action timeout (20 s planning, 180 s navigation), clock
   reset, invalid map or 12 simulation seconds without a suitable candidate.

These limits are configurable CLI arguments. Clearance cannot be lowered below
.19 m through this CLI. Map origin yaw must be zero; rotated maps stop explicitly.
A map above 250,000 cells stops rather than causing unbounded grid processing.
There is no direct `/cmd_vel` publisher and no automatic spin or initial manual
movement. Stationary LiDAR must provide the first usable SLAM map.

This deliberately conservative implementation may stop short of a narrow doorway,
miss small frontiers, or exhaust excluded goals without covering a room. No
suitable targets is a policy result, **not proof of complete exploration**. It
uses latest-map occupancy screening plus live Nav2 planning; changing scan
obstacles are handled by Nav2 costmaps/controller. It does not guarantee collision
avoidance or exploration completeness. Keep RViz/Gazebo under observation.
Do not simultaneously run another explorer, RViz goal, teleop or action client.
The live gate flag records operator confirmation; it does not measure success.

## Build and offline verification

Dependencies were already importable here: rclpy, TF2, Nav2 messages, std_srvs,
NumPy, SciPy, Pillow and PyYAML. New runtime dependencies are declared in
`package.xml`. No apt or pip installation was performed. On the Ubuntu host,
resolve missing declared dependencies if necessary:

```bash
source /opt/ros/humble/setup.bash
cd ~/team13_ws
rosdep install --from-paths src/team13_simulation --ignore-src -r -y
colcon build --symlink-install --packages-select team13_simulation
source install/setup.bash
cd src/team13_simulation
python3 -m unittest discover -s tests -p test_exploration.py -v
python3 scripts/validate_navigation.py --share .
```

## Gate 1 — navigation while SLAM is updating (required before explorer)

Close earlier saved-map navigation, SLAM, simulator and teleop sessions. Start
one fresh office; no exploration process yet:

```bash
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
ros2 launch team13_simulation exploration_mapping.launch.py gui:=true
```

In another sourced terminal, save checks to a **new** evidence directory:

```bash
cd ~/team13_ws/src/team13_simulation
GATE=docs/test_results/autonomous_exploration/gate_01
mkdir "$GATE"
ros2 node list | tee "$GATE/nodes.txt"
ros2 action list -t | tee "$GATE/actions.txt"
ros2 topic info /map --verbose | tee "$GATE/map_publishers.txt"
ros2 topic echo /map --once --field info | tee "$GATE/map_initial_info.txt"
ros2 topic echo /clock --once
for n in planner_server controller_server behavior_server bt_navigator velocity_smoother; do
  ros2 lifecycle get /$n
  ros2 param get /$n use_sim_time
  ros2 param dump /$n > "$GATE/${n}.yaml"
done
ros2 param get /slam_toolbox use_sim_time
ros2 param dump /global_costmap/global_costmap > "$GATE/global_costmap.yaml"
ros2 param dump /local_costmap/local_costmap > "$GATE/local_costmap.yaml"
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
# Ctrl-C after confirming advancing transforms and a sensible pose.
```

Require `/map` publisher SLAM Toolbox only, no `/amcl` or `/map_server`, active
Nav2 lifecycle states, scan/robot TF, map/scan alignment and live costmaps in
RViz (map fixed frame). Confirm initial map arrives without any movement command.
Check known-free clearance to a visible short destination. `(0.5,0)` is a
**candidate only**, not a validated goal in the freshly built map. If it is not
known-free/cleared, choose another observed free pose and record that choice.

```bash
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{goal: {header: {frame_id: map}, pose: {position: {x: 0.5, y: 0.0}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}" | tee "$GATE/plan.txt"
# Only after SUCCEEDED and a collision-cleared path:
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 0.5, y: 0.0}, orientation: {w: 1.0}}}}" --feedback | tee "$GATE/navigation.txt"
ros2 topic echo /map --once --field info | tee "$GATE/map_after_info.txt"
```

Record a bag/video through the trial to show SLAM maps remain active, cell data
changes as geometry is revealed, and navigation completes. Map dimensions alone
may stay constant while contents change. Require actual movement, action success,
map updates/TF continuity, no collision and stopped motion. Save RViz screenshots
before/during/after. A successful saved-map trial is not this gate. If gate fails,
**do not start exploration**; retain logs and fix the specific integration issue.

## Gate 2 — fresh autonomous multi-goal demonstration

After Gate 1 passes, stop its stack and restart the launch above for a fresh
nominal spawn with no map loaded. No manual teleoperation or user navigation
goals during this trial. In terminal 2, start a bag **before** starting explorer:

```bash
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
ros2 bag record --use-sim-time -o docs/test_results/autonomous_exploration/bag_01 /clock /map /scan /odom /tf /tf_static /plan /cmd_vel /cmd_vel_nav /exploration/goal /exploration/candidates /global_costmap/costmap /local_costmap/costmap
```

In terminal 3:

```bash
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
ros2 run team13_simulation frontier_explorer.py --validated-live-slam --output docs/test_results/autonomous_exploration/run_01 --max-goals 10 --max-sim-seconds 900
```

The output directory must not exist; choose run_02 etc. for repeated attempts.
The robot waits for a map, fresh TF and both action servers before selection.
In RViz add Pose `/exploration/goal` and PoseArray `/exploration/candidates`.
Keep Map, LaserScan, RobotModel, global/local costmaps and `/plan` visible.

Meaningful progress requires at least two `candidate_selected` → `plan_succeeded`
→ terminal `navigation_result` status 4 sequences, observed autonomous movement,
and increased observed map area or demonstrable newly mapped geometry. A sent
goal or startup message alone is not success. Compare first and later map counts,
not merely bounding-box size. Save screenshots with map frame, robot and goal
visible, labeled by run ID and simulation timestamps. Capture one screen/video
showing the next autonomous goal, not just the first endpoint.

Stop **before shutting down the process**:

```bash
ros2 service call /exploration/stop std_srvs/srv/Trigger '{}'
```

This permanently disables selection for that process and requests cancellation
of its owned action. A pending acceptance is canceled when its handle arrives.
Keep the process/stack alive until `navigation_result` status 5 (or an already
finished terminal result), then confirm robot/velocity stopped for ≥2 simulation
seconds. `cancel_response` is not itself proof of stopped motion. Use RViz Nav2
Cancel if communication/cancellation fails. Ctrl-C/process death cannot guarantee
cancellation; do not rely on killing the explorer as a stop command. Cancel then
confirm stopped motion before issuing any new coordinate goal. Paused simulation
time does not advance exploration deadlines; shutdown supervision remains manual.

## Save map and audit unknown space

Leave SLAM running after stopping exploration. In a sourced terminal:

```bash
cd ~/team13_ws/src/team13_simulation
ros2 run team13_simulation save_exploration_map.py --output maps/office_autonomous_20261103_01
```

The directory must be new. The script calls map_saver_cli with simulation time,
10 s save timeout, PGM trinary format, occupied threshold .65 and **free threshold
.196**. It saves `office_explored.pgm`, `office_explored.yaml`, command/log and
`map_audit.json` containing actual dimensions, resolution, origin, free/occupied/
unknown counts, observed cell area and image hash. Save failure leaves its log;
retry with another directory after diagnosing. Do not use a default .25 free
threshold to reload gray 205 unknown pixels: (255−205)/255≈.196078 would be free.
The audit explicitly rejects that interpretation.

```bash
ros2 run team13_simulation save_exploration_map.py --audit maps/office_autonomous_20261103_01/office_explored.yaml
```

Use the actual saved origin/resolution; do not assume they match the original
map. No new map could be generated/saved here because live DDS is unavailable.
Do not present the original map audit as autonomous exploration evidence.

## Reuse in existing coordinate-navigation mode

After saving, stop the explorer, confirm canceled/stopped motion, stop bag cleanly,
and Ctrl-C the entire live-SLAM launch. Verify no SLAM, Nav2 or Gazebo remnants.
Use a fresh simulator for a repeatable map reuse test. A custom map outside the
installed share is passed by **absolute path**; no rebuild is needed after saving:

```bash
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true gui:=true map:=$HOME/team13_ws/src/team13_simulation/maps/office_autonomous_20261103_01/office_explored.yaml set_initial_pose:=false
```

Set RViz **2D Pose Estimate** to the fresh spawn's position/heading in the new
map. Initial map orientation usually follows the initial odometry frame, but
that must be checked from scan/landmark alignment rather than assumed. AMCL now
owns map→odom and the saved-map server owns /map; SLAM must be absent. Verify
lifecycle/TF/costmaps and choose a currently known-free cleared coordinate from
this map. Run ComputePathToPose first, then NavigateToPose for that coordinate
using the gate commands with substituted x/y/yaw. Record action result, final
estimated pose and any recoveries. The old default launch with no `map:=` argument
still uses `office_navigation.yaml`; original navigation remains available.

## Evidence, metrics and failure diagnosis

Each run writes `events.jsonl`, `map_statistics.csv` and a live `summary.json`.
No files from previous runs are overwritten. The summary is the current snapshot
within that new run directory; terminal goal events remain append-only.

| Evidence | Engineering interpretation |
| --- | --- |
| selected_candidates | Automatically chosen viewpoints, including ones later rejected by planning |
| plans_succeeded / plans_failed | Valid preflight paths vs rejected/invalid paths; not robot movement counts |
| navigation_goals_sent | NavigateToPose requests; distinguish rejection and missing terminal results |
| navigation_succeeded/failed/canceled; navigation_rejected | Terminal action outcomes and separate rejected requests, not proof of collision-free operation |
| elapsed_sim_s | Selection-stop (or current) ROS /clock minus first ready/selecting time; includes waiting/recovery; startup excluded; freezes when selection stops |
| elapsed_wall_s | Actual monotonic time from construction to selection stop (or now); includes startup and VM delay |
| free/occupied/unknown/intermediate | Classification of current OccupancyGrid cells; unknown is -1, free 0–25, occupied ≥65; intermediate remains known but blocked for target screening |
| observed_area_m2 | (all cells − unknown cells) × resolution²; includes observed walls, not usable floor area |
| observed area growth | Last observed area − first observed area; loop closure/resampling can cause decreases, so do not force a monotonic plot |
| map dimensions | Grid bounding rectangle; expansion does not mean all enclosed cells were observed |
| recovery count | Maximum observed feedback count for each goal; feedback loss can underestimate |
| preflight path length | Sum of successive XY segment lengths; not executed travel distance |

Evidence files use simulation seconds explicitly, along with map message stamps.
Save `ros2 bag info`, software revision, `git status --short`, source/config hashes,
host/VM resources, actual commands, operator observations and labeled video.
Use the accompanying trial template; leave unavailable fields explicitly marked.
No independent Gazebo ground truth is collected by this workflow. Odometry and
SLAM pose estimates must not be labeled independent accuracy measurements.

| Symptom | Focused next check |
| --- | --- |
| WAITING / no map | SLAM scan input, TF chain, /clock, one map publisher, transient-local QoS |
| robot_not_in_cleared_free_cell | Scan-map alignment, map beneath footprint, real obstacle proximity; do not blindly reduce robot radius or clearance |
| no_cleared_frontier_targets | Frontier markers/map unknown boundaries, doorway width, stand-off range, map size; may be conservative stop, not complete office |
| plan failures | Global costmap matches current SLAM origin/bounds; active planner; unknown-space policy; live obstacle clearance |
| navigation abort/timeout | Nav2 terminal log, progress checker, map jumps, local scan/costmap, recovery feedback; preserve failure before focused correction |
| no map growth after movement | New geometry visibility, SLAM movement thresholds, scan/TF stamps and map-update messages; lack of dimension growth alone is inconclusive |
| save failure | SLAM still publishing /map, clock advancing, new output path, save.log; check QoS |

## Sim-to-real interfaces and checklist

| Interface | Simulation source / potential hardware reuse |
| --- | --- |
| `/scan` LaserScan | Gazebo ray sensor / physical LiDAR driver with measured extrinsics, ranges, timestamps |
| `/odom` Odometry + odom→base_link | Gazebo drive / calibrated physical wheel/fused odometry; slip, covariance and drift differ |
| `/tf_static` and robot TF | robot_state_publisher from adapted URDF / measured physical sensor/body transforms and actual frame names |
| `/cmd_vel` Twist | Nav2 smoother to Gazebo drive / physical motor bridge with verified units, limits, watchdog and emergency stop |
| `/map` OccupancyGrid + map→odom | SLAM Toolbox / same mapping concept using hardware data after validation |
| ComputePathToPose, NavigateToPose | Nav2 / reusable if hardware frames, footprint, odometry and safety interfaces are correctly integrated |
| `/clock` | Gazebo only here; hardware usually use_sim_time=false with synchronized real clocks |

Before hardware: validate names/TF and timestamps; measure footprint including
protrusions and sensor mount; calibrate wheel scale/track and turning; set tested
speed/acceleration/braking limits and stop/watchdog behavior; validate LiDAR and
odometry covariance; test mapping without competing map→odom authorities; test
short supervised Nav2 goals before frontier mode; retune clearance/progress
limits using physical measurements. No hardware deployment was attempted.
