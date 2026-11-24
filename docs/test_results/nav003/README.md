# NAV-003 extended navigation experiment — prepared November 3, 2026

Procedure and recorder for a longer autonomous trip with a final heading change. The recorded
run is in `runs/`. ROS/Nav2/Gazebo remain third-party software.
Historical NAV-001 and NAV-002 records are unchanged. NAV-002's historical target
was 1.25 m, while NAV-001's was 0.75 m; neither supplied repeated-trial statistics.

## Offline map screening and selected target

The navigation launch defaults to `maps/office_navigation.yaml`, referencing the
unchanged `office_first_map.pgm`. Resolution is 0.05 m/cell, dimensions 120 × 86,
origin (-3,-2.5,0); bounds are x [-3,3), y [-2.5,1.8). These are map bounds,
not evidence of complete mapped coverage of the 6 × 5 m office.

PGM SHA256: `91544defafbf8a5a5ca87e507c2caa1bb4b5f42c63370a83b8959ee4b45f8354`.
There are 3,572 free (34.61%), 230 occupied (2.23%), and 6,518 unknown
(63.16%) cells. With negate=0, occupancy=(255-pixel)/255; thresholds are
occupied >0.65, free <0.196, otherwise unknown. Gray 205 remains unknown.
The original export YAML uses free_thresh=0.25, which would classify gray 205
as free; do not use that metadata for this experiment.

Both costmaps configure a circular radius 0.13 m plus 0.01 m padding, giving
0.14 m padded radius. Inflation radius is 0.22 m, scaling factor 8.0. Inflation
adds graded cost; 0.22 m is not an extra physical robot radius. Global map tracks
unknown space; Navfn `GridBased` uses Dijkstra (`use_astar=false`), disallows unknown,
and allows 0.10 m goal tolerance. Local costmap is a 2 × 2 m rolling window in
odom; global costmap is in map. Both include scan obstacles and inflation; only
global includes the active static layer. Goal checker: XY 0.12 m, yaw 0.20 rad.
Maximum forward/angular speeds: 0.06 m/s and 0.35 rad/s (configured, not measured).

`map_audit.py` treats occupied, unknown and image exterior as blocked. It measures
point-to-cell-square distance, not distance to pixel centers. A conservative
four-connected cell screening includes footprint and raster/segment margin.
Coordinates below are in map, distances from nominal (0,0). Clearance is to the
nearest blocked square/boundary; body margin subtracts the 0.14 m padded radius.
These are **offline geometric calculations**, not measured collision clearances.

| Goal XY (m) | Straight displacement (m) | Point clearance (m) | Body margin (m) | Purpose |
| --- | --- | --- | --- | --- |
| (1.50,0.00) | 1.50 | 0.55 | 0.41 | Conservative fallback, central hallway |
| **(1.75,0.00)** | **1.75** | **0.55** | **0.41** | **Recommended extended target** |
| (2.00,0.00) | 2.00 | 0.4031 | 0.2631 | Longer, but less endpoint clearance |
| (1.50,0.25) | 1.5207 | 0.35 | 0.21 | Optional lateral displacement, tighter margin |

All are free and connected to nominal start in the conservative offline grid.
The nominal start itself has 0.55 m point clearance. Recommend (1.75,0), final
yaw **+pi/2 rad (+90°, quaternion z=0.70710678,w=0.70710678)**. This retains the
central hallway clearance while extending both earlier targets. A circular
footprint has the same offline clearance during rotation. This tests a final
heading change, not a demonstrated corner or doorway traversal. The offset
candidate changes translational direction, but does not require a 90° route turn.

Unknown room coverage, scan-marked obstacles, costmap inflation, localization
misalignment, actual robot envelope and controller rotation behavior still
require live checks. Offline connectivity is not a Nav2 route or proof of safety.
Do not select a room goal from the office rendering alone.

## Ubuntu execution and live gates

Use a normal Ubuntu desktop terminal. Stop old navigation, mapping/SLAM and
teleop sessions; use one simulator and no competing goal or velocity sources.
For repeatability restart the full simulation/stack fresh for each navigation
attempt. Do not merely reset a moved robot's AMCL pose to zero. Preserve failed
attempts and report reasons for any exclusion.

```bash
source /opt/ros/humble/setup.bash
cd ~/team13_ws
colcon build --symlink-install --packages-select team13_simulation
source install/setup.bash
cd ~/team13_ws/src/team13_simulation
python3 scripts/validate_navigation.py --share .
python3 docs/test_results/nav003/map_audit.py
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true gui:=true
```

In another sourced terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
RUN=docs/test_results/nav003/runs/NAV-003-R01
mkdir -p "$RUN"
git rev-parse HEAD > "$RUN/commit.txt"
git status --short > "$RUN/worktree.txt"
git diff > "$RUN/tracked_diff.patch"
sha256sum maps/office* config/nav2_office.yaml launch/navigation.launch.py launch/gazebo_robot.launch.py worlds/office.world > "$RUN/input_hashes.txt"
cp config/nav2_office.yaml maps/office_navigation.yaml "$RUN/"
ros2 action list -t | tee "$RUN/actions.txt"
ros2 interface show nav2_msgs/action/ComputePathToPose > "$RUN/ComputePathToPose.txt"
ros2 interface show nav2_msgs/action/NavigateToPose > "$RUN/NavigateToPose.txt"
ros2 topic list -t > "$RUN/topics.txt"
ros2 service list -t > "$RUN/services.txt"
for node in map_server amcl planner_server controller_server behavior_server bt_navigator velocity_smoother; do
  ros2 lifecycle get /$node
  ros2 param get /$node use_sim_time
  ros2 param dump /$node > "$RUN/${node}_runtime.yaml"
done
ros2 param dump /global_costmap/global_costmap > "$RUN/global_costmap_runtime.yaml"
ros2 param dump /local_costmap/local_costmap > "$RUN/local_costmap_runtime.yaml"
ros2 topic echo /clock --once
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
# Stop tf2_echo with Ctrl-C after checking stable pose and advancing stamps.
```

Require all lifecycle nodes active, advancing `/clock`, map and scan reception,
complete map→odom→base_link→radar_Link TF, and RViz scan/map alignment. Inspect
both live costmaps and published footprint for the full route and goal rotation.
Verify the measured start is near (0,0,0); use the same documented start window
for all repeats (suggest XY ≤0.10 m, yaw ≤0.10 rad), and record exceptions.
No parameter changes are authorized by this procedure. If a gate fails, stop,
retain evidence and diagnose before navigation.

The installed Humble interface was read locally. ComputePathToPose goal contains
`goal`, `start`, `planner_id`, `use_start`; result contains `path` and
`planning_time`; feedback is empty. It has no newer-version `error_code` field.
Installed `libplanner_server_core.so` contains `compute_path_to_pose`, matching
the existing project instructions. **The actual running action name must still
be verified** with `ros2 action list -t`: expected
`/compute_path_to_pose [nav2_msgs/action/ComputePathToPose]`. Verify
`/navigate_to_pose [nav2_msgs/action/NavigateToPose]` too. Recorder supports
`--planner-action` and `--nav-action` if the graph is namespaced.

### Planning only: no navigation goal sent

```bash
python3 docs/test_results/nav003/record_trial.py --trial NAV-003-P01 --out "$RUN/plan_175" --x 1.75 --y 0 --yaw 1.5707963267948966
python3 docs/test_results/nav003/record_trial.py --trial NAV-003-P02 --out "$RUN/plan_150" --x 1.5 --y 0 --yaw 1.5707963267948966
python3 docs/test_results/nav003/record_trial.py --trial NAV-003-P03 --out "$RUN/plan_200" --x 2 --y 0 --yaw 1.5707963267948966
python3 docs/test_results/nav003/record_trial.py --trial NAV-003-P04 --out "$RUN/plan_offset" --x 1.5 --y .25 --yaw 1.5707963267948966
```

The recorder uses `use_start=false`, so planning starts at the current localized
robot pose, not an injected nominal pose. It saves raw path/quaternions in
`events.jsonl`, XY/yaw geometry in `path.csv`, and metrics in `summary.csv`.
Require action SUCCEEDED (status 4), nonempty map-frame path (recorder requires
≥2 points), appropriate start, endpoint discrepancy ≤0.10 m, and a path contained
in known-free collision-cleared live costmaps. Review RViz's plan and saved points;
`/plan` may depend on subscribers/publishing, so the action result is the metric
source. Planning does not drive the robot, but an already-active navigation goal
could; ensure no other goal is active. A successful global plan does not validate
local tracking or final rotation. `planning_time` is the server-reported duration;
it is not the trip duration or the recorder's wall watchdog.

### Execute and record NAV-003 only after those gates

Before sending the goal, start this in a third sourced terminal and keep it running:

```bash
cd ~/team13_ws/src/team13_simulation
ros2 bag record --use-sim-time -o docs/test_results/nav003/runs/NAV-003-R01/bag /clock /tf /tf_static /amcl_pose /odom /scan /map /plan /cmd_vel /cmd_vel_nav /global_costmap/costmap /local_costmap/costmap
```

Bag data supplement the script and provide localization covariance, motion and
stop evidence. Check startup/topic warnings and verify bag metadata afterward;
volatile map/TF-static QoS compatibility must be confirmed rather than assumed.
The bag need not include action hidden topics because the script writes feedback
and result directly. Add any verified ground-truth topic explicitly before testing.

```bash
# In the second terminal with RUN still defined:
python3 docs/test_results/nav003/record_trial.py --trial NAV-003-R01 --out "$RUN/navigation" --x 1.75 --y 0 --yaw 1.5707963267948966 --execute --notes 'Operator: YOUR_NAME; fresh office spawn; live gates passed'
```

It replans immediately before sending NavigateToPose, checks endpoint error, and
refuses if the estimated robot position changes >0.05 m during planning. Nav2
may replan during travel: saved preflight length is not total executed distance
or necessarily the last internal plan. Inspect motion continuously in RViz/Gazebo.
Record collision/contact observations, oscillation, excessive stops, divergence,
recovery behavior and apparent localization jumps in a per-trial `observations.md`.
Record operator, date, host/VM resources, startup sequence, selected target,
start-window result, video/log filenames and ground-truth availability.

Stop/cancel if behavior is abnormal. Use RViz Nav2 **Cancel**, confirm cancellation
and stopped motion; an active controller can overwrite manual velocity commands.
Ctrl-C or timeout in the script attempts action cancellation, but interruption,
process death or lost communication cannot guarantee a stop. The recorder uses
300 simulation seconds / 900 wall seconds as watchdogs; a paused simulator can
hit the wall watchdog. A cancellation request is not a terminal action result;
verify stopped motion externally and label that record incomplete.

After result, observe stationary pose/velocity for at least 2 simulation seconds,
retain evidence of settling and note drift. The CSV pose is the latest fresh TF
**at result receipt**, not a later settled pose. TF age must be ≤0.5 simulation
seconds (with ≤0.05 s future allowance); sample stamp is saved. Do not silently
replace this value with a later convenient pose. Stop bag with Ctrl-C:

```bash
ros2 bag info "$RUN/bag" > "$RUN/bag_info.txt"
```

Repeat at least three, preferably five attempts with fresh restarts, same target
and conditions; change RUN and trial to R02, R03, etc. Directories must be new;
recorder refuses overwriting. Keep all attempts including rejected goals,
aborts and incomplete logs. If selecting another target, identify a separate
experimental condition rather than pooling it with the recommended goal.

## Ground truth and coordinate registration

`gazebo_msgs/srv/GetEntityState` and `libgazebo_ros_state.so` are installed.
The existing office world, robot plugins and default Gazebo launch load no
`gazebo_ros_state` plugin. Installed launch loads init, factory and force-system
plugins; presence of the state library/service type does **not** establish a
running state service. DDS discovery failed here with socket/getifaddrs permission
errors. Live ground-truth availability is therefore unverified and is likely
absent from the existing ROS graph. Do not relabel `/odom` as independent ground
truth, even though this drivetrain config selects WORLD-source odometry.

On Ubuntu check `topics.txt` and `services.txt` for ModelStates, LinkStates or
GetEntityState; names can be namespaced. If `/gazebo/get_entity_state` actually
exists with the correct type, collect a timestamped response at start and end:

```bash
ros2 interface show gazebo_msgs/srv/GetEntityState
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState "{name: 'yahboom', reference_frame: 'world'}" | tee "$RUN/ground_truth_start.txt"
# Repeat immediately after completion, changing output to ground_truth_end.txt.
```

Use the **discovered** service name, require success=true and save its header
stamp. A topic with type gazebo_msgs/msg/ModelStates can be bagged, selecting
name `yahboom`; that message has no header, so document receipt-clock sampling
uncertainty. Gazebo native transport may expose `~/pose/info` independently of
ROS: inspect `gz topic -l` and `gz topic -i -t DISCOVERED_TOPIC` before capture.
Native `gz` access also failed under this environment's interface restriction;
no native stream or synchronized parser was verified/prepared. Do not infer a
measurement from the GUI or an unverified topic. If no usable timestamped state
source exists, mark independent ground truth **unavailable**. Adding the state
plugin would be a runtime configuration change: stop and explain it before
implementing; this preparation makes no such change.

Gazebo world and map are distinct frames. The fresh world spawn is (0,0,yaw=0),
and configured AMCL initialization assumes map (0,0,0); this is an initial
alignment assumption, not a measured registration. For independently established
planar registration (tx,ty,theta):

```text
x_map = tx + cos(theta)*x_world - sin(theta)*y_world
y_map = ty + sin(theta)*x_world + cos(theta)*y_world
yaw_map = wrap(yaw_world + theta)
```

Determine this transform from corresponding fixed landmarks in world geometry
and the saved map (at least two distinct points, preferably ≥3 distributed
landmarks with residuals), with cell-resolution uncertainty. Do not fit it using
the final AMCL robot pose being evaluated. Check that model pose origin equals
base_link or apply the known model-to-base transform. Pair truth and TF by
simulation timestamp; report offsets and interpolation/sampling limits. Without
verified registration, report raw world truth separately and avoid map-frame
truth-error claims. AMCL covariance describes estimator uncertainty, not an
independent accuracy reference.

## Metrics and presentation interpretation

The header-only `results_template.csv` contains no observations. Each attempt
writes a compatible `summary.csv`; use raw events/bag to audit it. Blank fields
mean unavailable, never zero. Status 4=SUCCEEDED, 5=CANCELED, 6=ABORTED; rejection
is recorded separately. Exceptions retain partial summaries and explicit notes.
Humble NavigateToPose's result payload is empty; terminal status comes from the
action result wrapper. Recoveries come from feedback, not the result payload.

| Metric | Formula / interpretation |
| --- | --- |
| Planned length L (m) | Sum sqrt((x[i+1]-x[i])²+(y[i+1]-y[i])²) across preflight path; route distance along its polyline |
| Straight displacement D (m) | sqrt((x_goal-x_initial)²+(y_goal-y_initial)²); direct separation, not traveled distance |
| Route factor | L/D for D>0; extra distance demanded by planned route; actual endpoints may differ within planner tolerance |
| XY error (m) | sqrt((x_final-x_goal)²+(y_final-y_goal)²); radial estimated endpoint discrepancy |
| Yaw error (rad) | abs(atan2(sin(yaw_final-yaw_goal),cos(yaw_final-yaw_goal))); shortest angular difference, avoiding ±pi discontinuity |
| Degrees | yaw radians ×180/pi; 0.20 rad ≈11.46° |
| Simulation elapsed time (s) | /clock at result receipt minus /clock just before send; includes action transport, execution/recovery, excludes preflight planning/startup |
| Wall elapsed time (s) | Monotonic real elapsed time over same interval; VM performance/pauses affect it; not simulated travel time |
| Planning time (s) | ComputePathToPose result planning_time; server-reported computational duration, clock basis not independently characterized here |
| Recovery count | Maximum number_of_recoveries observed in feedback; a lower-bound observation if feedback is lost; blank when none received |
| Mean / sample SD | mean=sum(value)/n; s=sqrt(sum((value-mean)²)/(n-1)), n≥2; quantify typical result and trial spread |
| Endpoint repeatability (m) | sqrt(sum((xf-mean_x)²+(yf-mean_y)²)/(n-1)), n≥2; spread of estimated endpoints, not truth accuracy |
| Success fraction | Successful attempts / all attempted navigation trials, with explicit denominator, incomplete counts and chosen acceptance rule |

For a completed accepted trial require action SUCCEEDED, e_xy≤0.12 m,
e_yaw≤0.20 rad, stopped motion and no observed collision. These are configured
experimental criteria, not a safety certification. Report action success and
pose/observation criteria separately; do not discard an aborted attempt with
small error. Do not use L/time as measured robot speed: L is planned, not traveled.
Straight travel at configured maximum alone takes 1.75/0.06≈29.2 simulation
seconds; rotation at maximum takes (pi/2)/0.35≈4.49 s. These are ideal component
estimates, **not measured trip times**, and acceleration/recovery can add time.

To graph real repeats (matplotlib required), list only actual recorded files:

```bash
python3 docs/test_results/nav003/plot_trials.py docs/test_results/nav003/runs/NAV-003-R*/navigation/summary.csv --out docs/test_results/nav003/nav003_measured_errors.png
```

Plot does not manufacture missing values; it retains failed navigation records
on the trial axis, marks numeric failed-result poses red, and omits unavailable
points. Report sample count, failed/incomplete trials and covariance/registration
limitations alongside the graph. Compare NAV-001/002's historical estimated
errors (~0.0724, ~0.0744 m) only as different prior conditions, not as repeats of
NAV-003 or independent ground-truth accuracy.
