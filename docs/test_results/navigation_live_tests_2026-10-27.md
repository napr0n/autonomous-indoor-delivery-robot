# Autonomous navigation live validation — October 27, 2026

## Objective and record provenance

Demonstrate autonomous navigation to selected destinations in the simulated office
using a saved occupancy map, AMCL localization and Nav2 planning/control, without
keyboard driving during goal execution. I ran two single-goal trials, NAV-001 and
NAV-002, at the Ubuntu desktop on October 27, 2026.

Full terminal logs, configuration snapshots and final-pose message timestamps were not kept.
Values below are my rounded pose estimates read at the end of each goal.

## Equipment, software and environment

| Item | Configuration |
| --- | --- |
| Robot | Yahboom MicroROS Pi5 4WD digital twin; simulation only |
| Platform | Ubuntu 22.04 in VirtualBox; host CPU/memory allocation not recorded |
| Middleware/simulator | ROS 2 Humble, Gazebo Classic 11, RViz2 |
| Mapping | SLAM Toolbox, previously used for manual map generation/export |
| Navigation/localization | Nav2 and AMCL; installed integration package baseline 1.1.20 |
| World | Simplified 6 × 5 m office with hallway, rooms, doorways and furniture |
| Map | 0.05 m/cell, 120 × 86 cells, 6.0 × 4.3 m extent; origin (-3.0,-2.5,0) |
| Navigation map metadata | `maps/office_navigation.yaml`, referencing unchanged `office_first_map.pgm` |
| Configured acceptance tolerances | XY 0.12 m; yaw 0.20 rad (approximately 11.46°) |

The navigation metadata retains gray unobserved pixels as unknown and disallows
planning through unknown cells. The original exported map pair is preserved.
The map's extent is smaller than the physical dimensions of the simulated office;
these hallway trials do not validate the entire environment.

## Navigation architecture

Gazebo provides physics, `/odom`, `/scan` and `odom → base_link`. The existing
robot_state_publisher supplies internal transforms including `base_link →
radar_Link`. Map Server supplies `/map`; AMCL uses map, scan and odometry TF to
estimate pose and supplies `map → odom`. SLAM is stopped during saved-map navigation.

Global static/obstacle/inflation costmap and Navfn provide route planning. A
rolling local obstacle/inflation costmap supports the differential-drive DWB
controller. BT Navigator executes the goal with available recovery behaviors.
Controller and recovery commands pass through velocity smoothing to the existing
Twist `/cmd_vel` interface. Separate lifecycle managers activate localization
and navigation. All use simulation time. Configured speeds are 0.06 m/s forward
and 0.35 rad/s angular; no drivetrain or sensor parameters are changed by this
report.

## Procedure and reproducible commands

The operator reports autonomous execution of the two goals and action success.
The commands below are reproducible equivalents for the recorded target poses;
exact historical command transcripts and a recorded start pose for each trial
are unavailable. Do not infer NAV-002's precise start pose from its relationship
to NAV-001. These are two separate goal trials, not a delivery sequence test.

1. Build/source the workspace and stop competing SLAM, map-server, teleop,
   navigation and RViz sessions.
2. Start one office Gazebo instance, Map Server, AMCL and Nav2. For a fresh spawn,
   configured map initial pose (0,0,yaw=0) corresponds to Gazebo's configured
   world spawn. Verify scan/map alignment; this coordinate assumption alone is
   not independent localization validation.
3. Confirm active lifecycle nodes, advancing simulation clock, complete
   `map → odom → base_link → radar_Link`, map/scan availability, costmaps and
   a valid path using tests A–D in the navigation guide.
4. Send one goal at a time without manual velocity commands. Observe progress,
   action status and estimated final map pose; record RViz recoveries.
5. Compare estimated final XY/yaw with the target and configured tolerances.
   Confirm the robot has stopped before changing sessions or shutting down.

Build and start a fresh test in a normal Ubuntu desktop terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/team13_ws
colcon build --symlink-install
source install/setup.bash
ros2 run team13_simulation validate_navigation.py
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true
```

In a second terminal, source ROS and workspace. After the earlier gates pass:

```bash
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
# NAV-001 target: map (0.750, 0.000), yaw 0
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 0.750, y: 0.000}, orientation: {w: 1.0}}}}" --feedback
# Wait for completion and record the final pose before the next goal.
# NAV-002 target: map (1.250, 0.000), yaw 0
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 1.250, y: 0.000}, orientation: {w: 1.0}}}}" --feedback
```

RViz's Nav2 Goal tool is an alternative. `start_gazebo:=false` (default) attaches
to an existing office simulation; do not start a duplicate Gazebo. A moved robot
requires its actual initial pose, not automatic reinitialization to zero. Full
startup and goal commands are in
[SETUP_AND_DEMOS.md](../portfolio/SETUP_AND_DEMOS.md#7-saved-map-navigation).

## Acceptance criteria and calculations

A documented goal succeeds when its action reports SUCCEEDED and the estimated
final pose is within the configured XY and yaw tolerances. The operator also
reports autonomous robot movement. Recovery count is an observation, not a
requirement for action success. Independent physical accuracy is a separate test.

For target (x_g,y_g) and estimated final pose (x_e,y_e):

```text
e_xy = sqrt((x_e - x_g)^2 + (y_e - y_g)^2)
e_yaw = abs(atan2(sin(yaw_e - yaw_g), cos(yaw_e - yaw_g)))
```

| Quantity | NAV-001 | NAV-002 |
| --- | --- | --- |
| Target XY (m), map frame | (0.750, 0.000) | (1.250, 0.000) |
| Target yaw | 0° | 0° |
| Final estimated XY (m), map frame | (0.681, -0.022) | (1.206, -0.060) |
| Signed XY difference (m) | (-0.069, -0.022) | (-0.044, -0.060) |
| Estimated planar position error | 0.07242 m ≈ **0.072 m** | 0.07440 m ≈ **0.074 m** |
| Final estimated yaw | Approximately -9.33° | Approximately +10.98° |
| Absolute yaw error | 0.16284 rad | 0.19164 rad |
| XY ≤ 0.12 m | Yes | Yes |
| Yaw ≤ 0.20 rad | Yes | Yes |
| Reported action result | SUCCEEDED | SUCCEEDED |
| Reported RViz recovery count | 0 | 0 |

Explicit arithmetic:

```text
NAV-001: sqrt((-0.069)^2 + (-0.022)^2)
       = sqrt(0.005245) = 0.072422... m
NAV-002: sqrt((-0.044)^2 + (-0.060)^2)
       = sqrt(0.005536) = 0.074404... m
```

Both yaw errors are within 0.20 rad. NAV-002's yaw error is approximately
0.00836 rad (0.48°) below that limit. Extra calculation digits are for checking
arithmetic; they do not imply greater sensor precision than the supplied inputs.
These are **estimated map-frame errors**, not independent Gazebo ground-truth
errors, robot repeatability measurements or map-accuracy estimates.

## Observed results and visual evidence

The operator reported `Goal finished with status: SUCCEEDED` for both trials,
with the final estimated poses above and zero recovery behaviors in RViz.
Two autonomous goal completions are therefore recorded. They do not establish
a general success rate for arbitrary destinations, starts or environments.
No quantitative path-length, travel-time or obstacle-clearance result is claimed.

![RViz navigation active, October 27](../media/nav2_goal_active_2026-10-27.png)

Figure 1. Original filename time 13:30:14: RViz feedback active, navigation and
localization active, 0.24 m distance remaining and zero recoveries. The operator
identifies this sequence as NAV-002; coordinates and a test ID are not visible.
The displayed 6 s is UI feedback, not a validated elapsed-trip measurement.

![RViz navigation reached, October 27](../media/nav2_goal_reached_2026-10-27.png)

Figure 2. Original filename time 13:30:35: RViz feedback reached, distance
remaining 0.00 m, zero recoveries. Supports completion of the displayed goal but
does not independently establish its target or final coordinates. Its zeroed
time fields must not be interpreted as zero navigation duration.

A [navigation/localization overview](../media/nav2_localization_costmaps_2026-10-27.png)
shows active components and map/scan/costmap overlays. Earlier
[office](../media/gazebo_office_overview_2026-10-13.png),
[LiDAR](../media/rviz_lidar_wall_obstacle_2026-10-13.png) and
[mapping](../media/slam_mapping_later_2026-10-13.png) images provide development
context, not evidence of either navigation goal. All image originals, captions,
privacy findings and integrity hashes are indexed in [the media record](../media/README.md).
No screenshot independently identifies NAV-001 or shows either final numeric pose.

## Limitations and future validation

- Results are rounded map-frame estimates. Full action logs,
  pose messages/covariances, exact sample times and independent ground truth
  were not available for this report.
- Images support UI progression/completion; a pair of still images does not
  independently prove continuous robot motion or identify numeric targets.
- Two hallway goals do not establish repeatability, robustness, collision-free
  operation throughout the office, doorway access or dynamic-obstacle response.
- The earlier odometry timing/displacement question remains open; simulated
  versus wall-clock timing must be accounted for during accuracy evaluation.
- Map coverage is partial; the synthetic office is not a surveyed real building.

Remaining work at the time (items 1–5 were completed in November; see
[RESULTS.md](../portfolio/RESULTS.md)):

1. Compare estimated navigation poses with synchronized Gazebo ground truth,
   documenting map/world frame registration and sampling uncertainty.
2. Repeat additional destinations and starts across simulation restarts, keeping
   all successes/failures and measuring repeatability.
3. Validate doorway traversal and routes around fixed obstacles.
4. Implement and validate autonomous exploration.
5. Evaluate response to newly introduced obstacles with controlled tests.
6. Compare simulation-generated maps with measured real environments.
7. Investigate map transfer and localization on the physical Yahboom robot.

For future records retain run ID, operator, timestamp/clock, commit and dirty-tree
state, parameters, initial pose, action/pose logs, ground truth and labeled video.
