# Unexpected-obstacle avoidance and named destinations — simulation results, 2026-11-23

**What this is:** headless Gazebo Classic simulation, run by the AI assistant under my direction
on the development VM (Ubuntu 22.04, ROS 2 Humble, Nav2 1.1.20).
**This is not a hardware test.** Positions, clearances and contact come from simulator ground
truth (WORLD odometry with the robot spawned at the world origin).

## Setup (identical for every trial)

- Map: validated 2026-11-23 saved map, used unchanged (`office_explored_20261123.pgm`,
  SHA-256 `fc47beba…f799bf`). The map file hash before and after, and the hash of the `/map`
  message, were recorded in every trial and were unchanged in all of them.
- Stack: `navigation.launch.py start_gazebo:=true` with validated defaults (RotationShim + DWB,
  `dwb_forward_prune_distance 0.5`, `bt_server_timeout_ms 100`, default 1 Hz replanning tree),
  except where "hardware BT" is stated (`nav_to_pose_bt_xml:=` the hardware tree without
  Spin/BackUp).
- Procedure (`scripts/obstacle_trial.py`): fresh simulation at Home → localization gate →
  pre-leg Home → **Hallway** → scenario setup → test leg **Hallway → North Room**. Both legs are sent
  as named destinations through the mission-control adapter (`MissionAdapter`). The adapter's
  mission timeout is 420 s.
- Obstacle: static Gazebo box 0.30 × 0.30 × 0.50 m centred at (−0.35, 0.30). It lies on the
  baseline route (the A1 plan passes (−0.35, 0.18)). A detour south of the box remains
  open; the gap to the north partition (0.15 m) is too narrow for the robot.
- Blocked route: 1.00 × 0.10 m panel filling the north doorway (the only way into North Room).
- Costmaps (inspected in `config/nav2_office.yaml`): global = static + obstacle (LiDAR
  marking and clearing, ray tracing to 4 m, marking to 3 m) + inflation 0.22 m; local =
  obstacle + inflation in a 2 × 2 m rolling window; robot radius 0.13 m.

Commands: `run_series_1.sh`, `run_series_2.sh` (copied here). Raw data (plans, 10 Hz trajectory,
AMCL, costmap counts and snapshots, LiDAR hits, logs): `~/team13_ws/sim2real_20261123/` (outside
Git). Curated per-trial summaries, markers, mission events and localization reports: `trials/`.
Table: [`trials.csv`](trials.csv). Figures: [`docs/figures/sim2real/`](../../figures/sim2real/).

## Results

| Trial | Test | Behavior tree | Outcome | Time (s) | Nav2 recovery count | Final error vs goal (m) | Min. clearance to obstacle (m) | Contact |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A1 | A baseline | default | SUCCEEDED | 67.5 | 0 | 0.077 | — | no |
| A2 | A baseline | default | SUCCEEDED | 63.5 | 0 | 0.103 | — | no |
| B1 | B static obstacle | default | SUCCEEDED | 72.9 | 0 | 0.099 | 0.212 | no |
| B2 | B static obstacle | default | SUCCEEDED | 81.7 | 0 | 0.088 | 0.204 | no |
| B4 | B static obstacle | default | SUCCEEDED | 78.7 | 0 | 0.086 | 0.185 | no |
| B3 | B static obstacle | hardware | SUCCEEDED | 79.5 | 2 † | 0.083 | 0.202 | no |
| C1 | C obstacle during navigation | default | SUCCEEDED | 78.2 | 0 | 0.083 | 0.238 | no |
| C2 | C | default | **runner error**, no navigation result ‡ | — | — | — | — | — |
| C2b | C (rerun of C2) | default | SUCCEEDED | 77.5 | 1 † | 0.099 | 0.189 | no |
| C3 | C obstacle during navigation | hardware | SUCCEEDED | 81.4 | 0 | 0.098 | 0.191 | no |
| D1 | D only doorway blocked | default | **FAILED** (expected) | 38.8 | 15 | — | 1.233 | no |
| D2 | D only doorway blocked | hardware | **FAILED** (expected) | 10.8 | 9 | — | 1.204 | no |
| E1 | E obstacle removed before leg | default | SUCCEEDED | 67.4 | 0 | 0.080 | — | no |

Times are adapter-measured wall seconds for the test leg. "Final error" is the simulator-truth
distance to the goal point (goal tolerance 0.12 m). Clearance is measured between the simulated
collision outline (0.166 × 0.160 m) and the box. AMCL position after every completed test leg was
0.003–0.044 m from simulator truth. Nav2 bond failures: 0 in all trials.

† **Not caused by the obstacle.** In B3 and C2b the behavior tree timed out waiting for the
controller or planner server to *acknowledge* a goal (`Timed out while waiting for action server
to acknowledge goal request`, with `tick rate exceeded` warnings, which indicate VM load). That
triggered costmap-clearing recoveries only, and both trials succeeded. The 100 ms acknowledgement
timeout reduced these spurious failures on 2026-11-23 but has not eliminated them. Raspberry Pi
load must be checked during commissioning.

‡ C2 stopped before navigation. The first initial localization-gate attempt saw no `/map`
publisher yet (DDS discovery), and the runner's retries reused a report filename that
`check_localization.py` refuses to overwrite. This was a defect in the new runner, not a
navigation result. Fixed (one report per attempt); C2 is preserved and was rerun as C2b.

### Test A — baseline named-destination navigation
Hallway → North Room twice: 2/2 SUCCEEDED, no recoveries, executed path 2.52 m against a 2.50 m plan.
North Room is therefore validated by Nav2 navigation, in addition to the static map checks.
Figure: `fig_s2_baseline.png`.

### Test B — stationary unexpected obstacle
4/4 SUCCEEDED (3 default tree, 1 hardware tree), with no contact and minimum clearance 0.185–0.212 m.
The box was seen by the LiDAR, marked in the local and global costmaps before the leg, and
the first plan already bent south of it (2.83–2.93 m against 2.50 m for the baseline). Executed
paths were 2.94–3.01 m, and the legs took 73–82 s against 64–67 s for the baseline. Figure:
`fig_s3_static_obstacle.png` (A1 baseline plan dotted, global costmap at detection).

### Test C — obstacle introduced during navigation
3/3 SUCCEEDED (C1, C2b default; C3 hardware tree). The box was spawned when the robot crossed
x = 0.45 m heading west, with a **0.54–0.55 m gap** between the robot outline and the box. LiDAR
returns on the box appeared in the same 10 Hz scan. The local costmap marked it after
**0.5–0.7 s** and the published global costmap after **0.8–1.9 s**. The plan computed before the
obstacle existed ran through it; the first plan after detection detoured south.
Minimum clearance was 0.189–0.238 m, with no contact. Figure: `fig_s4_dynamic_obstacle.png`
(plans before/after, robot position at spawn).

### Test D — fully blocked route (expected failure)
The panel was marked in the global costmap before the leg. Nav2 found no path and the mission
ended **FAILED** ("Nav2 aborted the mission"), reported by the adapter. The robot never
approached the panel (closest 1.20–1.23 m) and made no contact. This is the expected outcome, not a
software defect. The two trees differ in what the robot does:

| | D1 default tree | D2 hardware tree |
| --- | --- | --- |
| Time to FAILED | 38.8 s | 10.8 s |
| Recovery behaviors run | Spin ×2, BackUp ×1, Wait ×1 + costmap clearing | Wait ×1 + costmap clearing |
| Robot displacement during the failed mission | 0.31 m (backed toward the south partition) | 0.003 m |

This supports removing Spin and BackUp on hardware until they are reviewed: with no route,
they move the robot without achieving anything. Figure: `fig_s5_blocked_route.png`.

### Test E — obstacle removal
The box was marked in the global costmap (65 lethal/inscribed cells in its area against a baseline
of 9 from partition inflation) and then deleted. LiDAR ray tracing restored the baseline count
within **1.6 s** (wall). The following leg succeeded in 67.4 s with no recoveries, the same as the
baseline (63.5–67.5 s), so no stale obstacle remained. Figure:
`fig_s6_removal_costmap_clearing.png`.

The hardware behavior tree's obstacle trials (B3, C3) are shown together in
`fig_s7_hardware_bt_obstacles.png`.

## Named destinations — Nav2 planning between all pairs

`checks/destination_pairs.json` (`scripts/plan_destination_pairs.py`, planning only, no motion,
saved-map stack): **12/12 ordered pairs planned**. Examples: Home → North Room 1.83 m, Home →
South Room 1.87 m, South Room → North Room 3.66 m. Static map checks
(`team13_destinations validate`) pass for all four destinations; North Room clearance is 0.559 m.

## Hardware software checks without hardware (synthetic inputs, isolated ROS domains)

| Check | Result | Evidence |
| --- | --- | --- |
| `gate_smoke_test.py`: motion gate node with fake `/scan`, `/odom`, heartbeat | 9/9 checks, 3 consecutive runs (plus one earlier interactive 9/9). Blocked by default; authorization refused without `allow_motion`; clamp 0.10 m/s and 0.40 rad/s; no reverse; heartbeat loss → zero after 0.97–1.00 s with a latched fault; LiDAR/odom loss → zero | `checks/gate_smoke_run{1,2,3}.txt` |
| An earlier run failed "reverse blocked" | **test artifact:** forward commands still in flight from the previous step were counted. The check now asserts that no negative velocity is ever published, after a 0.2 s settling window | `checks/gate_smoke_try2_inflight_artifact_FAIL.txt` |
| `hw_launch_smoke_test.py`: full `robot_navigation.launch.py` with fake TF, scan and odom | 6/6. Lifecycle active; `/navigate_to_pose` up; gate blocking; gate-requiring mission REJECTED (exit 3); during a goal Nav2 issued 108 non-zero commands and **all 214 `/cmd_vel` messages were zero** | `checks/hw_launch_smoke_report.json` |
| First launch smoke run | 5/6. The mission *was* refused, but the CLI exited 1 instead of 3. CLI fixed to exit 3 for REJECTED | `checks/hw_launch_smoke_try1_exitcode_FAIL.json` |
| Unit tests | mission adapter 20 (incl. a real Tk-loop responsiveness test with the real adapter thread), bringup 12, existing simulation 27 (+ colcon wrapper = 28) | `pytest` |

## Limitations

- Simulation only. The simulated LiDAR, drivetrain and box are idealized; real cardboard,
  LiDAR noise, wheel slip and latency are untested.
- Small sample: 2 baseline, 4 static, 3 dynamic, 2 blocked and 1 removal trial; one obstacle
  position and one route.
- Detection times use the published costmap topics (1–3 Hz); the planner's internal costmap
  can be earlier.
- No RViz screenshots were captured. Runs were headless to limit VM load; the figures are drawn
  from the recorded plans, trajectories and costmap messages.
- The saved map lacks the north exterior wall (see
  [HARDWARE_ARCHITECTURE.md §5](../../physical_deployment/HARDWARE_ARCHITECTURE.md)); after
  North Room arrivals, scan-to-map agreement was 0.67–0.89 (1.00 at Home), while AMCL stayed within 0.044 m of truth.
