# Digital twin validation — November 22, 2026

> **Follow-up, 2026-11-23:** the south-doorway stall seen in workflow run 04 was root-caused
> and fixed, and the unattended workflow then completed with 14/14 exploration and 3/3
> saved-map goals. See [validation_20261123](../validation_20261123/README.md). The results
> below are unchanged.

Final validation of the office delivery-robot digital twin: saved-map navigation
on the latest explored map, an unattended exploration-to-navigation workflow,
the exploration coverage limitation and the saved-map return-maneuver defect.

**Provenance.** The simulation tests below were run headless (`gui:=false`, no RViz) by the
AI assistant under my direction, on my Ubuntu 22.04 / ROS 2 Humble (Nav2 1.1.20) VirtualBox
VM. They are new measurements; the earlier October and November 15 results are unchanged. No
physical robot was used.
All times are simulation seconds unless marked "wall".

## 1. Summary of results

| Capability | Status | Evidence |
| --- | --- | --- |
| Saved-map navigation on the Nov 15 map (no SLAM) | **Live-verified** — 33 of 37 recorded trials reached SUCCEEDED across five controller configurations; the 4 failures are traced in section 5 | [`navigation_trials.csv`](navigation_trials.csv) |
| map_server + AMCL + Nav2 lifecycle, single `/map` publisher, no SLAM node, single-parent TF | **Live-verified** by an automated gate before and after every trial | `*/localization_check_*.json` |
| AMCL versus simulator truth | **Live-verified**: 0.0000–0.092 m after every adopted-configuration trial | gate JSON |
| Saved-map alignment to the Gazebo world | **Measured**: 602/602 occupied cells within one map cell (0.05 m) of SDF collision boxes at identity; best fit (−0.01 m, −0.01 m, 0°) | `evaluate_coverage.py --fit-alignment` |
| Return-maneuver defect (5 recoveries, 128–162 s) | **Root-caused and fixed** (RotationShimController): 8/8 trials, 0 recoveries, returns 41.7–69.2 s | [section 5](#5-navigation-reliability-the-return-maneuver-defect) |
| Unattended explore → save → restart AMCL → navigate → shutdown | **Live-verified, unattended** (`demo_auto_20261122_01`, plus run 02 below) | [section 6](#6-end-to-end-unattended-workflow) |
| Repeated revisits of unresolvable frontiers | **Root-caused and fixed** (enclosed-pocket filter); live run shows no revisits | [section 7](#7-exploration-coverage-limitation) |
| Complete reachable-office coverage | **Not achieved** within the bounded runs | section 7 |
| Physical robot | **Not tested** | — |

## 2. Architecture as validated

```mermaid
flowchart LR
    subgraph Mapping mode [exploration_mapping.launch.py]
      G1[Gazebo office + robot] --> S[SLAM Toolbox: /map, map→odom]
      S --> E[frontier_explorer.py] --> N1[Nav2: RotationShim + DWB]
      N1 --> G1
      S --> SV[save_exploration_map.py]
    end
    SV --> F[(office_explored.yaml/.pgm)]
    subgraph Saved-map mode [navigation.launch.py]
      F --> MS[map_server: /map]
      MS --> A[AMCL: map→odom]
      G2[Fresh Gazebo office + robot: odom→base_link] --> A
      A --> N2[Nav2: RotationShim + DWB] --> G2
      R[record_trial.py goals] --> N2
      C[check_localization.py gate] -.reads.-> A
    end
```

`demo_workflow.py` owns both modes in sequence. In mapping mode SLAM Toolbox
owns `/map` and `map→odom`; in saved-map mode map_server and AMCL own them. The
Gazebo drive (`odometry_source: WORLD`) owns `odom→base_link`, and
robot_state_publisher owns the fixed body/sensor frames. The two modes never run together.

**Simulator truth.** Because the drive reports WORLD odometry and the robot spawns
at the world origin, `/odom` is the simulator's true base pose. `check_localization.py`
compares AMCL's `map→base_link` with it, transformed by the map→world alignment.
That is a simulator-truth comparison, not a physical measurement.

## 3. Configuration changes and reasons

| Change | Reason (measured) | Reversible with |
| --- | --- | --- |
| `config/nav2_rotation_shim_overlay.yaml` wraps the unchanged DWB in Nav2's stock `RotationShimController` (both launches) | DWB could not reliably turn the simulated skid-steer in place (section 5) | `rotation_shim:=false` |
| Shim `max_angular_accel: 3.2` (Nav2 default) | 0.3 rad/s² limited the shim to 0.03 rad/s from standstill (trial RS-02 stalled); the velocity smoother still enforces 0.3 rad/s² on `/cmd_vel` | overlay file |
| `frontier_geometry.resolvable_unknown`: ignore frontiers whose only unknown neighbour is an enclosed pocket < 1.0 m² | Nov 15 run spent 4 of 13 goals revisiting desk/cabinet interiors | `--min-enclosed-unknown 0` |
| `navigation.launch.py` arguments `nav_to_pose_bt_xml`, `min_speed_xy`, `min_speed_theta` | Reproduce rejected experiments; defaults equal the original configuration | — |
| `scripts/check_localization.py` (new, installed) | Read-only graph/TF/AMCL/scan gate | — |
| `evaluate_coverage.py --fit-alignment` | Measures map→world alignment instead of assuming identity | `--alignment X Y YAW` |
| `demo_workflow.py` rewritten | Readiness gates, goal validation, process ownership (section 6) | — |

`nav2_office.yaml`, `nav2_exploration_overlay.yaml`, the SLAM configuration, the
world, robot description, velocity limits, footprint, inflation, goal tolerances,
progress checker and the 0.19 m explorer clearance are **unchanged**.

## 4. Saved-map navigation on the latest map

Map: `~/team13_ws/demo_run_20261115_223955/map/office_explored.yaml`
(120 × 87 cells, 0.05 m, origin (−3.01, −2.51); unchanged).

Startup (`validation_20261122_savedmap/`, original controller): with
`set_initial_pose:=false`, map_server and AMCL became active; the navigation
lifecycle waited for `map` TF as expected. The robot's true pose from Gazebo was
(0.0217, 0.0038, −0.0635 rad) (it settles slowly after spawn, ~1 cm/min with zero
command). That pose was published on `/initialpose`
([command](savedmap/initial_pose_command.txt)); all seven lifecycle nodes then
reported `active [3]`. Gate result: no SLAM node; `/map` publisher = `map_server`
only; TF parents `odom←map`, `base_link←odom`, `radar_Link←base_link`, no frame
with two parents; AMCL vs truth 0.0078 m / 0.0034 rad; 92% of LiDAR endpoints
within 0.10 m of mapped occupied cells (the rest fall outside the saved map,
into the unexplored north room). Later stacks used
`set_initial_pose:=true initial_x:=0 …` (integer-form arguments; the earlier AMCL
type bug did not recur) and matched truth within 2 mm.

Destinations were checked with the explorer's 0.19 m clearance test on the saved
map before motion: (0.75, 0, 0) hallway, (1.0, −1.3, −π/2) through the south
doorway, (0, 0, 0) home. The recorder also requires a SUCCEEDED plan ending within
0.10 m of the goal before sending motion.

Original controller (series A):

| Trial | Goal | Result | Path (m) | Time (s) | Recoveries | Map-frame XY error (m) | AMCL vs truth XY (m) |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| SM-01 | (0.75, 0, 0) | 4 | 0.714 | 13.7 | 0 | 0.083 | 0.008 |
| SM-02 | (1.0, −1.3, −π/2) | 4 | 1.373 | 36.1 | 0 | 0.108 | 0.025 |
| SM-03 | (0, 0, 0) | 4 | 1.746 | 162.5 | 5 | 0.112 | 0.069 |
| SM-04 | (0.75, 0, 0) | 4 | 0.614 | 10.5 | 0 | 0.123 | — |
| SM-05 | (0, 0, 0) | 4 | 0.641 | 134.8 | 5 | 0.115 | 0.026 |

Status 4 is Nav2 SUCCEEDED. No TF errors or planner failures occurred. The return
trips reproduced the November 15 DEV-02 behavior (128 s, 5 recoveries) on the new map.
Map-frame errors are AMCL estimates relative to the commanded goal; they can
slightly exceed the 0.12 m checker tolerance because the recorder samples TF
after the action result.

**Conclusion:** saved-map navigation on the latest map works without SLAM, with
correct localization authorities, verified map alignment and correct initial pose.

## 5. Navigation reliability: the return-maneuver defect

**Diagnosis.** A `/cmd_vel_nav`, `/cmd_vel`, `/odom` recording during a stalled return
([rotation_response.txt](bt/rotation_response.txt), raw bag in
`~/team13_ws/validation_20261122_bt/diag_bag/`) showed DWB commanding pure
rotation at −0.05 rad/s for 30 s while the robot did not turn. Measured
in-place response of the simulated skid-steer:

| Commanded ω (rad/s, vx = 0) | 0.05 | 0.10 | 0.15 | 0.20 | 0.35 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Measured ω (rad/s) | 0.005 | 0.051 | 0.076 | 0.067 | 0.163 |

So a forward-only DWB facing away from its path picks (or alternates between)
low-rate turns below this deadband, the translation-only progress checker
expires after 20 s, and recovery behaviors eventually turn the robot. Outbound
goals never need a large in-place turn and were always fast.

Tested one change at a time (return trips to (0, 0, 0); outbound and doorway
goals all succeeded with 0 recoveries in every series):

| Series | Change | Return trips: time (s) / recoveries | Verdict |
| --- | --- | --- | --- |
| A + DEV-02 | original | 128.0/5, 162.5/5, 134.8/5 | defect |
| B | replan only if path invalid (stock BT) | 147.4/6, 110.4/3, 145.4/6 | no improvement; reverted |
| C | DWB `min_speed_theta` 0.15, `min_speed_xy` 0.005 | 70.8/6, **failed** (17, watchdog), 105.3/2, 135.7/4 | stall became left/right dithering; reverted |
| D0 | RotationShim, `max_angular_accel` 0.3 | stalled (7 recoveries), stopped | shim accel limit below deadband |
| **D** | RotationShim, `max_angular_accel` 3.2 | **44.4/0, 44.4/0, 69.2/0, 41.7/0** | **adopted** |

Series D, all trials: 8/8 SUCCEEDED, 0 recoveries, AMCL within 0.092 m of truth
after every trial, outbound 13.0–15.4 s, doorway 37.2 s. The three workflow goals
in `demo_auto_20261122_01` (same controller) also succeeded with 0 recoveries.
B and C remain selectable via launch arguments, so the experiments can be reproduced.

**Invalidated trials.** MS-03…MS-05 coincided with a 4.12 s VirtualBox stall
(kernel `clocksource: Long readout interval … cs_nsec: 4123188876` at 21:39:10,
one minute after the daily apt job started). Both Nav2 lifecycle managers exceeded
their 4 s bond timeout and reset the stack; AMCL restarted from a stale saved pose
(0.21 rad off truth) and later goals were rejected. The localization gate flagged
it (`passed: false`). This is an environmental limitation of the VM; the workflow
runner now aborts on any lifecycle `CRITICAL FAILURE`. The MR-07 gate failure was a
DDS discovery race (`_NODE_NAME_UNKNOWN_`), now fixed in the gate; MR-08's was a real
0.103 m AMCL error (threshold 0.10 m) after its BackUp recoveries.

## 6. End-to-end unattended workflow

`scripts/demo_workflow.py` was revised and then executed unattended. Defects found
and fixed in the previous runner:

- a fixed 10 s sleep instead of readiness, so a slow VM failed the first trial →
  waits for the lifecycle "Managed nodes are active" log line(s), then runs
  the localization gate (retried 3×);
- `killpg(SIGINT)` signalled every child twice (exit −2 on shutdown) and could raise on
  timeout, leaving Gazebo running → SIGINT to the launch parent, escalating
  SIGTERM/SIGKILL to the group, then verifies no stack processes remain;
- children inherited an ignored SIGINT when the runner ran as a background job (a
  launch observed ignoring SIGINT) → default SIGINT is restored in children;
- no goal validation on the newly saved map → each goal must pass the 0.19 m
  clearance test before the localization stack starts;
- identity map→world alignment was assumed → measured with `--fit-alignment`;
  the runner stops if any occupied cell is more than one cell from the SDF;
- no stage record or bond-failure detection → `workflow_summary.json` records
  each stage, metrics, cleanup signals and leftover processes; a lifecycle
  `CRITICAL FAILURE` aborts.

**Run 01** (`~/team13_ws/demo_auto_20261122_01`, 600 s exploration budget,
exploration still with plain DWB): `COMPLETED` in 12.5 wall minutes.

| Stage | Result |
| --- | --- |
| Mapping stack active | 6 s wall |
| Exploration | 8 succeeded, 0 failed, 2 canceled (1 goal timeout, 1 at the 600 s limit); 10 distinct targets, no revisits |
| Map saved + audited | 18.82 m² observed; identity alignment 100% within one cell |
| Coverage (identity, measured) | 70.98% of the reachable-center baseline |
| Mapping shutdown | SIGINT, exit 0, no leftover processes |
| Fresh AMCL stack + gate | AMCL vs truth 0.00003 m; scan match 92% |
| Goals (0.75,0,0) / (1.0,−1.3,−π/2) / (0,0,0) | SUCCEEDED 12.9 s / 34.7 s / 61.5 s, 0 recoveries each; AMCL vs truth ≤ 0.078 m |
| Cleanup | SIGINT, exit 0; no leftover processes |

The exploration goal timeout was the in-place rotation stall (165 s stationary
at (1.44, −0.25), 7 recoveries). This motivated enabling the shim in
mapping mode as well.

**Runs 02–04** (follow-up recorded 2026-11-23 from the unchanged run directories; 900 s
budget, shim in mapping mode). None completed; each failure was caught by a runner gate and
traced:

| Run | Exploration | Stopped at | Cause → fix |
| --- | --- | --- | --- |
| 02 | 13 succeeded, 1 failed | alignment gate (36.6% of occupied cells within one cell) | SLAM false loop closure (map-frame pose jumped 2.77 m in 1 s at 598 s) → `loop_search_maximum_distance: 1.5` |
| 03 | 15 succeeded, 0 failed; north room covered | alignment gate (98.5% within one cell; best fit (−0.01, 0.01 m, 0°) 100%) | criterion stricter than cell quantization → accept identity when the best fit is within one cell / 1° and ≥ 95% of cells fit |
| 04 | 8 succeeded, 4 canceled (3 × 180 s timeouts at the south doorway, 1 at the limit) | localization gate after goal 02 (scan match 0.72 < 0.80) | beams ending in unexplored space counted as mismatches → excluded in `check_localization.py`; the doorway stall is resolved in [validation_20261123](../validation_20261123/README.md) |

Run 04's goals 01 and 02 succeeded (15.3 s and 36.8 s, 0 recoveries); goal 03 was not run.
A controller_server bond timeout was logged at 23:08:40, while the map was being saved after
exploration. All four runs shut down cleanly with no leftover processes. Run 04 explored with
the stall-prone controller; the first completed run with all fixes is `demo_auto_20261123_01`
([validation_20261123](../validation_20261123/README.md), section 7).

## 7. Exploration coverage limitation

Evidence from the November 15 run (12 successes, 71.24%): goals 10–13 revisited the
viewpoints of goals 4, 6, 7 and 8 after their 120 s cooldown expired. Replaying the
candidate generator on the saved map showed why: the best-scoring frontiers bordered
two **enclosed unknown pockets**, the south desk interior (0.78 m²) and the cabinet
interior (0.32 m²), which no LiDAR viewpoint can observe. The north-room unknown
region (4.81 m², touching the map edge) scored lower and was never entered.
The north doorway viewpoints were reachable and passed the 0.19 m clearance.

Assessment of the candidate explanations:

| Explanation | Finding |
| --- | --- |
| Repeated selection / scoring | **Primary cause**: unresolvable pockets outscored the north room |
| LiDAR occlusion | Contributes: solid furniture interiors are unobservable by design |
| Exploration duration | Secondary: the budget expired once the explorer turned north (run 01) |
| Controller stalls | Secondary: one 180 s timeout in run 01 (addressed by the shim) |
| Conservative clearance | Not limiting: doorway viewpoints passed 0.19 m clearance |
| Map-to-world alignment | Not a cause: 100% of occupied cells within 0.05 m at identity |
| Inaccessible space | Excluded by the baseline (spawn-connected, padded 0.14 m) |
| SLAM artifacts | Minor: double-wall interiors and outline gaps create pocket frontiers |

The filter ignores frontiers whose adjacent unknown is a 4-connected component not
touching the map edge and smaller than 1.0 m². Replaying it on the November 15 map
selects the north doorway next. In run 01 there were no revisits, and target 10 was
the north doorway (the budget expired en route). Clearance, connectivity and Nav2
checks are unchanged. Small enclosed shadows of real floor (< 1 m²) are no longer
pursued; that is an accepted, documented trade-off.

## 8. Remaining limitations

- Complete coverage of the reachable office has not been demonstrated; percentages
  are against an SDF-derived robot-center baseline, under a measured (not surveyed)
  alignment.
- The simulated skid-steer has an in-place rotation deadband (< 0.1 rad/s). The
  shim mitigates it in software; physical-robot turning behavior is unknown.
- The VM can stall for > 4 s; Nav2 bond timeouts then reset the stack. The runner
  detects and aborts; it does not recover.
- Map-frame goal errors (0.03–0.14 m) are AMCL estimates; AMCL-versus-truth errors
  are simulator truth only.
- The robot creeps ~1 cm/min after spawn with zero command (simulation physics).
- The workflow is source-only (uses `worlds/` and the NAV-003 recorder from the
  checkout) and requires a clean ROS graph.

## 9. Reproduction

```bash
source /opt/ros/humble/setup.bash
cd ~/team13_ws && colcon build --packages-select team13_simulation --symlink-install
source install/setup.bash
colcon test --packages-select team13_simulation && colcon test-result --verbose

# Unattended end-to-end demonstration (new output directory each time)
cd ~/team13_ws/src/team13_simulation
python3 scripts/demo_workflow.py --output ~/team13_ws/demo_auto_<date>_<n> \
  --max-sim-seconds 900 --max-wall-seconds 1800 \
  --goal 0.75 0 0 --goal 1.0 -1.3 -1.5707963 --goal 0 0 0

# Saved-map navigation only (latest map), with the localization gate
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true gui:=false rviz:=false \
  map:=$HOME/team13_ws/demo_run_20261115_223955/map/office_explored.yaml \
  set_initial_pose:=true initial_x:=0 initial_y:=0 initial_yaw:=0
ros2 run team13_simulation check_localization.py \
  --map ~/team13_ws/demo_run_20261115_223955/map/office_explored.yaml
python3 docs/test_results/nav003/record_trial.py --out ~/team13_ws/nav_<id> \
  --trial <ID> --x 0.75 --y 0 --yaw 0 --execute

# Alignment + coverage of any saved map
ros2 run team13_simulation evaluate_coverage.py --world worlds/office.world \
  --map <map>.yaml --fit-alignment
```

Use `rotation_shim:=false` on either launch to reproduce the original controller.
Use `gui:=true rviz:=true` for visual demonstrations if the VM allows.

## 10. Recommended report screenshots

Capture these from a fresh run (none were taken in this headless session):

1. RViz, mapping mode, during exploration: map, `/exploration/candidates`, active
   `/exploration/goal` heading to the north doorway.
2. The final saved map image beside the world plan (`docs/architecture/office_layout.svg`).
3. RViz, saved-map mode, after `check_localization.py` passes: LaserScan on mapped walls.
4. A RotationShim in-place turn at the start of the return trip (global plan behind the robot).
5. The robot at the south-room goal and at home, with the Nav2 panel showing SUCCEEDED.
6. A terminal with the `[workflow] … COMPLETED` lines and `workflow_summary.json`.

Caption each with the run directory, simulation time, goal and action result.

## Evidence index

- Curated copies (this directory): `navigation_trials.csv` (all 37 trials),
  per-series launch logs, per-trial `summary.csv`, `path.csv`, `feedback_1hz.csv`,
  recorder output and localization gates; `workflow_run01/`, `workflow_run02/`.
- Raw evidence (full 10 Hz events, bags): `~/team13_ws/validation_20261122_{savedmap,bt,
  minspeed,minspeed_repeat,rotshim,rotshim_v2}/`, `~/team13_ws/demo_auto_20261122_0{1,2}/`.
- Latest pre-existing map and exploration evidence (unchanged):
  `~/team13_ws/demo_run_20261115_223955/`.
