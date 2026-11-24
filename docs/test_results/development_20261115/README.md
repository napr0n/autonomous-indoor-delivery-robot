# Development verification — November 15, 2026

Tests run by the AI assistant under my direction on my Ubuntu 22.04 / ROS 2 Humble VM, with
live DDS, Gazebo, SLAM and Nav2. These are new measured results; the October tests are
unchanged.

## Changes and regression checks

The initial suite had 11 passing tests and one error: the cancellation mock used
`handle` instead of `nav_goal_handle`. The final suite has **24 passing Python
regression tests**, registered with ament; colcon also reports its enclosing CTest
entry (25 total entries, zero failures). Package build, Python syntax, git diff
whitespace check and the existing Humble navigation configuration validator pass.
`unit_tests.txt` preserves the final registered-test output.

The main fixes are exact-clearance recovery connectors, arrival-tolerance reserves
at frontier viewpoints, retry/exclusion handling, timeout cancellation before
reselection, bounded process shutdown, timestamp-aware recorder retries, AMCL
initial-pose argument typing, geometry-based map evaluation and a source workflow
runner. Current reproduction commands are in
[SETUP_AND_DEMOS.md](../../portfolio/SETUP_AND_DEMOS.md). Nav2 and SLAM Toolbox remain the
third-party planning, control and mapping components.

## Autonomous exploration and cancellation

- `exploration/`: fresh office simulation, five successful autonomous navigation
  goals; sixth goal canceled by `/exploration/stop`. Terminal status 5 received,
  explorer process exited with code 0. This trial preceded the endpoint-tolerance
  reserve and timeout-retry refinements.
- `exploration_final/`: resumed the same live SLAM session using those refinements;
  three successful navigation goals, one goal-timeout cancellation followed by
  further goal selection, and one cancellation at the 400 simulation-second run
  limit. No navigation aborts or rejected plans. Explorer exited with code 0.
- Total in this session: **eight successful autonomous goals**, plus three
  confirmed canceled goals. These are additional to the seven historical goals.
- The final exclusion-reason wording change was made during the second run and
  does not affect its motion logic. Exact-clearance recovery connectors were
  regression-tested and replayed offline at the historical last feedback pose;
  a live connector execution was not established by these runs.

The second run encountered long progress-check stalls near the lower-left
furniture. Nav2 recovery eventually moved the robot, and timeout cancellation
allowed exploration to continue. The diagnostic bag (`stall_diagnostics/`) records
12 wall seconds of map, TF, scans, costmaps, footprint, odometry and commands. The
recorder's exit 124 is the expected `timeout --signal=INT 12` status; rosbag flushed
and stopped cleanly. `stall_diagnostic_summary.json` gives a near-time sample:
local cost at robot center 59, commanded speed 0.0171 m/s and angular speed
0.20 rad/s. Distance to inscribed/lethal cost cells is not body-to-wall clearance.
The sample does not prove a collision; no contact-sensor validation was performed.

## Saved-map measurements

The final live `/map` was successfully saved and audited (`final_map/`):

| Quantity | Measured value |
| --- | ---: |
| Resolution | 0.05 m/cell |
| Dimensions | 121 × 89 cells |
| Free | 6,808 cells / 17.0200 m² |
| Occupied | 677 cells / 1.6925 m² |
| Unknown | 3,284 cells / 8.2100 m² |
| Observed (free + occupied) | 18.7125 m² |

The SDF-derived spawn-connected robot-center baseline is 16.6375 m². Assuming
identity map-to-world alignment, **70.08%** is observed/free in this map and
4.9775 m² remains unknown. The two historical maps yield 72.25% and 72.94% using
the same baseline. The new bounded trial therefore does **not** establish improved
full-office coverage or complete mapping. The baseline excludes body-inaccessible
space and is conditional on alignment; it is not a surveyed accuracy measure.
Derived historical reports are separate files; original evidence is unchanged.

## Saved-map localization and navigation

The complete mapping launch was stopped and a fresh simulator started with the
new map, AMCL and Nav2. The first startup exposed an existing launch bug: CLI
`initial_x:=0` rewrote a double parameter as integer. AMCL exited with code -6;
`nav_01/` records the resulting missing-TF startup failure, with no motion goal
sent. The launch now normalizes finite pose values to floating-point strings.
The same integer-form command then started successfully. AMCL, map_server and
planner reported active [3]; `/map` had exactly one publisher, map_server.

Navigation trial metrics are retained in each `summary.csv`; the final result
appendix below is generated from those files. `nav_01_retry` used a TF sample
0.1 s before its result. The final recorder revision additionally waits for a TF
sample at or after the action result; subsequent trials use that rule. All pose
errors are estimates in the AMCL map frame, not independent ground truth.

## Remaining acceptance limits

The staged sequence has live evidence for exploration, map saving and saved-map
startup. Full reachable-office coverage remains unproven, and reversing heading
can require lengthy Nav2 recoveries with the unchanged conservative controller.
The source automation runner has syntax and active-stack rejection checks; its
whole process has not yet been executed as a single unattended run. Recovery
connectors do not move if the current pose violates 0.19 m clearance, and spatial
exclusions can suppress locations that become reachable after loop closure.

For demonstration, use the staged procedure and retain the coverage limitation.
Do not advertise complete-office autonomous mapping or unsupervised reliability.
No physical-robot deployment or new RViz screenshots were performed. The guide
specifies screenshot collection and hardware validation separately.

## Final navigation metrics

| Trial | Action status | Sim duration (s) | XY error (m) | Yaw error (rad) | Recoveries |
| --- | --- | ---: | ---: | ---: | ---: |
| DEV-01 | startup failed | unavailable | unavailable | unavailable | unavailable |
| DEV-01-RETRY | 4 | 13.3000 | 0.1257 | 0.0057 | 0 |
| DEV-02 | 4 | 128.0000 | 0.0943 | 0.2056 | 5 |
| DEV-03 | 4 | 16.3000 | 0.0783 | 0.1905 | 0 |

Status 4 is Nav2 SUCCEEDED. Three saved-map navigation trials succeeded at two
selected destinations. The final recorder was used for DEV-02 and DEV-03; both
collected TF at or after the action result without timestamp exceptions. DEV-02
needed five recoveries and took 128 s; this is a reliability/performance limitation,
not a hidden failure. Pose error can differ slightly from the configured goal
checker tolerance because samples and estimates are taken at different times.

**Assessment:** the core staged demonstration is supported by live evidence;
complete reachable-office mapping and unattended reliability are not established.
The test-owned mapping and localization launches were stopped after testing.
