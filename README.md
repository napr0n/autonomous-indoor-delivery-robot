# Autonomous Indoor Delivery Robot — ROS 2 Digital Twin & Sim-to-Real Integration

This repository contains the simulation and navigation software I developed for a Mechanical
Engineering Senior Design project: an indoor delivery robot based on the Yahboom MicroROS Pi5
(Raspberry Pi 5, 2D LiDAR, skid-steer drive). My role on the team was **Simulation, Digital
Twin, and Sim-to-Real Validation Engineer**.

In a Gazebo model of a 6 × 5 m office, the robot:

- explores and maps the office on its own;
- saves the map;
- restarts with AMCL localization on that map;
- drives to named rooms with Nav2, avoiding obstacles that are not in the map.

The `deployment/` folder holds the packages I prepared for running the same configuration on the
physical robot. **Hardware testing has not been done yet**; all results below are from
simulation.

![Autonomous exploration: robot path and the 14 frontier goals over the saved map](docs/figures/portfolio/exploration_trajectory.png)

## My contributions

- Integrated the vendor robot model into Gazebo Classic: drive, simulated LiDAR, odometry, TF.
  Built the office world: hallway, two rooms, 1 m doorways, furniture.
- Integrated SLAM Toolbox with Nav2, and wrote a frontier-exploration node that stops when no
  reachable frontier is left.
- Wrote tools to save and audit maps and measure coverage against the world model.
- Configured map_server, AMCL and Nav2, and wrote a localization check that runs before each
  goal.
- Wrote an unattended script that runs explore → save map → restart with AMCL → navigate.
- Designed the test series, and diagnosed and fixed the navigation failures they exposed (see
  the challenges below).
- Wrote a named-destination mission adapter for Nav2 (state machine, CLI, Tkinter bridge).
- Prepared the hardware deployment: launch files, generated parameters, a motion-authorization
  gate, preflight checks, a deployment archive, and a construction drawing for the physical
  test office.

**AI assistance.** I used AI coding assistants, OpenAI Codex and Anthropic's Claude Code, to
write much of the code, the analysis and plotting scripts, and drafts of the documentation. I
set the requirements and experiments, made the engineering decisions, and reviewed and checked
the results. I ran the October navigation tests myself; most November simulation runs were
executed headless by the assistant under my direction, as noted in the test records.

**Team.** Other team members handled other parts of the project, including the mission logic
and operator interface. I connected a teammate's operator GUI to my mission adapter and tested it
in simulation. That GUI is their work, so it is not included here.

## Architecture

Mapping and navigation run as separate modes. During mapping, SLAM Toolbox publishes the map and
the `map → odom` transform. During navigation, map_server and AMCL do, using the saved map.

```mermaid
flowchart LR
    gz["Gazebo office + robot<br/>/scan, /odom, TF"] --> amcl["AMCL"]
    map[("saved map")] --> ms["map_server"] --> amcl
    ms --> gc["global costmap<br/>static + LiDAR obstacles"]
    gz --> gc
    gz --> lc["local costmap<br/>LiDAR obstacles"]
    ui["team13_goto / GUI"] --> ad["mission adapter"] -->|NavigateToPose| bt["Nav2 BT navigator<br/>replans at 1 Hz"]
    amcl --> bt
    gc --> pl["NavFn planner"]
    lc --> ct["RotationShim + DWB"]
    bt --> pl
    bt --> ct -->|/cmd_vel| gz
```

Main settings:

| Setting | Value |
| --- | --- |
| Robot radius | 0.13 m |
| Costmap inflation | 0.22 m |
| Speed limits | 0.06 m/s and 0.35 rad/s |
| Goal tolerance | 0.12 m |

Software: Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, Nav2 1.1.20, SLAM Toolbox, Python.

## Results (simulation)

| Test | Result |
| --- | --- |
| Unattended explore → map → AMCL → navigate (1 run) | 14/14 exploration goals; 3/3 navigation goals; 0 recoveries |
| Map coverage, same run | 99.95% of the reachable floor cells observed (6,652 of 6,655) |
| Maximum AMCL position error vs. simulator ground truth, same run | 0.0515 m (5.15 cm) at the measured localization checkpoints |
| Doorway navigation, before vs. after fix (6 legs each) | 2/6 → 6/6 |
| 4 named destinations | all 12 ordered pairs planned |
| Box placed on the route beforehand | 4/4 reached the goal, no contact, 0.185–0.212 m clearance |
| Box appearing in front of the robot mid-route | 3/3 reached the goal; obstacle in the local costmap within 0.5–0.7 s |
| Only doorway blocked | mission reported FAILED, no contact (expected behavior) |
| Regression tests | 28 (simulation package), 20 (mission adapter), 12 (hardware bringup), all passing |

The results come from separate documented runs and controlled trial series. Each value is
reported from its own experiment; values are not combined across experiments.
[docs/portfolio/RESULTS.md](docs/portfolio/RESULTS.md) lists the source files for each number.
It also covers the hardware-package checks, which were run with simulated inputs.

| Saved-map navigation (planned vs. driven) | Obstacle added during navigation |
| --- | --- |
| ![Saved-map navigation](docs/figures/portfolio/saved_map_navigation.png) | ![Obstacle mid-route](docs/figures/portfolio/mid_mission_obstacle.png) |

![RViz view reproduced on the saved map](docs/figures/portfolio/rviz_REPRODUCED_navigation_path.png)

*The RViz view above was reproduced after the run in a new simulation on the same saved map. It
is not a screenshot from the original run.*

## Engineering challenges

| Problem | Cause | Fix | Result |
| --- | --- | --- | --- |
| Robot stopped at a doorway with a hairpin turn | DWB's goal critics measured straight-line distance to a path point on the other side of the wall, so stopping scored best | `forward_prune_distance` 2.0 → 0.5 m | Doorway legs 2/6 → 6/6 |
| Random behavior-tree failures on the VM | 20 ms action-acknowledgement timeout too short under load | timeout raised to 100 ms | Recoveries 14 → 6 on the same legs |
| Robot stuck turning in place | Simulated drive barely turns below ~0.1 rad/s | Nav2 RotationShimController around DWB | Return trips 128–162 s → 42–69 s, no recoveries |
| Map distorted by a false loop closure | North and south rooms look alike to the scan matcher | Loop-closure search limited to 1.5 m | Final map matches the world model (99.89% of occupied cells within one cell) |

Write-ups with the data:

- [Doorway navigation case study](docs/portfolio/CASE_STUDY_DOORWAY.md)
- [Obstacle avoidance case study](docs/portfolio/CASE_STUDY_OBSTACLE_AVOIDANCE.md)

![Doorway trajectories before and after the fix](docs/figures/portfolio/doorway_case_study.png)

## Moving to the real robot

The hardware launch in `deployment/src/team13_robot_bringup` uses parameters generated from
the validated simulation configuration. Only documented changes are allowed: real time instead
of simulation time, the vendor's frame names, and no reversing. A test fails if the parameters
drift.

Velocity commands pass through a motion gate. The gate:

- blocks motion by default;
- clamps speed;
- stops the robot if the operator heartbeat, LiDAR, odometry or localization data stops.

The gate blocks or zeros velocity commands in software. This was checked only with simulated
inputs; physical stopping performance has not been validated. It is not an emergency stop, and
a physical stop still has to be fitted and checked before autonomous runs.

The construction drawing below was generated from the simulation world file, so that the
cardboard test office matches the digital twin.

![Office construction drawing](docs/figures/portfolio/office_construction_drawing.png)

Remaining hardware work is listed in
[docs/physical_deployment/DEPLOYMENT_HANDOFF.md](docs/physical_deployment/DEPLOYMENT_HANDOFF.md).
It includes calibration (footprint, LiDAR height, odometry, minimum speeds), the safety checks
and supervised test runs.

## Running it

You need Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, and the Yahboom `yahboomcar_description`
package. The Yahboom package is not included here; it comes with the robot's software from
Yahboom. Full instructions, including the demos and tests:
[docs/portfolio/SETUP_AND_DEMOS.md](docs/portfolio/SETUP_AND_DEMOS.md).

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-gazebo-ros-pkgs ros-humble-xacro python3-scipy python3-pil python3-yaml
mkdir -p ~/team13_ws/src && cd ~/team13_ws/src
git clone https://github.com/napr0n/autonomous-indoor-delivery-robot.git team13_simulation
# copy yahboomcar_description into ~/team13_ws/src
cd ~/team13_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
source install/setup.bash

# explore, save the map, restart with AMCL and visit three goals (about 17 minutes, headless)
cd ~/team13_ws/src/team13_simulation
python3 scripts/demo_workflow.py --output ~/team13_ws/demo_run_01 \
  --goal 0.75 0 0 --goal 1.0 -1.3 -1.5707963 --goal 0 0 0
```

## Repository layout

```text
launch/, config/, worlds/, maps/, rviz/   simulation package (team13_simulation)
scripts/                                  explorer, workflow runner, localization check, test tools
tests/                                    regression tests
deployment/src/team13_mission_control/    named destinations and mission adapter
deployment/src/team13_robot_bringup/      hardware launch, parameters, motion gate
deployment/scripts/                       packaging, smoke tests, robot install
docs/portfolio/                           setup, results and case studies
docs/physical_deployment/                 hardware notes, commissioning guide, construction drawing
docs/test_results/, docs/figures/         recorded test data and figures
```

## Limitations

- **Hardware:** no testing on the physical robot yet.
- **Sample size:** the full unattended workflow was run successfully once, and the obstacle
  tests used one obstacle position on one route.
- **Simulation fidelity:** the simulated sensors and drive are cleaner than real ones.
- **Saved map:** the map lacks the north exterior wall, which falls on its edge. This lowers
  scan-to-map agreement in the north room (0.67–0.89 vs. 1.00 at Home), although AMCL error
  there stayed within 0.044 m.
- **Turning at goals:** when a goal's heading is opposite to the arrival direction, the robot
  can oscillate at the goal (2 of 12 doorway legs; both still finished).

## Credits and license

ROS 2, Gazebo, Nav2 and SLAM Toolbox are third-party open-source projects. The Yahboom robot
description and vendor software are not redistributed here. Details:
[ATTRIBUTION.md](ATTRIBUTION.md).

No license has been chosen for this repository yet, so all rights are reserved for now. The
package manifests (`package.xml`, `setup.py`) declare Apache-2.0, but no license file has been
added; see [ATTRIBUTION.md](ATTRIBUTION.md#repository-license-status).
