# Deployment status — end of the simulation and preparation phase (2026-11-23)

The simulation and preparation phase is complete. The next phase is **supervised physical
commissioning** ([HARDWARE_VALIDATION_GUIDE.md](HARDWARE_VALIDATION_GUIDE.md)).
**No physical-robot test has been performed.** Every result below comes from simulation or from
software checks on the development VM.

## 1. Validated configuration

The simulation configuration, launch files, world, maps and RViz files used for the hardware
package are the validated ones from the 2026-11-23 unattended workflow. The saved map used on
the robot is byte-identical to that run's map (SHA-256 `fc47beba…f799bf`).

## 2. Regression and software checks (no simulation experiments)

| Suite | Result |
| --- | --- |
| Simulation package tests (`tests/`) | 27 passed (`colcon test team13_simulation`: 28 tests, 0 failures) |
| `scripts/validate_navigation.py` | PASS (static configuration checks) |
| Mission adapter (`deployment/src/team13_mission_control/test`) | 20 passed |
| Hardware bringup (`deployment/src/team13_robot_bringup/test`) | 12 passed |
| `derive_hardware_params.py --check` | hardware parameters up to date |
| `team13_destinations validate` | 4/4 destinations pass; map hash matches |

Earlier in this phase: motion-gate smoke test 9/9 (×3) and hardware-launch smoke test 6/6
(synthetic inputs). Results and evidence: [test_results/sim2real_20261123](../test_results/sim2real_20261123/README.md).

## 3. Deployment archive

`deployment/scripts/package_deployment.sh [OUTPUT_DIR]` builds a source archive from the committed
tree:

```
<OUTPUT_DIR>/team13_hardware_deployment_<commit>.tar.gz   (+ .sha256)
```

`MANIFEST.txt` inside the archive names the exact commit. Source only: build it on the target as
in [DEPLOYMENT_AND_TRANSFER.md](DEPLOYMENT_AND_TRANSFER.md). The robot and the operator laptop
both need `src/` (`team13_mission_control`, `team13_robot_bringup`).

## 4. Integrated demonstration in Gazebo (digital twin)

Three terminals. The tested configuration was headless (`gui:=false rviz:=false`); the Gazebo
and RViz windows add rendering load on a VM. `~/team13_deploy_ws` is the overlay with the two
deployment packages ([setup guide](../portfolio/SETUP_AND_DEMOS.md#4-build-the-deployment-packages-named-destinations)).

```bash
# Terminal 1 — simulation, saved map, AMCL, Nav2 (wait for "Managed nodes are active" twice)
source /opt/ros/humble/setup.bash && source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true gui:=true rviz:=true \
  map:=$PWD/deployment/src/team13_robot_bringup/maps/office_explored_20261123.yaml

# Terminal 2 — named destinations through the mission-control adapter
source /opt/ros/humble/setup.bash && source ~/team13_ws/install/setup.bash
source ~/team13_deploy_ws/install/setup.bash
ros2 run team13_mission_control team13_goto Hallway
ros2 run team13_mission_control team13_goto "North Room"
# or the adapter test panel (buttons for every destination, Cancel, Pause/Resume, Return Home):
ros2 run team13_mission_control team13_mission_panel

# Terminal 3 — unexpected obstacle (after sending North Room, once the robot heads west)
source /opt/ros/humble/setup.bash && source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
ros2 run gazebo_ros spawn_entity.py -entity demo_box -file $PWD/worlds/demo_obstacle_box.sdf -x -0.35 -y 0.30 -z 0.25
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: demo_box}"     # remove it again
```

Stop with Ctrl-C in terminal 1, then check with `pgrep -x gzserver`. Simulation has no motion
gate, so a software stop cancels the mission and reports that no gate is available.

**Operator interface.** I also integrated a teammate's Tkinter mission-control interface in a
ROS 2 / Nav2 mode through `TkMissionBridge` and tested it live in Gazebo through its own buttons
(25/25 steps, including a mid-mission obstacle detour, pause/resume and return home). It is their
work and is not included in this repository. [MISSION_CONTROL_ADAPTER.md](MISSION_CONTROL_ADAPTER.md#connecting-an-external-gui)
describes how any Tk interface connects to the adapter.

## 5. Deliverable locations

| Deliverable | Path |
| --- | --- |
| Construction drawing | `docs/physical_deployment/office_construction_drawing.pdf` (plan 1:30 on 17 × 11 in + table), `office_construction_drawing.png` |
| Dimension table | `docs/physical_deployment/office_dimensions.csv` |
| Construction guide | `docs/physical_deployment/office_construction_guide.md` |
| Obstacle-avoidance figures | `docs/figures/sim2real/fig_s1_named_destinations.png` … `fig_s7_hardware_bt_obstacles.png` |
| Trial table and results | `docs/test_results/sim2real_20261123/trials.csv`, `README.md` (raw recordings kept outside Git) |
| Named destinations | `deployment/src/team13_mission_control/config/destinations.yaml` |
| Hardware launch / parameters / BT | `deployment/src/team13_robot_bringup/{launch,config,behavior_trees}/` |
| Guides | this folder: architecture, adapter, deployment/transfer, networking, validation, Expo |

## 6. Remaining physical commissioning requirements

Nothing below has been done. Each item is a step in [HARDWARE_VALIDATION_GUIDE.md](HARDWARE_VALIDATION_GUIDE.md).

**Safety prerequisites (block all autonomous motion until done)**
1. **Independent emergency stop:** identify or fit one (e.g. the board power switch, if it can be
   reached while the robot moves) and verify that it stops the wheels within 0.5 s, 3 times,
   independently of ROS (step 13). Software Cancel/Stop and the motion gate do not count.
2. **Firmware behavior when `/cmd_vel` stops:** measure with the wheels lifted (step 12a). If the
   board keeps executing the last command, the physical stop must be within reach at all times.
3. **Motion-gate watchdogs on the real robot:** heartbeat, LiDAR/agent loss and Nav2 loss
   each stop the wheels within 1.5 s (step 12b).
4. **Motor direction and sign conventions** with the wheels lifted (step 11).
5. A two-person procedure: operator plus safety supervisor; cardboard obstacles only.

**Robot software environment (inspect, do not modify the vendor system)**
6. Pi OS, architecture (aarch64), Docker image tag and architecture, the vendor container start
   script compared with `ros2_humble_team13.sh`.
7. `ROS_DOMAIN_ID` (vendor default 20), RMW implementation, vendor base node visible.
8. `install_on_robot.sh --check-only`, especially whether `nav2_rotation_shim_controller` is present;
   build on ARM64; map hash check.
9. Actual interfaces: `/scan` frame id, range limits, rate, QoS and beam direction; `/odom_raw`,
   `/imu`, `/imu/data`; `/odom` and the TF tree with a single `odom -> base_footprint` publisher.

**Measurements and calibration (replace provisional values via `derive_hardware_params.py` / launch arguments)**
10. Footprint (currently a 0.13 m radius from the simulation model), including protrusions.
11. LiDAR pose and **height above the floor**, which sets the cardboard wall height
    (≥ LiDAR height + 0.30 m).
12. Odometry scale (1 m straight, 360° turn).
13. Minimum controllable linear and angular velocity (deadband) compared with the conservative
    limits (0.06 m/s, 0.35 rad/s); acceleration; goal tolerance; doorway clearance.
14. Pi CPU load during navigation; watch for behavior-tree acknowledgement timeouts.

**Environment and localization**
15. Build the cardboard office to the drawing and record the measured deviations.
16. LiDAR-to-map alignment check at Home, Hallway, North Room and South Room. The saved map lacks
    the north exterior wall (map edge y = 2.50 m), so lower agreement in the north room is
    expected. Never edit the map; fix the build or the TF.
17. Localization stability (stationary drift, positions at the floor marks versus tape).

**Navigation and interface**
18. Supervised low-speed missions: Hallway, then North Room and South Room (3 consecutive successes each).
19. Obstacle tests on the robot: static, mid-mission, blocked doorway (expect FAILED, no
    motion recoveries), removal.
20. Operator interface in hardware mode: refusal while not authorized, heartbeat stop on close,
    Cancel, Pause/Resume, Return Home, software stop withdraws gate authorization.
21. Review whether to re-enable Spin/BackUp recoveries (currently removed on hardware).

## 7. Readiness summary

| Component | State |
| --- | --- |
| Construction drawing and dimension table | complete |
| Named destinations, mission adapter | verified in simulation |
| Unexpected-obstacle avoidance | verified in simulation |
| Operator interface (teammate's GUI, ROS 2 mode) | integrated and verified in simulation; not in this repository; not hardware-tested |
| Hardware launch, parameters, motion gate, preflight | implemented, built and tested on x86 with synthetic inputs; not hardware-tested |
| Deployment package | built from source on x86; ARM64 build not yet done |
| Geometry, odometry, speed limits, firmware timeout | require physical measurement / calibration |
| Independent emergency stop | **unresolved prerequisite** |
| Physical navigation and obstacle avoidance | not performed; this is the commissioning phase |
