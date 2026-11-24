# Senior Design Expo — demonstration guide

**Prerequisite:** run the physical demonstration only after the hardware validation guide steps
1–24 have passed and been logged, including the **independent emergency stop** (step 13). If not,
run the **digital-twin backup** (§8). As of 2026-11-23 the obstacle-avoidance sequence has been
demonstrated **in simulation only**.

## 1. Demonstration story (about 5 minutes)

1. The robot starts at Home in the cardboard office and loads the map that its digital twin
   built autonomously in simulation.
2. AMCL localizes it with the real LiDAR; RViz on the laptop shows scan points on the map walls.
3. A visitor selects **North Room** in the mission-control interface; Nav2 plans through the
   north doorway.
4. While the robot drives, the operator places a cardboard box on the route at a safe distance.
5. The LiDAR detects it, the costmap marks it, the route bends around it, and the robot arrives.
6. The interface reports **SUCCEEDED**. Optionally, the visitor presses **Return Home**.

## 2. Equipment

- Robot (charged battery + spare/charger), cardboard office per the construction drawing, floor
  marks (Home arrow, destinations).
- Two cardboard obstacle boxes (≈ 0.30 × 0.30 m footprint, ≥ LiDAR height + 0.30 m tall), one
  100 cm doorway panel (blocked-route demo, optional). Keep them outside the office until used.
- Laptop with the Ubuntu VM (bridged networking), the mission GUI (or adapter test panel), RViz.
- A dedicated Wi-Fi router (or the robot hotspot), power strip, the printed construction drawing.
- Tape measure, spare tape, a stand to lift the robot's wheels.
- This guide and the commissioning log.

## 3. Roles

| Role | Responsibilities |
| --- | --- |
| Safety supervisor | stands beside the office, hand near the physical stop, watches the robot (not the screen), calls "STOP", keeps visitors outside the walls, places obstacles only when told and ≥ 0.6 m ahead of the robot |
| Operator | starts and stops software, authorizes motion, runs the GUI, watches RViz and gate status |
| Presenter | explains; never reaches into the office while the robot moves |

## 4. Safety prerequisites (check before the doors open)

- [ ] Commissioning log shows steps 1–24 passed with the deployed commit.
- [ ] Physical stop tested today (wheels lifted, 3 ×).
- [ ] Wall faces and doorways re-measured today (walls get bumped); Home mark intact.
- [ ] Battery above the level used during commissioning.
- [ ] Office floor clear; no visitor items inside; cables outside.
- [ ] Speed limits unchanged (Nav2 0.06 m/s, gate 0.10 m/s).

## 5. Startup commands

Robot (SSH from the laptop; see [DEPLOYMENT_AND_TRANSFER.md](DEPLOYMENT_AND_TRANSFER.md)):

```bash
# Pi host, terminal 1 — robot still for 5 s after power-on (gyro)
sh ~/start_agent_rpi5.sh                               # then reset the board; wait for connection
# Pi host, terminal 2 — vendor drivers (vendor container, vendor procedure)
sh ~/ros2_humble.sh
ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py
# Pi host, terminal 3 — navigation (deployment container)
~/team13_deploy/current/scripts/ros2_humble_team13.sh ~/team13_deploy/current
source /opt/ros/humble/setup.bash && source /root/team13_deploy/install/setup.bash
ros2 launch team13_robot_bringup robot_navigation.launch.py allow_motion:=true
# terminal 4 (docker exec into the same container)
ros2 run team13_robot_bringup preflight_check.py --expect-navigation
```

Laptop VM (`ROS_DOMAIN_ID` = robot value, bridged network; [NETWORKING.md](NETWORKING.md)):

```bash
deployment/scripts/network_check.sh <PI_IP>
ros2 launch team13_robot_bringup operator_rviz.launch.py
ros2 run team13_mission_control team13_mission_panel --hardware   # or the team GUI in ROS 2 mode
```

Then: robot on the Home mark facing +x → RViz: scan on the walls (the north exterior wall is
absent from the map by design) → supervisor ready → authorize:

```bash
ros2 service call /team13/motion_gate/authorize std_srvs/srv/SetBool "{data: true}"
```

## 6. Named destinations

| Name | Floor mark (from R0) | Notes |
| --- | --- | --- |
| Home | E 300, N 250, facing +E | start / Return Home |
| Hallway | E 375, N 250 | short warm-up mission |
| North Room | E 200, N 380, facing +N | main demo (obstacle on the way) |
| South Room | E 400, N 120, facing −N | second room |

## 7. Run sequence and expected behavior

1. **Warm-up:** Hallway. Expected: straight drive of about 0.75 m, SUCCEEDED.
2. **Main demo:** North Room. Expected: the robot turns in place toward the west (rotation shim),
   then drives about 2.5 m at walking-pace-or-slower (0.06 m/s; in simulation about 70 s) through the
   north doorway, and stops facing north.
3. **Obstacle:** when the robot has turned and is moving west, at **≥ 0.6 m** ahead of it, the
   supervisor places the box at about E 265, N 280 (between the robot and the north doorway,
   leaving the south side of the hallway open). Expected: within about 1–2 s the box appears in
   the RViz costmap, the green plan bends south of it, and the robot passes with clearance (simulation:
   0.19–0.24 m) and continues to North Room.
4. The interface shows **SUCCEEDED**, the distance remaining reaches 0, and history is updated.
5. **Return Home** (optional): pick up the box first, or leave it to show avoidance again.
6. Optional **blocked route** (only if commissioned, step 23): close the north doorway with the
   panel and select North Room. Expected: no path, a short wait, then **FAILED** in the GUI,
   with the robot stopped. Remove the panel afterwards.

Between visitors: Return Home, check placement on the Home mark (re-set the pose in RViz if
needed), and check the battery.

## 8. Backup: digital-twin demonstration (no robot needed)

Use this when the robot, Wi-Fi or commissioning is not ready. It is the validated simulation;
**say clearly that it is the simulation**.

```bash
source /opt/ros/humble/setup.bash && source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true gui:=true rviz:=true \
  map:=$PWD/deployment/src/team13_robot_bringup/maps/office_explored_20261123.yaml
# second terminal: the same mission interface, simulation mode (no motion gate)
PYTHONPATH=$PWD/deployment/src/team13_mission_control python3 -m team13_mission_control.test_panel
# obstacle during the run (third terminal), e.g. after the robot leaves the Hallway:
ros2 run gazebo_ros spawn_entity.py -entity demo_box -x -0.35 -y 0.30 -z 0.25 -file $PWD/worlds/demo_obstacle_box.sdf
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: demo_box}"   # remove it again
```

(`worlds/demo_obstacle_box.sdf` is the same 0.3 × 0.3 × 0.5 m static box used in the recorded
trials; it is not part of the office world or the map.) Recorded evidence for the slides:
[simulation results](../test_results/sim2real_20261123/README.md) and
[final validation figures](../figures/final_validation/README.md).

## 9. Troubleshooting

| Symptom | Likely cause | Action |
| --- | --- | --- |
| GUI: mission REFUSED "motion not authorized" | gate not authorized / fault latched | check `/team13/motion_gate/status` reason; fix; re-authorize |
| Gate fault "stale heartbeat" | GUI closed or Wi-Fi drop | restart the GUI; check Wi-Fi; re-authorize |
| Gate fault "stale scan/odom" | agent/board disconnected | stop; restart the agent and board; repeat preflight |
| Scan rotated relative to the map | wrong initial pose | robot on the Home mark; "2D Pose Estimate" in RViz |
| Robot does not move, GUI ACTIVE | velocity below the drivetrain deadband / gate blocked | check the gate status; stop the demo; do not raise limits live |
| FAILED with no obstacle | doorway built narrower / object in the doorway / poor localization | re-measure; check RViz costmap |
| Laptop sees no topics | VM not bridged, different `ROS_DOMAIN_ID`, Wi-Fi isolation | `network_check.sh`; `ros2 multicast` test |
| Anything unexpected | | **STOP physically first, then diagnose** |

## 10. Safe shutdown

```bash
# laptop: cancel any mission in the GUI, then
ros2 service call /team13/motion_gate/authorize std_srvs/srv/SetBool "{data: false}"
# robot: Ctrl-C navigation launch, Ctrl-C vendor bringup, Ctrl-C agent, then
sudo shutdown -h now        # Pi host; wait for the activity LED to stop, then the power switch
```
