# Hardware validation and commissioning guide

Supervised, step-by-step commissioning of the navigation software on the Yahboom MicroROS Pi5.
**No step in this guide has been performed yet; no physical results exist.** Record actual
measurements in a dated test log (template at the end); do not copy simulation numbers into it.

## Rules for every session

- Two people: an **operator** (keyboard) and a **safety supervisor** whose only job is the
  physical stop. Agree on a "STOP" call.
- Controlled, closed area; cardboard obstacles only, **never people or animals** as obstacles.
  Keep cables, bags and feet outside the office.
- Begin each session with the wheels lifted (robot on a stand) until step 11 passes that day.
- Speed limits are never raised during a session. Change one parameter at a time and log it.
- **Stop immediately** (power switch / E-stop, then investigate) on: unexpected motion, motion
  in the wrong direction, motion while not authorized, contact with a wall or obstacle, smoke or
  smell, loss of the RViz view during motion, or any operator doubt.
- A software cancel, the GUI, or the motion gate is **not** an emergency stop.

**Where each test can run:** **[SIM-DONE]** already performed in simulation (see the
[simulation results](../test_results/sim2real_20261123/README.md)); **[HW]** requires the robot.
Simulation results never substitute for an [HW] acceptance.

## Phase A — Robot and environment (no power to motors required)

### 1. Inspect the physical robot [HW]
- **Objective:** know exactly what hardware and software you are commissioning.
- **Procedure:** photograph all sides; record the board, Pi and LiDAR model and the battery
  voltage; on the Pi: `cat /etc/os-release; uname -m; docker images; cat ~/ros2_humble.sh ~/start_agent_rpi5.sh`.
- **Expected:** MS200 LiDAR on the micro-ROS board, Pi 5, ARM64, the vendor Humble image.
- **Acceptance:** all items recorded; differences from HARDWARE_ARCHITECTURE.md noted.
- **Stop if:** damaged wiring, loose LiDAR, battery swelling.
- **Evidence:** photos, command outputs.

### 2. Measure footprint and LiDAR mounting [HW]
- **Objective:** replace provisional geometry.
- **Procedure:** measure the overall length and width including wheels and protrusions; the
  distance from the rotation centre (midpoint between the wheel axles) to each extreme; LiDAR
  window height above the floor, and its x/y offset from the rotation centre; LiDAR forward
  direction.
- **Expected:** roughly the simulation model (0.166 × 0.160 m body, LiDAR ≈ 0.13–0.15 m high,
  inferred).
- **Acceptance:** each value measured twice and agreeing within 5 mm. If the circumscribed
  radius exceeds 0.13 m, update `robot_radius` (or a footprint polygon) and the LiDAR TF through
  `derive_hardware_params.py` / the launch arguments before motion tests.
- **Evidence:** a measurement table with photos of the tape.

### 3. Recreate the cardboard office [HW]
- **Objective:** a physical match of the saved map.
- **Procedure:** [`office_construction_guide.md`](office_construction_guide.md); wall height ≥ the
  measured LiDAR height + 0.30 m.
- **Acceptance:** every key dimension within the recommended tolerances, diagonals 781 ± 3 cm,
  doorways 100 ± 2 cm.
- **Evidence:** a filled-in dimension table and an overhead photo.

### 4. Verify power and communications [HW]
- **Procedure:** charge the battery; power on; keep still 5 s (gyro); start the agent
  (`sh ~/start_agent_rpi5.sh`); reset the board; in the container: `ros2 node list` shows
  `/YB_Car_Node`.
- **Acceptance:** agent connected, node visible, battery voltage recorded.
- **Stop if:** low-voltage buzzer.

### 5. Establish SSH access [HW]
- **Procedure:** `hostname -I` on the Pi; laptop VM in bridged mode; `ssh <PI_USER>@<PI_IP>`
  ([NETWORKING.md](NETWORKING.md)).
- **Acceptance:** SSH works from the VM; `network_check.sh` on both machines shows the peer.

### 6. Transfer and build the deployment package [HW]
- **Procedure:** [DEPLOYMENT_AND_TRANSFER.md](DEPLOYMENT_AND_TRANSFER.md) (Method A or B); `install_on_robot.sh --check-only`, then build.
- **Acceptance:** build succeeds on aarch64; `MANIFEST.txt` commit recorded; `sha256sum` of the
  map equals `fc47beba99fae01930d82056ce78991b33370893db24dcd4433ec2dd0cf799bf`.

## Phase B — Sensors and frames (wheels lifted, motion NOT authorized)

### 7. Start the vendor hardware drivers [HW]
- **Procedure:** in the vendor container: `ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py`.
- **Acceptance:** `/odom`, `/imu/data` and `/tf` (`odom -> base_footprint`) present.
- **Evidence:** `ros2 node list`, `ros2 topic list -t`.

### 8. Verify LiDAR data [HW]
- **Procedure:** `ros2 run team13_robot_bringup preflight_check.py --output preflight_1.json`;
  `ros2 topic hz /scan`; `ros2 topic info -v /scan` (QoS); in RViz (fixed frame `base_link`) place a
  box 0.5 m directly in front and then to the left.
- **Expected:** about 10 Hz, 360 beams, frame `laser_frame`, range limits as configured.
- **Acceptance:** rate ≥ 5 Hz; the box appears in the correct direction and distance (±3 cm);
  `range_min/max` match `nav2_hardware.yaml` (update them if not).
- **Stop if:** points mirrored or rotated: fix `lidar_yaw` / frame before continuing.

### 9. Verify odometry [HW]
- **Procedure (wheels lifted):** `ros2 topic echo /odom` while turning each wheel by hand. Then,
  **on the floor, after step 11 and step 13 pass**, run the vendor linear (1 m) and angular (360°)
  calibration procedures at their lowest speed, under supervision.
- **Acceptance:** 1 m commanded → 1.00 ± 0.03 m measured; 360° → ±5°; record the scale factors.
- **Evidence:** measurements and calibration parameters.

### 10. Verify TF transforms [HW]
- **Procedure:** `ros2 run tf2_tools view_frames`; preflight check; `ros2 run tf2_ros tf2_echo base_link laser_frame`.
- **Acceptance:** one tree: `odom -> base_footprint -> base_link -> {laser_frame, imu_frame, URDF links}`;
  no frame with two parents; `base_link -> laser_frame` equals the measured mounting (step 2).

### 11. Check motor command direction (supervised, wheels lifted) [HW]
- **Objective:** confirm sign conventions before the robot touches the floor under autonomy.
- **Procedure:** navigation stack **not running**. Supervisor at the power switch.
  `ros2 topic pub --rate 10 --times 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"`, then
  `"{angular: {z: 0.3}}"`.
- **Expected:** all wheels drive "forward" for +x; left wheels backward / right wheels forward
  for +z (counter-clockwise from above); `/odom` agrees in sign.
- **Acceptance:** signs correct; the wheels stop when publishing ends (see step 12).
- **Stop if:** any wheel turns the wrong way. Do not "fix" this in Nav2; investigate the vendor configuration.

### 12. Check communication watchdogs [HW]
- **Objective:** know what the robot does when commands stop.
- **Procedure (wheels lifted):**
  (a) **Firmware:** `ros2 topic pub --rate 10 --times 10 /cmd_vel ... {linear: {x: 0.05}}`, then nothing. Measure
      how long the wheels keep turning after the last message (stopwatch or video).
  (b) **Motion gate:** start `robot_navigation.launch.py allow_motion:=true` with the wheels lifted;
      authorize; send a goal; then, in turn, stop the operator GUI (heartbeat), unplug/stop the
      LiDAR stream (or the agent), and kill `bt_navigator`. Watch `/team13/motion_gate/status` and the wheels.
- **Expected:** (b) the gate latches a fault and publishes zero within ~1 s in each case.
- **Acceptance:** (a) measured and recorded. **If the firmware keeps executing the last command
  indefinitely, autonomous floor operation requires the independent E-stop (step 13) within
  reach at all times. Document this as a residual risk.** (b) wheels stop within 1.5 s in every case.
- **Evidence:** video with a visible clock, gate status logs.

### 13. Verify the independent emergency stop [HW]
- **Objective:** a way to stop the motors that does not depend on software.
- **Known:** the board has a main power switch (cuts the motors and the Pi). Whether a dedicated
  E-stop exists is unknown. **Until a verified independent stop exists, autonomous operation is
  blocked (unresolved prerequisite).**
- **Procedure (wheels lifted, wheels turning under a test command):** activate the stop and time
  until the wheels stop; repeat 3×. Confirm the supervisor can reach it while the robot moves
  (e.g. switch accessible from above, or an inline switch on the battery lead, installed by
  someone qualified and without modifying the control board).
- **Acceptance:** wheels stop within 0.5 s on every trial, independently of ROS.
- **Evidence:** video.

## Phase C — Localization (robot on the floor at Home, motion NOT authorized)

### 14. Load the simulation-generated map [HW]
- **Procedure:** `ros2 launch team13_robot_bringup robot_navigation.launch.py localization_only:=true`.
- **Acceptance:** `/map` 121 × 100 cells at 0.05 m; preflight shows `map -> odom`.

### 15. Establish the initial pose [HW]
- **Procedure:** place the robot centre on the Home mark facing +x (E 300 cm, N 250 cm from R0).
  The launch sets AMCL to (0, 0, 0). If it is placed elsewhere, use RViz "2D Pose Estimate".
- **Acceptance:** placement within ±2 cm and ±3°.

### 16. Check LiDAR-to-map alignment in RViz [HW]
- **Procedure (laptop):** `ros2 launch team13_robot_bringup operator_rviz.launch.py`; inspect
  `/scan` against the map at Home, then carry the robot (power on, motion not authorized) to
  Hallway, North Room and South Room marks and repeat.
- **Expected:** scan points on map walls. **The north exterior wall is not in the saved map**, so
  scan points there will lie just beyond the map edge (expected; see HARDWARE_ARCHITECTURE.md §5).
- **Acceptance:** walls coincide within ≈ 1 map cell (5 cm) everywhere else; no doubled walls.
- **Stop if:** systematic offset/rotation, which means a construction or LiDAR TF error. Fix the
  physical build or the TF, never the map.
- **Evidence:** RViz screenshots at each mark (label them hardware).

### 17. Evaluate localization stability [HW]
- **Procedure:** robot still at Home 2 min: record `/amcl_pose`. Then carry it slowly along the route
  to North Room and back. Compare AMCL with tape-measured positions at the marks.
- **Acceptance (recommended):** stationary drift < 2 cm; position at the marks within 5 cm and
  5°; covariance does not grow without bound. (The simulation's 0.051 m was against simulated
  ground truth. It is not a hardware criterion.)

## Phase D — Supervised motion

### 18. Explicitly authorize supervised low-speed motion [HW]
- **Prerequisites:** steps 1–17 passed and logged, **including step 13**. The supervisor's
  approval is written in the log.
- **Procedure:** `ros2 launch team13_robot_bringup robot_navigation.launch.py allow_motion:=true`;
  preflight `--expect-navigation`; start the GUI / panel in hardware mode (heartbeat);
  `ros2 service call /team13/motion_gate/authorize std_srvs/srv/SetBool "{data: true}"`.
- **Acceptance:** gate status `motion_permitted: true`, Nav2 limits 0.06 m/s and 0.35 rad/s, gate
  clamp 0.10 m/s and 0.40 rad/s.

### 19. Navigate to a nearby named destination [HW]
- **Procedure:** from Home, `team13_goto --require-motion-gate --heartbeat Hallway` (0.75 m).
- **Expected:** the robot drives straight about 0.75 m and stops.
- **Measurements:** duration, final position (tape) vs (0.75, 0), AMCL vs tape, recoveries, any
  oscillation or stall (deadband).
- **Acceptance:** SUCCEEDED; tape-measured error ≤ 0.15 m; no contact; no stall > 5 s.
- **Stop if:** it heads anywhere other than +x, or does not stop.

### 20. Navigate to North Room and South Room [HW]
- **Procedure:** Home → North Room → Home → South Room → Home, one mission at a time (sim
  reference: Hallway → North Room took 67–73 s with 0 recoveries).
- **Measurements:** as in step 19, plus minimum doorway clearance (video from above).
- **Acceptance:** 3 consecutive successes per room without contact; final error ≤ 0.15 m.
- **Stop if:** it touches a door jamb, which means the footprint or inflation is wrong.

## Phase E — Unexpected obstacles (the Expo scenario)

Obstacle: a cardboard box about 0.30 × 0.30 m, taller than the LiDAR plane + 0.3 m, **not in the
map**. Reference position (as in simulation): centre E 265 cm, N 280 cm (world −0.35, +0.30),
on the Hallway → North Room route. The south detour remains open.

### 21. Unexpected stationary obstacle [HW] (sim: [SIM-DONE] B1/B2)
- **Procedure:** place the box with the robot at Hallway; wait 5 s; send North Room.
- **Expected:** box marked in the local/global costmaps; the plan routes south of the box and
  through the north doorway.
- **Measurements:** success, duration, minimum clearance to the box (video/tape), recoveries.
- **Acceptance:** SUCCEEDED, no contact, clearance ≥ 0.10 m.

### 22. Obstacle introduced during navigation [HW] (sim: [SIM-DONE] C1/C2)
- **Procedure:** send North Room from Hallway; when the robot has **turned and is ≥ 0.6 m from the
  obstacle position**, the supervisor places the box gently (long reach, not in the robot's path
  at < 0.5 m).
- **Acceptance:** replans around it, SUCCEEDED, no contact.

### 23. Fully blocked route [HW] (sim: [SIM-DONE] D1)
- **Procedure:** close the north doorway with a panel (100 cm wide); send North Room.
- **Expected (hardware BT):** no path, costmap clearing and waits, then **FAILED** (Nav2
  aborted), reported by the GUI. No forcing through the panel; no spin/back-up recoveries.
- **Acceptance:** robot does not touch the panel; mission ends FAILED within the recorded time;
  robot stationary afterwards.

### 24. Obstacle removal [HW] (sim: [SIM-DONE] E1)
- **Procedure:** box seen in the costmap; remove it; observe the costmap clear (rays pass through
  the free space); send North Room.
- **Acceptance:** cells clear within about 10 s of a clear view; route returns to the direct path.

## Phase F — Interface and shutdown

### 25. Verify the human interface [HW, needs the operator GUI]
- **Procedure:** in ROS 2 mode: select each room; Cancel; Pause/Resume (cancel + resend);
  Return Home during a mission; close the GUI during a mission (heartbeat stop); start a second
  mission while one is active (must be refused).
- **Acceptance:** displayed state, distance and ETA come from Nav2; every case behaves as in
  [MISSION_CONTROL_ADAPTER.md](MISSION_CONTROL_ADAPTER.md); closing the GUI stops the robot within 1.5 s.

### 26. Perform safe shutdown [HW]
- **Procedure:** cancel missions → deauthorize the gate → Ctrl-C navigation → Ctrl-C vendor bringup →
  stop the agent → `sudo shutdown -h now` on the Pi → wait for the green LED to stop → power switch.
- **Acceptance:** no motion during shutdown; SD card cleanly unmounted.

## Test log template

```
Date / time / location:            Operator:            Supervisor:
Deployed commit (MANIFEST.txt):    Battery V start/end:  Firmware/agent version:
Step | Result PASS/FAIL | Measurements | Evidence files | Notes / parameter changes
```
