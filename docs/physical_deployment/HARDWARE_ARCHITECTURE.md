# Physical robot architecture and sim-to-real reuse analysis

Robot: Yahboom MicroROS Pi5 (Raspberry Pi 5 + Yahboom ESP32-S3 micro-ROS control board +
MS200 LiDAR). Analysis date 2026-11-23. **No physical robot was available for this work; nothing
here has been verified on hardware.**

Sources inspected locally (not redistributed in this repository):

- Vendor source archive "18. Summary of program source code" (`yahboomcar_ws/src/*`,
  `start_agent_rpi5.sh`, `ros2_humble.sh`, `config_robot.py`).
- Vendor course PDFs, `~/MicroROS-Car-Pi5` (clone of `github.com/YahboomTechnology/MicroROS-Car-Pi5`).
- `~/team13_ws/src/yahboomcar_description` (vendor URDF used by the digital twin).

Evidence levels used below: **[source]** read in vendor source code; **[doc]** stated in a vendor
PDF; **[inferred]** reasoned from source/docs and still unverified; **[inspect]** must be checked on
the physical robot.

## 1. Vendor software architecture

```
 MS200 LiDAR --UART--> ESP32-S3 micro-ROS board (factory firmware, IMU, 4 encoder motors)
                         | USB serial /dev/ttyUSB0 @ 921600   (or Wi-Fi UDP 8090, commented out)
                         v
 Raspberry Pi 5 host:  docker microros/micro-ros-agent:humble  (start_agent_rpi5.sh, --net=host)
                         | DDS, ROS_DOMAIN_ID (board default 20)
                         v
 docker yahboomtechnology/ros-humble:4.0.3 (ros2_humble.sh, --net=host, --rm)
   yahboomcar_bringup_launch.py: IMU filter -> /imu/data ; robot_localization EKF
       (/odom_raw + /imu/data -> /odom, TF odom->base_footprint) ; robot description
       (robot_state_publisher, joint_state_publisher, static base_footprint->base_link z 0.05)
       ; static base_link->imu_frame
   yahboomcar_nav navigation_dwb_launch.py: nav2_bringup + static base_link->laser_frame
```

| Item | Finding | Evidence |
| --- | --- | --- |
| ROS 2 distribution | Humble | [source] Docker image `yahboomtechnology/ros-humble:4.0.3`, `microros/micro-ros-agent:humble` |
| Container startup | `~/ros2_humble.sh` runs `docker run -it --rm --privileged --net=host ... /bin/bash /root/1.sh` | [source] |
| Workspace persistence | the vendor container uses `--rm` and mounts no workspace, so files built inside are lost on exit | [source]; this is why `deployment/scripts/ros2_humble_team13.sh` adds a bind mount |
| `/root/1.sh` contents | unknown | [inspect] |
| micro-ROS agent | `docker run ... microros/micro-ros-agent:humble serial --dev /dev/ttyUSB0 -b 921600` | [source] `start_agent_rpi5.sh` |
| Board configuration | `config_robot.py` over serial (115200): Wi-Fi, agent IP/port, car type, ROS_DOMAIN_ID, namespace, motor PID, IMU yaw PID | [source]; ROS_DOMAIN_ID 20 by default [doc] |
| Host OS on the Pi | not stated in the inspected material | [inspect] `cat /etc/os-release`, `uname -m` |
| ARM64 | Raspberry Pi 5 is 64-bit ARM; the container image architecture must be checked | [inferred]; [inspect] `docker image inspect --format '{{.Architecture}}' <image>` |
| LiDAR driver | runs **in the ESP32 firmware**, not on the Pi; the board publishes `/scan` through micro-ROS | [doc] "Robot information release"; [source/doc] micro-ROS LiDAR sample |
| Motor control / encoders | ESP32 board (4 × 310 encoder motors, PID in firmware); subscribes `/cmd_vel` | [doc] |
| IMU | 6-axis IMU on the board; publishes `/imu` | [doc] |
| Odometry | board publishes `/odom_raw`; EKF fuses `/odom_raw` + `/imu/data` and publishes `/odom` and TF `odom -> base_footprint` | [source] `robot_localization/params/ekf.yaml`, `ekf.launch.py` |
| IMU filter | vendor launch source includes `imu_complementary_filter`; the vendor PDF shows `imu_filter_madgwick` | [source] vs [doc], so check which one runs ([inspect]) |
| Robot description | `yahboomcar_description/urdf/MicroROS.urdf` via robot_state_publisher; static `base_footprint -> base_link` (0, 0, 0.05) | [source] |
| Vendor Nav2 | Nav2 runs **on the Pi** in the container (`navigation_dwb_launch.py`); the vendor recommends RViz on a separate computer because RViz on the Pi is slow | [source]/[doc] |
| SSH | Pi reachable on the network; factory hotspot mode with the Pi at 10.42.0.1 and VNC described | [doc]; username/password: use the robot's actual credentials ([inspect]) |
| Gyroscope start-up | keep the robot still ~5 s after power-on for gyro initialization, or the pose drifts | [doc] "Precautions for Radar Mapping and Navigation" |

## 2. ROS interfaces of the physical robot

| Interface | Type | Frame / details | Publisher | Evidence | Still to inspect |
| --- | --- | --- | --- | --- | --- |
| `/scan` | sensor_msgs/LaserScan | `laser_frame`; sample firmware: −180…180°, 1° step (360 beams), 0.12–8.0 m | `/YB_Car_Node` (micro-ROS board) | [doc] node info; [source/doc] sample firmware | factory-firmware frame, range limits, rate, QoS (`ros2 topic info -v /scan`), beam direction/zero angle |
| `/odom_raw` | nav_msgs/Odometry | wheel odometry | board | [doc] | frames, rate, covariance, QoS |
| `/imu` | sensor_msgs/Imu | board IMU | board | [doc] | frame id, rate |
| `/imu/data` | sensor_msgs/Imu | filtered | IMU filter node | [source] | which filter |
| `/odom` | nav_msgs/Odometry | `odom -> base_footprint` | `ekf_filter_node` | [source] | rate, frames |
| `/cmd_vel` | geometry_msgs/Twist | linear.x, angular.z | subscribed by board | [doc] | **behavior when commands stop (timeout?)**, deadband, max speed |
| `/tf` | | `odom -> base_footprint` (EKF), `map -> odom` (AMCL) | | [source] | no duplicate publisher of `odom -> base_footprint` (vendor `base_node` also can, but is not in the bringup launch) |
| `/tf_static` | | `base_footprint -> base_link` (z 0.05), `base_link -> imu_frame`, URDF links incl. `radar_Link`; **`base_link -> laser_frame` is only published by the vendor navigation launch**, which this deployment does not use, so `robot_navigation.launch.py` publishes it | | [source] | that the published offset matches the real LiDAR |
| `/robot_description` | std_msgs/String | MicroROS.urdf | robot_state_publisher | [source] | |
| `/beep`, `/servo_s1`, `/servo_s2` | UInt16 / Int32 | buzzer, camera gimbal | board subscribes | [doc] | not used |
| Namespace | none by default | board `ROS_NAMESPACE` can be set | | [source] | confirm empty |

The vendor documents two LiDAR mounting heights: the URDF has `radar_Joint` z = 0.0789 m above
`base_link`, while the vendor navigation launch uses `base_link -> laser_frame` (−0.0046, 0, 0.0941). Planar
navigation only needs x, y and yaw to be right, but the **height decides where cardboard must
intercept the beam** (construction guide §5). Measure it.

## 3. Reuse of the validated digital twin

| Component | Reusable on hardware? | Notes |
| --- | --- | --- |
| Saved map `office_explored` (2026-11-23) | **Yes, unchanged** (byte-identical copy in `team13_robot_bringup/maps`) | the physical office must match the world; the map lacks the north exterior wall (see §5) |
| map_server + AMCL (likelihood field, differential model) | Yes | base frame → `base_footprint`; LiDAR range limits provisional |
| Nav2 NavFn planner, DWB in RotationShim, `forward_prune_distance 0.5`, `bt_server_timeout 100 ms` | Yes, as validated | same controller; gains and limits provisional on real dynamics |
| Costmaps: static + obstacle (LiDAR marking/clearing) + inflation | Yes | `sensor_frame` now taken from the scan header |
| Default replanning BT (1 Hz) | Partly | hardware tree keeps replanning; **Spin/BackUp removed** until reviewed |
| Named destinations, mission adapter, CLI | Yes | same map frame |
| Gazebo world, diff-drive plugin, spawn, `use_sim_time` | **Simulation only** | |
| `check_localization.py` (AMCL vs simulator truth), coverage evaluation, `demo_workflow.py`, `obstacle_trial.py` clearance/contact | **Simulation only** (use simulator ground truth) | hardware uses scan-to-map alignment and tape-measured positions instead |
| Frontier explorer / SLAM | Not needed | the map comes from simulation |
| Vendor drivers, firmware, EKF, description | **Vendor-owned, unchanged** | started with the vendor procedure |

## 4. Parameters requiring measurement or calibration

All hardware values in `config/nav2_hardware.yaml` that are not vendor-confirmed are
**provisional** (simulation values or vendor defaults):

| Parameter | Current value | Source | How to establish |
| --- | --- | --- | --- |
| Footprint (`robot_radius`) | 0.13 m (+0.01 padding) | sim model from vendor CAD (0.166 × 0.160 m) | measure the outline incl. wheels, LiDAR, camera mount, cables; use a polygon if it is not near-circular |
| Robot dimensions / wheel radius / wheel separation | URDF: wheel ⌀ 0.048 m, track 0.135 m | vendor URDF | measure; check odometry scale (vendor linear/angular calibration tools) |
| LiDAR pose (x, y, z, yaw) | (−0.0046, 0, 0.0941, 0) | vendor navigation launch | measure; check that an object in front appears in front in RViz |
| LiDAR range limits | 0.12–8.0 m | vendor sample firmware | read `range_min/range_max` from `/scan` |
| Odometry accuracy | unknown | | 1 m straight and 360° rotation tests (vendor calibration procedure) |
| Max linear / angular velocity | 0.06 m/s / 0.35 rad/s (Nav2), gate clamp 0.10 / 0.40 | sim-validated conservative values | keep for first runs; raise only after supervised tests |
| Acceleration / deceleration | 0.08 m/s², 0.3 rad/s² | sim | check for wheel slip and jerk |
| Minimum controllable velocity / turning deadband | unknown (sim drivetrain: rotation deadband observed) | | step tests with wheels lifted, then on the floor; if 0.06 m/s or the shim's 0.35 rad/s is below the deadband, the robot will stall |
| Goal tolerance | 0.12 m / 0.2 rad | sim | measure final error with tape |
| Obstacle clearance (inflation) | 0.22 m, scaling 8.0 | sim | check doorway behavior and real clearance |
| `/cmd_vel` timeout in firmware | unknown | | wheels lifted: publish one small command, stop publishing, observe (§HARDWARE_VALIDATION_GUIDE step 12) |
| Communication latency | unknown | | `ros2 topic delay`, `ros2 topic hz` on robot and laptop |

## 5. Known limitations carried from simulation

- The saved map's top edge (y = 2.50 m) coincides with the north wall's inside face, so **the
  north exterior wall is not in the map** (the south, east and west walls are). In simulation this
  lowered scan-to-map agreement in the north room (0.67–0.89 after North Room arrivals vs 1.00 at
  Home) while AMCL stayed within 0.044 m of truth. The physical north wall must still be built (it bounds the room and is seen by
  the live obstacle layer). The map was not modified.
- Goal-orientation oscillation at 0.12 m tolerance when the goal yaw opposes the arrival
  direction (simulation residual). The named destinations face the arrival direction.

## 6. Onboard vs laptop split

The proposed split is practical: Nav2 and AMCL on the Pi 5, GUI and RViz on the laptop. Yahboom's
own Nav2 example runs Nav2 on the Pi and recommends RViz on another computer [doc]. The map is
small (121 × 100 cells) and the controller runs at 10 Hz. Keeping localization, planning, control and
the motion gate on the robot means a Wi-Fi drop cannot interrupt the control loop. It only
removes the operator view, and the gate's operator-heartbeat check then stops the robot. CPU load
on the Pi must still be measured (`top` during navigation) [inspect].
