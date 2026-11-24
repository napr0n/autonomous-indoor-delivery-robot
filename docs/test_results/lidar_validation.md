# LiDAR validation

## Evidence source and status

These results were measured during development and recorded on 2026-10-13. The raw
terminal transcript, robot pose, real-time factor and software revision were not kept.

`/scan` publication, obstacle detection through finite range measurements, and scan
visualization in RViz were confirmed.

## Configured specifications

| Property | Configured value |
| --- | --- |
| Update frequency | 10 Hz in simulation time |
| Horizontal field of view | 360 degrees, -pi to +pi |
| Horizontal samples | 360, interpolation resolution 1 |
| Vertical samples | 1 at zero elevation |
| Range limits | 0.10 to 12.0 m |
| Range resolution setting | 0.01 m |
| Added noise | None |
| Plugin | `libgazebo_ros_ray_sensor.so`, CPU ray |
| Topic / message type | `/scan` / `sensor_msgs/msg/LaserScan` |
| Coordinate frame | `radar_Link` |

These settings are provisional simulation choices, not verified physical Yahboom
LiDAR specifications. The inclusive angle endpoints yield about 1.003 degrees
between samples. A range-resolution setting is not a measured accuracy claim.

## Measured results

| Measurement | Result |
| --- | --- |
| Average message frequency | 9.965 Hz |
| Minimum message interval | 0.090 s |
| Maximum message interval | 0.114 s |
| Interval standard deviation | 0.00504 s |
| Measurement window | 64 messages |
| Topic | `/scan` |
| Obstacle detection | Confirmed by finite range measurements |
| RViz visualization | Confirmed |

The frequency is close to the configured rate for this reported window. The
clock basis was not supplied; do not equate ROS reception timing with simulation
update timing without recording the tool's clock and Gazebo real-time factor.
No range-accuracy error, FPS under LiDAR load, long-duration stability, or
physical-sensor equivalence was measured in the supplied evidence.

## Repeat procedure

1. Build and source the workspace as described in the main README.
2. Launch `gazebo_robot.launch.py` with `lidar_test.world`; keep the robot stationary.
3. Record the date, operator, Git revision, software versions, world, robot pose,
   and real-time factor. Record whether timing uses wall or simulation time.
4. In a sourced terminal run:

```bash
ros2 topic info /scan --verbose
ros2 topic echo /scan sensor_msgs/msg/LaserScan --once --qos-reliability best_effort --qos-durability volatile
ros2 topic hz /scan --window 64
ros2 run tf2_ros tf2_echo base_link radar_Link
rviz2 -d "$(ros2 pkg prefix --share team13_simulation)/rviz/lidar_test.rviz" --ros-args -p use_sim_time:=true
```

5. Save the actual rate output, noting the reported window. Check frame, limits,
   and range count; capture RViz with the wall/box returns and an explanatory caption.
6. At the nominal starting pose, the geometric expectations are about 2.0 m
   forward to the wall and 1.25 m left to the box. These are expected values from
   geometry, not measured results supplied by the team. Compare real observations
   and note settling, tilt, or robot movement.
7. Append a dated result; do not replace the historical record or invent logs.

## Subsequently curated visual evidence

The [October 13 RViz image](../media/rviz_lidar_wall_obstacle_2026-10-13.png)
shows `/scan`, LaserScan status OK and wall/obstacle-shaped returns. It supports
scan visualization, not the numerical frequency or independent range accuracy.
See [media provenance and privacy review](../media/README.md).
