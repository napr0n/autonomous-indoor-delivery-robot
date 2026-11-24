# Selected visual evidence

Eight unchanged development screenshots (PNG), selected from 21 taken during development.
Capture dates/times below come from original filenames; timezone and capture
clock accuracy have not been independently verified. I associate
the later navigation sequence with NAV-002. No exact capture-time Git revision
or coordinate readout is embedded in these screenshots.

| ID | Repository image | Original filename | Visible evidence and limits |
| --- | --- | --- | --- |
| V01 | [Gazebo robot](gazebo_robot_obstacle_world_2026-10-13.png) | Screenshot from 2026-10-13 12-13-54.png | Yahboom model in Gazebo with an obstacle and advancing-session timing fields. A still image does not independently prove motion or odometry accuracy. |
| V02 | [LiDAR wall and obstacle](rviz_lidar_wall_obstacle_2026-10-13.png) | Screenshot from 2026-10-13 12-32-06.png | RViz `/scan`, LaserScan status OK, a long straight return and an L-shaped obstacle return. Does not prove scan frequency or calibrated range accuracy. |
| V03 | [Office overview](gazebo_office_overview_2026-10-13.png) | Screenshot from 2026-10-13 14-12-30.png | Gazebo office walls, partitions, openings, furniture and robot. Dimensions come from the world configuration, not measurement of this image. |
| V04 | [Early mapping view](slam_mapping_early_2026-10-13.png) | Screenshot from 2026-10-13 14-29-17.png | Mapping RViz configuration, occupancy grid, robot and `/scan` overlay with LaserScan status OK. A snapshot of mapping output, not a performance measurement. |
| V05 | [Later mapping view](slam_mapping_later_2026-10-13.png) | Screenshot from 2026-10-13 14-32-02.png | Expanded mapped hallway/room portions with manual teleop terminal visible. Alongside V04 supports the mapping development record; does not independently prove successful file export. |
| V06 | [Navigation/localization view](nav2_localization_costmaps_2026-10-27.png) | Screenshot from 2026-10-27 13-15-36.png | RViz Global Status OK, navigation/localization active, map and colored scan/costmap overlays. Feedback is unknown here; this is not a goal-completion image or independent localization-accuracy test. |
| V07 | [Navigation active](nav2_goal_active_2026-10-27.png) | Screenshot from 2026-10-27 13-30-14.png | Navigation/localization active, feedback active, distance remaining 0.24 m, time taken 6 s, recoveries 0. No target coordinates or test ID are shown. |
| V08 | [Navigation reached](nav2_goal_reached_2026-10-27.png) | Screenshot from 2026-10-27 13-30-35.png | Navigation/localization active, feedback reached, distance remaining 0.00 m, recoveries 0. Does not display final pose, target coordinates or terminal action result. |

V07 and V08 form a chronological active/reached UI sequence. The operator's
association with NAV-002 is documented in the [live-test report](../test_results/navigation_live_tests_2026-10-27.md);
image contents alone cannot establish that test identity. Neutral filenames and
captions avoid assigning an unsupported numeric goal to an image. A separate
13:22:14 reached screenshot was reviewed but omitted because it adds a similar
UI state without coordinates/test identification; it is not labeled NAV-001.

## Provenance

Each selected image was visually reviewed before copying. No visible passwords,
API keys, access tokens, private messages or private account documents were
found. Some images show the local username `ronaldo`, workstation hostname and
workspace paths in window titles/terminal prompts. These incidental identifiers
remain visible because the copies are unmodified. Screenshots containing browser
account/source-download context or unrelated crash dialogs were not selected.
No redactions, crops, annotations or generated imagery were introduced.

Image integrity hashes are in [SHA256SUMS](SHA256SUMS). Verify the repository
copies with `sha256sum -c SHA256SUMS` from this directory. This records
integrity, not cryptographic proof of original capture time or test identity.

Screenshots show third-party tools and the vendor robot rendering; they do not
bundle vendor URDF/mesh source. See [ATTRIBUTION.md](../../ATTRIBUTION.md).

## Evidence still needed

- Per-test terminal/action output that includes target, final stamped estimated
  pose, SUCCEEDED result and test ID for both NAV-001 and NAV-002.
- Synchronized Gazebo ground-truth and estimated poses, including frame alignment.
- A video or time-stamped sequence showing actual robot motion, with test IDs.
- Lifecycle/TF/topic evidence and explicitly identified global/local costmaps.
- Map-export/standalone-reload logs and exact capture-time revision/configuration.

Do not recreate historical evidence. Add these artifacts during future tests,
with date, operator, test ID, revision, world, frame, clock and limitations.
