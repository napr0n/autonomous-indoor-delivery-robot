# Physical deployment (sim-to-real integration)

Started 2026-11-23 from the validated digital-twin configuration. I prepared the transfer of the validated navigation architecture to the
physical Yahboom MicroROS Pi5 and its integration with a named-destination mission interface.

| Document | Purpose |
| --- | --- |
| [DEPLOYMENT_HANDOFF.md](DEPLOYMENT_HANDOFF.md) | **start here**: handoff state, archive, Gazebo demo commands, deliverable paths, remaining commissioning requirements |
| [office_construction_drawing.pdf](office_construction_drawing.pdf) / [.png](office_construction_drawing.png) / [office_dimensions.csv](office_dimensions.csv) | dimensioned cardboard office generated from `worlds/office.world` |
| [office_construction_guide.md](office_construction_guide.md) | how to build it; scan-plane height; tolerances |
| [HARDWARE_ARCHITECTURE.md](HARDWARE_ARCHITECTURE.md) | vendor software and ROS interfaces (confirmed vs to inspect), reuse analysis, calibration list |
| [MISSION_CONTROL_ADAPTER.md](MISSION_CONTROL_ADAPTER.md) | named destinations, CLI, mission state machine, GUI integration procedure |
| [DEPLOYMENT_AND_TRANSFER.md](DEPLOYMENT_AND_TRANSFER.md) | source package, Git and SCP transfer, Docker/ARM64 build, rollback |
| [NETWORKING.md](NETWORKING.md) | laptop VM ↔ robot ROS 2 communication |
| [HARDWARE_VALIDATION_GUIDE.md](HARDWARE_VALIDATION_GUIDE.md) | supervised 26-step commissioning procedure |
| [EXPO_DEMONSTRATION_GUIDE.md](EXPO_DEMONSTRATION_GUIDE.md) | Expo run sheet, with the digital-twin backup |
| [../test_results/sim2real_20261123/](../test_results/sim2real_20261123/README.md) | unexpected-obstacle simulation results |

Software: `deployment/src/team13_mission_control` (adapter, destinations, CLI) and
`deployment/src/team13_robot_bringup` (hardware launch, parameters, motion gate, preflight).

## Readiness (2026-11-23)

| Component | State |
| --- | --- |
| Construction drawing, dimension table, guide | complete (generated from the world SDF) |
| Named destinations (YAML, CLI, static checks) | implemented and verified in simulation |
| Mission-control adapter (state machine, Nav2 action client, Tk bridge) | implemented; unit-tested; used for every simulation trial; not hardware-tested |
| Unexpected-obstacle avoidance (static, dynamic, blocked, removal) | verified in simulation (Gazebo) |
| Operator GUI integration | the adapter, Tk bridge, CLI and test panel are included; a teammate's GUI was integrated in ROS 2 mode and tested in simulation (not included here; [connecting an external GUI](MISSION_CONTROL_ADAPTER.md#connecting-an-external-gui)) |
| Hardware launch, parameters, motion gate, preflight | implemented; built and unit-tested on x86; **not hardware-tested** |
| Deployment package and transfer procedure | implemented; archive built and compiled on x86; **not yet built on the Pi (ARM64)** |
| Footprint, LiDAR pose/height, odometry, speed limits, deadband, firmware `/cmd_vel` timeout | **requires physical measurement / calibration** |
| Independent emergency stop | **unresolved deployment prerequisite** (none verified) |
| Physical navigation and obstacle avoidance | **not performed**; requires commissioning |
