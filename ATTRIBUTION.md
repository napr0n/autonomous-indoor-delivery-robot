# Attribution, provenance and licensing status

## Project context

This repository is part of a collaborative **Mechanical Engineering Senior Design** project: an
autonomous indoor delivery robot built on a commercial Yahboom MicroROS Pi5 platform. It
presents my individual work as the team's **Simulation, Digital Twin, and Sim-to-Real Validation
Engineer**: the simulation, autonomy integration, validation experiments and hardware
deployment preparation. Package names such as `team13_simulation` keep the course's team
designation for continuity.

## My work, and how it was produced

I am responsible for the engineering in this repository:

- requirements, architecture and integration decisions;
- configuration and tuning of the third-party stack;
- experiment design;
- diagnosis of failures;
- validation and interpretation of the results.

Much of the implementation code, the analysis and figure scripts, and drafts of the
documentation were generated with AI coding assistants, **OpenAI Codex and Anthropic's Claude
Code**, under my direction, then reviewed and integrated by me.

| Evidence | Operated by |
| --- | --- |
| October 2026 live navigation tests (`docs/test_results/navigation_live_tests_2026-10-27.md`) | me, at the VM desktop |
| November 2026 headless simulation experiments (validation, doorway series, unattended workflow, obstacle trials) | the assistant, under my direction, on my development VM |
| Reproduced RViz views (`docs/figures/final_validation/fig5`–`fig8`) | captured after the run on the saved map; labeled "REPRODUCED" |

The individual test records keep this distinction.

## Teammates' work

Other team members were responsible for other subsystems. Of these, the one that touches this
repository is the **mission-logic and operator interface**: a teammate's Tkinter GUI.

- I integrated that GUI with my `MissionAdapter` in a ROS 2 / Nav2 mode, and tested it live in
  Gazebo (25/25 steps).
- **The teammate's source code, my derived ROS-mode version of it and its screenshots are not
  included in this public repository.** They are the teammate's work, and permission to publish
  them has not been obtained.
- What is included is my own GUI-independent adapter, CLI, Tk bridge and test panel, plus
  [instructions for connecting an external GUI](docs/physical_deployment/MISSION_CONTROL_ADAPTER.md#connecting-an-external-gui).

## Third-party software (not redistributed)

| Component | Use here | License (upstream) |
| --- | --- | --- |
| ROS 2 Humble (rclpy, TF2, RViz2, robot_state_publisher, xacro, …) | middleware and tools | Apache-2.0 / BSD (varies by package) |
| Gazebo Classic 11 and `gazebo_ros_pkgs` | simulation and plugins | Apache-2.0 |
| Nav2 1.1.20 (AMCL, map_server, NavFn, DWB, RotationShimController, BT Navigator, …) | localization, planning and control | Apache-2.0 / BSD / LGPL (varies by package) |
| SLAM Toolbox | mapping | LGPL-2.1 |
| NumPy, SciPy, Matplotlib, Pillow, PyYAML | analysis and figures | BSD-style / PSF-style |

These are installed from the ROS and Ubuntu package repositories. This repository contains
configuration files and launch descriptions that use them, not copies of them.

## Yahboom vendor material (not redistributed)

- The simulation needs the Yahboom `yahboomcar_description` package: the `MicroROS.urdf` file and
  its STL meshes. **It is not included.** Its local manifest declares no license
  (`TODO: License declaration`), and redistribution rights have not been confirmed. Obtain it
  from Yahboom with the robot's software materials ([setup guide](docs/portfolio/SETUP_AND_DEMOS.md#2-obtain-the-yahboom-robot-description)).
- `launch/gazebo_robot.launch.py` reads the vendor URDF and adapts an **in-memory** copy for
  Gazebo; it never writes to the vendor package.
- The hardware documentation describes the vendor software architecture, as inspected locally,
  so it can be used safely. It names vendor files and quotes configuration values (frame names,
  LiDAR limits, default domain ID). It does not reproduce vendor source code.
- Gazebo screenshots and figures show the vendor robot model as rendered in simulation.

## Repository license status

**No open-source license has been applied to this repository yet.** Without a `LICENSE` file,
the default is "all rights reserved": others may view the code on GitHub but have no grant to
reuse it. That is acceptable for a portfolio, and it avoids granting rights that might not be
mine alone to grant.

The package manifests (`package.xml`, `setup.py`) declare `Apache-2.0`, but no license text
has been added, and the licensing decision is still open. Choosing a license requires
confirming that the course and the team place no claim on this code. Vendor material and
teammates' work are not in this repository and would not be covered by any license chosen
here.

## Screenshots and figures

- Figures in `docs/figures/` were generated from saved run data by scripts in this repository.
  Their sources are listed in each folder's README.
- `docs/figures/portfolio/` holds web-sized copies. Plots are re-encoded with a 256-colour
  palette; screenshots are byte-identical copies.
- The development screenshots in `docs/media/` are unmodified originals; their sources are
  listed in [docs/media/README.md](docs/media/README.md).
- No teammate-interface screenshots are included.
