# Setup, demonstrations and tests

Tested on Ubuntu 22.04 (VirtualBox VM) with ROS 2 Humble, Gazebo Classic 11.10 and Nav2 1.1.20.
Run every command in a terminal where ROS is sourced:

```bash
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash        # after the first build
```

## 1. Install dependencies

Install ROS 2 Humble Desktop following the official ROS 2 documentation. Then install:

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-gazebo-ros-pkgs ros-humble-xacro ros-humble-joint-state-publisher \
  ros-humble-robot-state-publisher python3-colcon-common-extensions \
  python3-numpy python3-scipy python3-pil python3-yaml python3-matplotlib python3-pytest
```

`ros-humble-navigation2` includes the RotationShimController used here.

## 2. Obtain the Yahboom robot description

The simulation loads the robot model from Yahboom's `yahboomcar_description` ROS package. It
needs `urdf/MicroROS.urdf` and the STL files in `meshes/`.

- **The package is not included in this repository.** Its license and redistribution terms
  have not been confirmed.
- Get it from Yahboom's software materials for the MicroROS Pi5 robot: the source-code download
  provided with the robot, or Yahboom's official MicroROS-Car-Pi5 resources.
- Copy the `yahboomcar_description` package folder into `~/team13_ws/src/`, next to this
  repository.
- My launch files read the URDF and adapt a copy in memory. They do not modify the vendor files.

This is the one part of the project that cannot be reproduced from this repository alone.

## 3. Build

```bash
mkdir -p ~/team13_ws/src && cd ~/team13_ws/src
git clone https://github.com/napr0n/Senior_Design_Simulation.git team13_simulation
# ~/team13_ws/src/yahboomcar_description must exist (step 2)
cd ~/team13_ws
colcon build --symlink-install
source install/setup.bash
ros2 run team13_simulation validate_navigation.py      # static configuration check
```

## 4. Build the deployment packages (named destinations)

The two packages under `deployment/src` are built in a separate overlay workspace. The main
build does not search inside the simulation package.

```bash
mkdir -p ~/team13_deploy_ws && cd ~/team13_deploy_ws
colcon build --symlink-install --base-paths ~/team13_ws/src/team13_simulation/deployment/src
source install/setup.bash
ros2 run team13_mission_control team13_destinations list
ros2 run team13_mission_control team13_destinations validate   # offline map checks, 4/4 PASS
```

## 5. Unattended workflow (explore → save → AMCL → navigate)

```bash
cd ~/team13_ws/src/team13_simulation
python3 scripts/demo_workflow.py --output ~/team13_ws/demo_run_01 \
  --max-sim-seconds 900 --max-wall-seconds 1800 --max-goals 30 \
  --goal 0.75 0 0 --goal 1.0 -1.3 -1.5707963 --goal 0 0 0
```

The script runs headless. In order, it:

1. starts mapping and explores;
2. saves and audits the map;
3. shuts mapping down;
4. starts a fresh simulation with AMCL;
5. runs the localization check;
6. sends each goal.

Everything is written to the output directory. Use a new directory for each run. On the
development VM the run took about 17 minutes.

## 6. Exploration step by step (with Gazebo and RViz windows)

```bash
# Terminal A: simulation + SLAM Toolbox + Nav2
ros2 launch team13_simulation exploration_mapping.launch.py gui:=true rviz:=true

# Terminal B: frontier explorer (wait until Nav2 reports active)
ros2 run team13_simulation frontier_explorer.py --validated-live-slam \
  --output ~/team13_ws/demo_run_02/exploration --max-goals 30
# to stop early: ros2 service call /exploration/stop std_srvs/srv/Trigger '{}'

# Terminal B, after the explorer exits and the robot has stopped:
ros2 run team13_simulation save_exploration_map.py --output ~/team13_ws/demo_run_02/map
ros2 run team13_simulation evaluate_coverage.py \
  --world ~/team13_ws/src/team13_simulation/worlds/office.world \
  --map ~/team13_ws/demo_run_02/map/office_explored.yaml --alignment 0 0 0
```

Stop terminal A with Ctrl-C before starting navigation. SLAM and AMCL must never run together.

## 7. Saved-map navigation

```bash
cd ~/team13_ws/src/team13_simulation
MAP=$PWD/deployment/src/team13_robot_bringup/maps/office_explored_20261123.yaml   # validated map
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true gui:=true rviz:=true map:=$MAP

# second terminal: localization check, then a goal
ros2 run team13_simulation check_localization.py --map $MAP
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: -1.3}, orientation: {z: -0.7071, w: 0.7071}}}}" --feedback
```

RViz's "Nav2 Goal" tool can be used instead of the action command. The default initial pose
(0, 0, 0) matches a fresh spawn.

## 8. Named destinations

With the navigation launch from step 7 running, and both workspaces sourced:

```bash
ros2 run team13_mission_control team13_goto "North Room"     # prints Nav2 feedback, exit 0 on success
ros2 run team13_mission_control team13_goto --dry-run south  # resolve a name only
ros2 run team13_mission_control team13_mission_panel         # small Tk test panel
```

Destinations are defined in `deployment/src/team13_mission_control/config/destinations.yaml`.
To connect another Tkinter GUI, see
[MISSION_CONTROL_ADAPTER.md](../physical_deployment/MISSION_CONTROL_ADAPTER.md#connecting-an-external-gui).

## 9. Unexpected-obstacle demonstration

Manual version, with the navigation launch from step 7 running:

```bash
ros2 run team13_mission_control team13_goto Hallway
ros2 run team13_mission_control team13_goto "North Room" &
# when the robot heads west from the hallway, drop a box on its route:
ros2 run gazebo_ros spawn_entity.py -entity demo_box \
  -file ~/team13_ws/src/team13_simulation/worlds/demo_obstacle_box.sdf -x -0.35 -y 0.30 -z 0.25
# remove it afterwards
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: demo_box}"
```

Recorded trial, the same procedure used for the results. Each run starts its own headless
simulation, so stop other simulations first:

```bash
cd ~/team13_ws/src/team13_simulation
python3 scripts/obstacle_trial.py --scenario dynamic --output ~/team13_ws/obstacle_trials/C4_dynamic
# scenarios: baseline | static | dynamic | blocked | removal
```

Each trial directory gets a `trial_summary.json` with the outcome, clearance, detection times
and map hashes. The two series scripts used for the published results are in
`docs/test_results/sim2real_20261123/run_series_{1,2}.sh`.

## 10. Tests

These need no simulator:

```bash
cd ~/team13_ws
colcon test --packages-select team13_simulation && colcon test-result --verbose   # 28 tests
cd ~/team13_ws/src/team13_simulation
python3 -m pytest -q deployment/src/team13_mission_control/test                  # 20 tests
python3 -m pytest -q deployment/src/team13_robot_bringup/test                    # 12 tests
python3 deployment/scripts/derive_hardware_params.py --check                     # params in sync
```

Smoke tests of the hardware launch and motion gate use simulated sensor inputs. Run them in an
isolated ROS domain, with no robot on the network:

```bash
ROS_DOMAIN_ID=77 python3 deployment/scripts/gate_smoke_test.py
ROS_DOMAIN_ID=78 python3 deployment/scripts/hw_launch_smoke_test.py   # needs ~/team13_deploy_ws sourced
```

## 11. Raspberry Pi deployment package

```bash
cd ~/team13_ws/src/team13_simulation
deployment/scripts/package_deployment.sh ~/team13_ws/deploy_out
```

The script writes a source archive of the committed `deployment/src`, `deployment/scripts` and
`docs/physical_deployment`, with a manifest and SHA-256 checksums. To transfer it, build it in
the robot's ROS 2 container and check it, see
[DEPLOYMENT_AND_TRANSFER.md](../physical_deployment/DEPLOYMENT_AND_TRANSFER.md). The ARM64 build
and all on-robot steps are untested so far. Follow
[HARDWARE_VALIDATION_GUIDE.md](../physical_deployment/HARDWARE_VALIDATION_GUIDE.md) before any
autonomous motion.

## Notes

- On a VM, run headless (`gui:=false rviz:=false`) for repeatable timing. Pauses longer than
  about 4 s can reset Nav2's lifecycle.
- Raw recordings (rosbags, 10 Hz logs) from the original experiments are not in the repository.
  Curated summaries are in `docs/test_results/`.
