# Deployment package and transfer to the Raspberry Pi 5

**Status:** prepared and built on the x86 development VM only. **It has not been installed, built
or run on the Raspberry Pi or the physical robot.** Nothing in this procedure flashes firmware,
modifies the vendor container image or vendor workspace, or commands the motors. Steps that
can move the robot are in [`HARDWARE_VALIDATION_GUIDE.md`](HARDWARE_VALIDATION_GUIDE.md).

## 1. What is deployed

Source only. ROS 2 packages are built **on the target**, inside its ROS 2 Humble environment.

```
team13_hardware_deployment_<commit>/
  src/team13_mission_control/      named destinations, mission adapter, CLI, Tk bridge (ament_python)
  src/team13_robot_bringup/        hardware launch, nav2_hardware.yaml, hardware BT, validated map,
                                   motion_gate.py, preflight_check.py, RViz config (ament_cmake)
  scripts/                         package/install/container/network scripts, derive_hardware_params.py
  docs/                            these guides
  MANIFEST.txt                     git commit, versions, SHA-256 of every file
```

`maps/office_explored_20261123.pgm` is byte-identical to the validated 2026-11-23 map (SHA-256
`fc47beba…f799bf`; a package test enforces this). Its YAML differs only in the image filename.

**Do not copy** `build/`, `install/` or `log/` from the VM. They contain x86-64 binaries and
absolute paths and do not work on the ARM64 Pi. The package script uses `git archive`, so it
cannot include them. `install_on_robot.sh` refuses to build if it finds x86 artifacts.

### Dependencies (target)

ROS 2 Humble with Nav2 (`nav2_bringup`, `nav2_amcl`, `nav2_map_server`, `nav2_controller`,
`nav2_planner`, `nav2_navfn_planner`, `nav2_behaviors`, `nav2_bt_navigator`,
`nav2_velocity_smoother`, `nav2_lifecycle_manager`, `nav2_rotation_shim_controller`, `dwb_*`,
`nav2_costmap_2d`), `tf2_ros`, `std_srvs`, Python 3 with PyYAML. NumPy, SciPy and Pillow are
needed only for the offline map check. The vendor container already runs Nav2 for its own
navigation example, but **whether it includes `nav2_rotation_shim_controller` must be checked**
(`./scripts/install_on_robot.sh --check-only`).

Developed with: Ubuntu 22.04 x86-64 VM, ROS 2 Humble, Nav2 1.1.20 (installed `.deb`s), Gazebo
Classic 11.10 (simulation only).

## 2. Create the package (VM)

```bash
cd ~/team13_ws/src/team13_simulation
git status                                    # commit first: only committed files are packaged
deployment/scripts/package_deployment.sh      # -> ~/team13_ws/deploy_out/team13_hardware_deployment_<commit>.tar.gz (+ .sha256)
```

## 3. Robot preparation (common to both methods)

1. Power the robot on a stand with the **wheels off the ground**. Keep it still for 5 s (gyro
   initialization).
2. Find the Pi's IP address: on the Pi desktop (VNC or monitor) run `hostname -I`, or check the
   router's DHCP client list. In the vendor hotspot mode the Pi is `10.42.0.1`.
3. From the laptop VM: `ping <PI_IP>`, then `ssh <PI_USER>@<PI_IP>`. Use the robot's actual
   account. The vendor documents a factory account; confirm which account your robot uses.
4. On the Pi, record the environment before changing anything:
   ```bash
   cat /etc/os-release; uname -m; docker --version; docker images
   cat ~/ros2_humble.sh ~/start_agent_rpi5.sh       # vendor scripts: read, do not edit
   ```

## 4. Method A — Git transfer

On the Pi (host, not inside the container):

```bash
mkdir -p ~/team13_deploy && cd ~/team13_deploy
git clone https://github.com/napr0n/autonomous-indoor-delivery-robot.git repo
git -C repo log --oneline -1                                               # record the deployed commit
ln -sfn ~/team13_deploy/repo/deployment ~/team13_deploy/current             # current = src/ + scripts/
```

Without network access to GitHub, transfer a Git bundle from the laptop instead:

```bash
# laptop
git -C <repo> bundle create ~/team13_deploy.bundle HEAD
scp ~/team13_deploy.bundle <PI_USER>@<PI_IP>:~/team13_deploy/
# Pi
git clone ~/team13_deploy/team13_deploy.bundle ~/team13_deploy/repo
```

**Updates:** `git -C ~/team13_deploy/repo pull` (or check out a specific commit), then rebuild
(§6) and repeat the preflight check. **Rollback:** `git checkout <previous-commit>` and rebuild.
Record the deployed commit in the test log.

## 5. Method B — SCP transfer

```bash
# VM
cd ~/team13_ws/deploy_out
scp team13_hardware_deployment_<commit>.tar.gz team13_hardware_deployment_<commit>.tar.gz.sha256 \
    <PI_USER>@<PI_IP>:~/team13_deploy/
# Pi
cd ~/team13_deploy
sha256sum -c team13_hardware_deployment_<commit>.tar.gz.sha256
tar -xzf team13_hardware_deployment_<commit>.tar.gz
ln -sfn ~/team13_deploy/team13_hardware_deployment_<commit> ~/team13_deploy/current
```

Each version extracts into its own directory; **rollback** = point `current` at the previous
directory (its `install/` is kept beside it).

## 6. Build inside the vendor container (ARM64)

The vendor `~/ros2_humble.sh` starts `yahboomtechnology/ros-humble:4.0.3` with `--rm` and mounts
no workspace, so anything built inside it is lost on exit. Use the provided launcher. It is a copy
of the vendor command plus a bind mount of `~/team13_deploy/current` at `/root/team13_deploy`.
Compare it with your robot's `~/ros2_humble.sh` first (image tag, startup script), and set
`IMAGE=` if they differ. It omits the camera device mount, which navigation does not need.

```bash
# Pi host, terminal 1: vendor micro-ROS agent (vendor procedure, unchanged)
sh ~/start_agent_rpi5.sh            # then switch the robot on / press the board reset button
# Pi host, terminal 2: container with the deployment mounted
~/team13_deploy/current/scripts/ros2_humble_team13.sh ~/team13_deploy/current
# inside the container
source /opt/ros/humble/setup.bash
echo $ROS_DOMAIN_ID                 # must equal the board's ID (vendor default 20)
cd /root/team13_deploy
./scripts/install_on_robot.sh --check-only     # dependencies, architecture, no build
./scripts/install_on_robot.sh                  # colcon build of the two packages only
source install/setup.bash
```

Additional terminals into the same container: `docker ps`, then `docker exec -it <ID> bash`, and
in each one `source /opt/ros/humble/setup.bash && source /root/team13_deploy/install/setup.bash`.

If the vendor drivers must run from the vendor container (where `yahboomcar_bringup` is built),
start them there as Yahboom documents (`ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py`).
Both containers use `--net=host` and the same `ROS_DOMAIN_ID`, so they share one ROS graph.

## 7. Test prerequisites without commanding the motors

Wheels off the ground; vendor agent and bringup running; **no** `allow_motion`:

```bash
ros2 run team13_robot_bringup preflight_check.py --output ~/preflight_drivers.json   # read-only
ros2 launch team13_robot_bringup robot_navigation.launch.py localization_only:=true  # map + AMCL, no Nav2, no gate
ros2 launch team13_robot_bringup robot_navigation.launch.py                          # full stack, allow_motion:=false (default)
ros2 run team13_robot_bringup preflight_check.py --expect-navigation
ros2 topic echo /team13/motion_gate/status --once     # "allow_motion is false"
ros2 run team13_mission_control team13_goto --require-motion-gate Hallway   # must end REJECTED (exit code 3)
```

With `allow_motion` false, the gate replaces every Nav2 velocity command with zero. The
preflight check only subscribes. Neither one replaces the physical E-stop check.

## 8. Startup and shutdown (after commissioning)

```bash
# container on the Pi
ros2 launch team13_robot_bringup robot_navigation.launch.py allow_motion:=true
ros2 service call /team13/motion_gate/authorize std_srvs/srv/SetBool "{data: true}"   # supervisor only
# laptop: RViz + mission GUI (NETWORKING.md)
ros2 launch team13_robot_bringup operator_rviz.launch.py
ros2 run team13_mission_control team13_mission_panel --hardware
```

Shutdown: cancel any mission → `ros2 service call /team13/motion_gate/authorize std_srvs/srv/SetBool "{data: false}"`
→ Ctrl-C the navigation launch → Ctrl-C the vendor bringup → stop the agent → robot power switch.

## 9. Regenerating hardware parameters

`config/nav2_hardware.yaml` is generated from the validated simulation configuration:
`python3 deployment/scripts/derive_hardware_params.py` (or `--check`). Edit the `HARDWARE_CHANGES`
list, not the YAML, so every hardware deviation stays documented and tested. After measurements,
record each change with its measured value and evidence.
