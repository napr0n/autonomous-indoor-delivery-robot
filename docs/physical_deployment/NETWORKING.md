# Laptop-to-robot communication (ROS 2 Humble over Wi-Fi)

**Status:** procedure prepared; not yet tested with the physical robot.

```
Raspberry Pi 5 (robot)                                   Operator laptop
 host: micro-ROS agent container (--net=host)            Windows/macOS/Linux host
 container: vendor bringup + team13 navigation            VirtualBox VM: Ubuntu 22.04, ROS 2 Humble
   map_server, AMCL, Nav2, motion_gate                       RViz (operator_rviz.launch.py)
                     \_________ same Wi-Fi LAN, DDS discovery, same ROS_DOMAIN_ID ____/   mission GUI / adapter
```

Nav2, AMCL and the motion gate run **on the robot**, so control does not depend on Wi-Fi.
The laptop only sends goals and displays data.

## Settings that must match

| Setting | Robot (container) | Laptop (VM) | Notes |
| --- | --- | --- | --- |
| ROS distribution | Humble | Humble | the message definitions must match |
| `ROS_DOMAIN_ID` | the board's ID (vendor default **20**) | same | the board, agent and containers must already agree, or `/YB_Car_Node` is missing |
| `ROS_LOCALHOST_ONLY` | unset or 0 | unset or 0 | 1 blocks all network traffic |
| `RMW_IMPLEMENTATION` | vendor default (check `echo $RMW_IMPLEMENTATION`; empty = Fast DDS) | **the same** | mixing RMWs is not supported for discovery tuning |
| Docker networking | `--net=host` (vendor scripts and `ros2_humble_team13.sh`) | n/a | bridge-mode Docker networking would hide DDS |
| VirtualBox network | n/a | **Bridged Adapter** on the laptop's Wi-Fi interface | NAT blocks incoming DDS traffic and multicast discovery |

Laptop VM setup (once):

1. VirtualBox → VM Settings → Network → Adapter 1: **Attached to: Bridged Adapter**, Name: the
   Wi-Fi interface. Restart the VM; `ip -4 addr` should show an address on the robot's subnet.
2. In `~/.bashrc` (or per terminal): `export ROS_DOMAIN_ID=20` (use the robot's value),
   `export ROS_LOCALHOST_ONLY=0`, `source /opt/ros/humble/setup.bash`,
   `source ~/team13_ws/install/setup.bash`.
3. Build `team13_mission_control` and `team13_robot_bringup` in the laptop workspace for the GUI
   adapter and RViz config. They are the same sources as on the robot.
4. Firewall: allow UDP on the LAN (Ubuntu `ufw` is off by default; check host firewalls too).

Use one access point. Some campus or guest Wi-Fi networks block multicast or isolate clients. For
the Expo, use a dedicated router or the robot's own hotspot (vendor hotspot mode, Pi at
`10.42.0.1`), with the VM bridged to it.

## Verification before sending any goal

```bash
# both machines
~/team13_deploy/current/scripts/network_check.sh <OTHER_MACHINE_IP>    # robot (path from DEPLOYMENT_AND_TRANSFER.md)
deployment/scripts/network_check.sh <ROBOT_IP>                         # laptop (repository checkout)
# laptop
ros2 node list                                  # expect /YB_Car_Node, /amcl, /bt_navigator, /motion_gate ...
ros2 topic hz /scan                             # LiDAR arriving over Wi-Fi (rate comparable to the robot)
ros2 topic echo /team13/motion_gate/status --once
ros2 action list                                # /navigate_to_pose
ros2 run team13_mission_control team13_goto --dry-run "North Room"
```

If `ros2 multicast receive` / `ros2 multicast send` fails between the machines, discovery
cannot work as configured. Fix the network (bridged adapter, same subnet, client isolation off)
before trying anything else. A fallback for networks without multicast is the Fast DDS Discovery
Server (ROS 2 Humble documentation, "Using Fast DDS Discovery Server as discovery protocol").
It must be configured on every participant, including the robot container. It is untested here.

## Communication loss

| Loss | Effect | Detection |
| --- | --- | --- |
| Laptop ↔ robot Wi-Fi drops | Nav2 keeps running onboard; the GUI heartbeat stops reaching the robot | the motion gate latches a **heartbeat fault within 1 s and publishes zero velocity**; re-authorization needed |
| GUI freezes or closes | heartbeat stops (it is tied to the Tk loop) | same as above |
| Nav2 feedback stops reaching the GUI | the adapter cancels (best effort) and reports COMM_LOST after 5 s | GUI state |
| Pi ↔ micro-ROS board link drops | `/scan` and `/odom` go stale | the gate latches a fault and publishes zero, but **if the board itself keeps executing the last command, only the physical E-stop helps**. The board's timeout behavior must be measured |
| Pi crash or power loss | nothing onboard can command a stop | physical E-stop |

Software watchdogs reduce risk; they are **not** an emergency stop.
