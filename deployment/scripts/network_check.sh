#!/usr/bin/env bash
# Read-only laptop <-> robot ROS 2 communication check. Run on BOTH machines (inside the
# robot container and in the laptop VM). Publishes nothing on navigation or motor topics.
#
#   ./network_check.sh [ROBOT_OR_LAPTOP_IP]
set -uo pipefail
peer=${1:-}
echo "== host $(hostname)  arch $(uname -m)"
echo "ROS_DISTRO=${ROS_DISTRO:-unset}  ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset (0)}  ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-unset}"
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-default (rmw_fastrtps_cpp)}"
[[ "${ROS_LOCALHOST_ONLY:-0}" == 1 ]] && echo "PROBLEM: ROS_LOCALHOST_ONLY=1 blocks network discovery"
echo "== IPv4 addresses"
ip -4 -o addr show 2>/dev/null | awk '{print "  " $2 " " $4}'
if [[ -n "$peer" ]]; then
  echo "== ping $peer"
  ping -c 3 -W 2 "$peer" || echo "PROBLEM: no ICMP reply (VirtualBox NAT? different Wi-Fi? firewall?)"
fi
echo "== ROS graph (5 s)"
timeout 10 ros2 node list --spin-time 5 2>/dev/null | sed 's/^/  /'
for t in /scan /odom /cmd_vel /map /tf /navigate_to_pose/_action/status /team13/motion_gate/status; do
  if timeout 10 ros2 topic list --spin-time 3 2>/dev/null | grep -qx "$t"; then echo "  visible: $t"; else echo "  MISSING: $t"; fi
done
echo "== action servers"
timeout 10 ros2 action list 2>/dev/null | sed 's/^/  /'
cat <<'EOF'
== Multicast test (optional, interactive): on one machine run
     ros2 multicast receive
   and on the other
     ros2 multicast send
   If nothing is received, DDS discovery cannot work: use VirtualBox BRIDGED networking and
   the same Wi-Fi network (see docs/physical_deployment/NETWORKING.md).
EOF
