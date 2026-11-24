#!/usr/bin/env bash
# Build the deployment packages INSIDE the robot's ROS 2 Humble environment (the Yahboom
# Docker container), in a separate workspace. Does not touch the vendor workspace, firmware,
# or system configuration, and never commands the motors.
#
#   ./scripts/install_on_robot.sh [--workspace DIR] [--check-only] [--install-deps]
#
#   --workspace DIR   overlay workspace (default: the directory that contains this package's
#                     src/, i.e. the extracted deployment directory)
#   --check-only      report missing dependencies and exit; build nothing
#   --install-deps    run rosdep install for missing dependencies (uses apt; asks for confirmation)
set -euo pipefail

here=$(cd "$(dirname "$0")/.." && pwd)
ws=$here
check_only=0
install_deps=0
while [[ $# -gt 0 ]]; do
  case $1 in
    --workspace) ws=$2; shift 2 ;;
    --check-only) check_only=1; shift ;;
    --install-deps) install_deps=1; shift ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done

fail=0
say() { printf '%-6s %s\n' "$1" "$2"; }
[[ "${ROS_DISTRO:-}" == humble ]] && say PASS "ROS_DISTRO=humble" || { say FAIL "ROS_DISTRO='${ROS_DISTRO:-}' (source /opt/ros/humble/setup.bash inside the container)"; fail=1; }
say INFO "architecture $(uname -m) (aarch64 expected on the Raspberry Pi 5)"
say INFO "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset} (vendor default 20)"
[[ -d "$ws/src/team13_robot_bringup" && -d "$ws/src/team13_mission_control" ]] \
  && say PASS "sources in $ws/src" || { say FAIL "expected $ws/src/team13_robot_bringup and team13_mission_control"; fail=1; }
for d in build install log; do
  if [[ -d "$ws/$d" ]] && grep -rqs "x86_64" "$ws/$d" 2>/dev/null && [[ $(uname -m) != x86_64 ]]; then
    say FAIL "$ws/$d contains x86_64 artifacts copied from another machine; delete $ws/$d and rebuild"; fail=1
  fi
done

missing=()
for pkg in nav2_bringup nav2_amcl nav2_map_server nav2_controller nav2_planner nav2_navfn_planner \
           nav2_behaviors nav2_bt_navigator nav2_velocity_smoother nav2_lifecycle_manager \
           nav2_rotation_shim_controller dwb_core dwb_critics nav2_costmap_2d nav2_msgs tf2_ros std_srvs; do
  if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then say PASS "$pkg"; else say MISS "$pkg"; missing+=("$pkg"); fi
done
for mod in yaml numpy scipy PIL; do
  if python3 -c "import $mod" 2>/dev/null; then say PASS "python3 $mod"; else say MISS "python3 $mod (offline map check only)"; fi
done
command -v colcon >/dev/null && say PASS colcon || { say FAIL "colcon not found"; fail=1; }

if [[ ${#missing[@]} -gt 0 ]]; then
  echo "Missing ROS packages: ${missing[*]}"
  if [[ $install_deps -eq 1 ]]; then
    read -r -p "Run 'rosdep install' (apt) for the deployment packages? [y/N] " answer
    [[ $answer == [yY] ]] && rosdep install --from-paths "$ws/src" --ignore-src -r -y
  else
    echo "Re-run with --install-deps, or: rosdep install --from-paths $ws/src --ignore-src -r"
    fail=1
  fi
fi
[[ $check_only -eq 1 ]] && exit $fail
[[ $fail -eq 0 ]] || { echo "Fix the failures above before building."; exit 1; }

cd "$ws"
colcon build --packages-select team13_mission_control team13_robot_bringup
echo
echo "Built. In each new shell:  source $ws/install/setup.bash"
echo "Next (no motion):  ros2 run team13_robot_bringup preflight_check.py"
