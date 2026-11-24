#!/usr/bin/env bash
# Start the vendor ROS 2 Humble container WITH the deployment directory mounted, so the
# workspace and its build persist on the Raspberry Pi's SD card (the vendor script uses
# --rm and mounts no workspace, so anything built inside would be lost on exit).
#
# This is a COPY-AND-EXTEND of the vendor ~/ros2_humble.sh found in the vendor source archive:
#   docker run -it --rm --privileged=true --net=host --env=DISPLAY --env=QT_X11_NO_MITSHM=1
#     -v /tem/.X11-unix:/tmp/.X11-unix --security-opt apparmor:unconfined -v /dev/input:/dev/input
#     -v /dev/video0:/dev/video0 yahboomtechnology/ros-humble:4.0.3 /bin/bash /root/1.sh
# BEFORE USE: compare with ~/ros2_humble.sh on YOUR robot (image tag and startup script may
# differ by robot/image version) and set IMAGE accordingly. The vendor script is not modified.
#
#   ./ros2_humble_team13.sh [DEPLOY_DIR]     (default: ~/team13_deploy/current)
set -euo pipefail
IMAGE=${IMAGE:-yahboomtechnology/ros-humble:4.0.3}
deploy=$(realpath "${1:-$HOME/team13_deploy/current}")
[[ -d "$deploy/src" ]] || { echo "No src/ in $deploy (extract the deployment package first)" >&2; exit 1; }
docker image inspect "$IMAGE" >/dev/null 2>&1 || { echo "Image $IMAGE not found; check 'docker images'" >&2; exit 1; }
echo "Mounting $deploy at /root/team13_deploy (ROS_DOMAIN_ID inside the container comes from its ~/.bashrc)"
# --net=host is required for DDS discovery between container, robot board agent and laptop.
exec docker run -it --rm \
  --privileged=true --net=host \
  --env="DISPLAY" --env="QT_X11_NO_MITSHM=1" \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  --security-opt apparmor:unconfined \
  -v /dev/input:/dev/input \
  -v "$deploy":/root/team13_deploy \
  "$IMAGE" /bin/bash
