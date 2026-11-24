#!/usr/bin/env bash
# Build a transferable SOURCE archive of the hardware deployment from the committed Git tree.
#
#   deployment/scripts/package_deployment.sh [OUTPUT_DIR]      (default: ~/team13_ws/deploy_out)
#
# Contents: src/ (team13_mission_control, team13_robot_bringup), scripts/, docs/, MANIFEST.txt
# with Git commit, file SHA-256 sums and versions. Only committed files are packaged (git
# archive), so build/, install/, log/ and compiled x86 artifacts can never be included.
# Nothing is sent anywhere; transfer the archive yourself (docs/physical_deployment/DEPLOYMENT_AND_TRANSFER.md).
set -euo pipefail

repo=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
out=${1:-$HOME/team13_ws/deploy_out}
commit=$(git -C "$repo" rev-parse --short=12 HEAD)
branch=$(git -C "$repo" rev-parse --abbrev-ref HEAD)
if [[ -n "$(git -C "$repo" status --porcelain -- deployment docs/physical_deployment)" ]]; then
  echo "WARNING: uncommitted changes under deployment/ or docs/physical_deployment are NOT packaged." >&2
fi
name=team13_hardware_deployment_${commit}
stage=$(mktemp -d)
trap 'rm -rf "$stage"' EXIT
mkdir -p "$stage/$name" "$out"

git -C "$repo" archive --format=tar HEAD deployment/src deployment/scripts docs/physical_deployment \
  | tar -x -C "$stage/$name"
mv "$stage/$name/deployment/src" "$stage/$name/src"
mv "$stage/$name/deployment/scripts" "$stage/$name/scripts"
mv "$stage/$name/docs/physical_deployment" "$stage/$name/docs_tmp"
rm -rf "$stage/$name/deployment" "$stage/$name/docs"
mv "$stage/$name/docs_tmp" "$stage/$name/docs"
# The construction drawing PNG/PDF are large and not needed on the robot.
rm -f "$stage/$name/docs/office_construction_drawing."{png,pdf}

{
  echo "team13 hardware deployment package (SOURCE ONLY — build on the target)"
  echo "created: $(date -Iseconds)"
  echo "git branch: $branch"
  echo "git commit: $(git -C "$repo" rev-parse HEAD)"
  echo "validated simulation configuration: see docs/portfolio/RESULTS.md"
  echo "target: ROS 2 Humble (Yahboom container yahboomtechnology/ros-humble, ARM64) — not hardware-validated"
  echo "packaged on: $(uname -m) (no binaries included)"
  echo
  echo "sha256:"
  (cd "$stage/$name" && find . -type f ! -name MANIFEST.txt -print0 | sort -z | xargs -0 sha256sum)
} > "$stage/$name/MANIFEST.txt"

tar -C "$stage" -czf "$out/$name.tar.gz" "$name"
(cd "$out" && sha256sum "$name.tar.gz" > "$name.tar.gz.sha256")
echo "Created $out/$name.tar.gz"
cat "$out/$name.tar.gz.sha256"
