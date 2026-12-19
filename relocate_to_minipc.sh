#!/usr/bin/env bash
# One-step relocate helper for copying the prebuilt workspace to a MiniPC.
# Run inside the extracted workspace directory (the directory containing install/).
set -euo pipefail

OLD="/home/yugui/ros_ws"
NEW="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "$OLD" = "$NEW" ]; then
  echo "workspace is already at $OLD"
  exit 0
fi

echo "relocating prebuilt ROS 2 workspace: $OLD -> $NEW"

while IFS= read -r -d '' link; do
  target="$(readlink "$link" || true)"
  case "$target" in
    "$OLD"*) ln -sfn "${NEW}${target#$OLD}" "$link" ;;
  esac
done < <(find install build src -type l -print0 2>/dev/null || true)

while IFS= read -r -d '' file; do
  sed -i "s|$OLD|$NEW|g" "$file"
done < <(grep -rIlZ "$OLD" install build src 2>/dev/null || true)

echo "done. load it with:"
echo "  source /opt/ros/humble/setup.bash"
echo "  source $NEW/install/setup.bash"
