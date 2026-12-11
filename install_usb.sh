#!/usr/bin/env bash
# One-shot build for the DIP course-project USB package.
#
# Usage:
#   bash install_usb.sh          # build in place
#   bash install_usb.sh --clean  # remove build/ and devel/ first
#
# Requires Ubuntu 20.04 + ROS Noetic. Does not install ROS or drivers.

# ROS setup scripts are not safe under `set -u`; keep `-e` and pipefail.
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$root"

clean=0
if [[ "${1:-}" == "--clean" ]]; then
    clean=1
elif [[ $# -gt 0 ]]; then
    echo "usage: bash install_usb.sh [--clean]" >&2
    exit 2
fi

if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo "ERROR: /opt/ros/noetic/setup.bash not found." >&2
    echo "This package needs Ubuntu 20.04 + ROS Noetic." >&2
    exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash

echo "============================================================"
echo " DIP course project - USB installer"
echo " workspace: $root"
echo " ROS:       $ROS_DISTRO"
echo " date:      $(date '+%Y-%m-%d %H:%M:%S')"
echo "============================================================"

if [[ "$clean" == "1" ]]; then
    echo "[1/4] removing build/ and devel/"
    rm -rf build devel
else
    if [[ -f build/CMakeCache.txt ]]; then
        old_src="$(grep -m1 '^CMAKE_HOME_DIRECTORY:INTERNAL=' build/CMakeCache.txt | cut -d= -f2- || true)"
        if [[ -n "$old_src" && "$old_src" != "$root/src" ]]; then
            echo "ERROR: build/ was created for another path:" >&2
            echo "  $old_src" >&2
            echo "Run: bash install_usb.sh --clean" >&2
            exit 1
        fi
    fi
fi

echo "[2/4] catkin_make -j$(nproc)"
catkin_make -j"$(nproc)"

echo "[3/4] loading devel/setup.bash"
# shellcheck disable=SC1091
source devel/setup.bash
if ! rospack find course_project >/dev/null 2>&1; then
    echo "ERROR: course_project was not found after catkin_make." >&2
    exit 1
fi
echo "  course_project: $(rospack find course_project)"

echo "[4/4] dependency check (warnings are OK if the driver is installed elsewhere)"
for pkg in cv_bridge dashgo_driver realsense2_camera; do
    if rospack find "$pkg" >/dev/null 2>&1; then
        echo "  [OK]   $pkg"
    else
        echo "  [WARN] $pkg not found; install the matching ROS package before running the car"
    fi
done

cat <<'EOF'

Build finished.

Next:
  1) preflight:
       source devel/setup.bash
       bash tools/preflight.sh
  2) chassis direction test (car on blocks):
       bash tools/test_cmd_vel.sh
  3) start on the car desktop:
       bash start_car.sh

Read RUNBOOK_USB.md if anything fails.
EOF
