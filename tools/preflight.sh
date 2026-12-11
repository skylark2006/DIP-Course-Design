#!/usr/bin/env bash
# Preflight check for the DIP course project.
# Run after: source devel/setup.bash

# ROS setup scripts are not safe under `set -u`.
set -o pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"

fail=0
ok()   { echo "  [ OK ] $*"; }
warn() { echo "  [WARN] $*"; }
bad()  { echo "  [FAIL] $*"; fail=1; }

echo "============================================================"
echo " DIP course project - preflight"
echo " workspace: $root"
echo "============================================================"

echo "[1] ROS"
if [[ -f /opt/ros/noetic/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
    ok "ROS Noetic setup found"
else
    bad "/opt/ros/noetic/setup.bash not found (need Ubuntu 20.04 + ROS Noetic)"
fi

echo "[2] workspace"
if [[ -f devel/setup.bash ]]; then
    # shellcheck disable=SC1091
    source devel/setup.bash
    ok "devel/setup.bash loaded"
else
    bad "devel/setup.bash missing; run: bash install_usb.sh"
fi

if rospack find course_project >/dev/null 2>&1; then
    ok "course_project: $(rospack find course_project)"
else
    bad "course_project not found; build first"
fi

echo "[3] runtime dependencies"
for pkg in cv_bridge dashgo_driver realsense2_camera; do
    if rospack find "$pkg" >/dev/null 2>&1; then
        ok "$pkg"
    else
        warn "$pkg not found (install it before running the real car)"
    fi
done

if command -v gnome-terminal >/dev/null 2>&1; then
    ok "gnome-terminal (start_car.sh)"
else
    warn "gnome-terminal not found; run the four commands manually or install it"
fi

if python3 -c "import cv2; print(cv2.__version__)" >/dev/null 2>&1; then
    ok "python3 cv2: $(python3 -c 'import cv2; print(cv2.__version__)' 2>/dev/null)"
else
    warn "python3 cv2 not available; hsv_tuner.py will not run"
fi

echo "[4] live ROS topics (if a master is running)"
if command -v rostopic >/dev/null 2>&1 && timeout 3 rostopic list >/tmp/dip_topics.txt 2>/dev/null; then
    for t in /camera/color/image_raw /cmd_vel /imu/data /odom /course_project/status; do
        if grep -qx "$t" /tmp/dip_topics.txt; then
            ok "$t"
        else
            warn "$t not currently advertised"
        fi
    done
else
    warn "ROS master not reachable; start roscore + drivers first"
fi

echo "------------------------------------------------------------"
if [[ "$fail" == "0" ]]; then
    echo "preflight result: PASS (warnings may still need attention)"
    exit 0
else
    echo "preflight result: FAIL"
    exit 1
fi
