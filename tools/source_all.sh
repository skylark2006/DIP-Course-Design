#!/usr/bin/env bash
# Source ROS, the course workspace, and the lab dashgo driver workspace.
# Usage (from the workspace root):
#   source tools/source_all.sh
#
# The goal is to make `roslaunch dashgo_driver driver_imu.launch` work even
# when the lab driver is in a separate catkin workspace.

_finish() {
    if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
        exit "$1"
    else
        return "$1"
    fi
}

if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo "[setup] ERROR: /opt/ros/noetic/setup.bash not found (ROS Noetic missing)" >&2
    _finish 1
fi
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash

_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$_root/devel/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$_root/devel/setup.bash"
else
    echo "[setup] WARN: $_root/devel/setup.bash not found; build the course workspace first" >&2
fi

_has_driver() {
    rospack find dashgo_driver >/dev/null 2>&1
}

_report_driver() {
    local pkg launch
    pkg="$(rospack find dashgo_driver 2>/dev/null)" || true
    if [[ -z "$pkg" ]]; then
        return 1
    fi
    echo "[setup] dashgo_driver: $pkg"
    launch="$(ls "$pkg/launch" 2>/dev/null | tr '\n' ' ')"
    if [[ -n "$launch" ]]; then
        echo "[setup] launch files: $launch"
    else
        echo "[setup] WARN: no launch/ directory in $pkg" >&2
    fi
    return 0
}

if _has_driver; then
    _report_driver
    _finish 0
fi

# Likely lab driver workspace locations.
for _ws in \
    "/home/eaibot/dashgo_ws" \
    "$HOME/dashgo_ws" \
    "$HOME/dashgo_driver_ws" \
    "$HOME/dashgo" \
    "$HOME/catkin_ws" \
    "$HOME/ros_ws" \
    "$HOME/dip_ws" \
    "$HOME/DIP-Course-Design"; do
    if [[ -f "$_ws/devel/setup.bash" ]]; then
        # shellcheck disable=SC1091
        source "$_ws/devel/setup.bash"
        if _has_driver; then
            _report_driver
            _finish 0
        fi
    fi
done

# Search for the package under the home directory.
# Example: /home/eaibot/dashgo_ws/src/dashgo/dashgo_driver
_pkg="$(find "$HOME" /home/eaibot -maxdepth 7 -type d -name dashgo_driver 2>/dev/null | head -n 1)"
if [[ -n "$_pkg" ]]; then
    # Walk up until we find a catkin workspace root (has devel/setup.bash).
    _ws=""
    _d="$_pkg"
    while [[ "$_d" != "/" && -n "$_d" ]]; do
        if [[ -f "$_d/devel/setup.bash" ]]; then
            _ws="$_d"
            break
        fi
        _d="$(dirname "$_d")"
    done
    if [[ -n "$_ws" ]]; then
        # shellcheck disable=SC1091
        source "$_ws/devel/setup.bash"
    else
        # Fallback: find the nearest "src" ancestor.
        _d="$_pkg"
        while [[ "$_d" != "/" && -n "$_d" ]]; do
            if [[ "$(basename "$_d")" == "src" ]]; then
                _ws="$(dirname "$_d")"
                break
            fi
            _d="$(dirname "$_d")"
        done
        export ROS_PACKAGE_PATH="$(dirname "$_pkg"):${ROS_PACKAGE_PATH:-}"
        echo "[setup] WARN: found $_pkg but no $_ws/devel/setup.bash" >&2
        echo "[setup] WARN: build that workspace first: cd $_ws && catkin_make" >&2
    fi
    if _has_driver; then
        _report_driver
        _finish 0
    fi
fi

# Last resort: locate the launch file and print the exact workspace to source.
_launch="$(find "$HOME" -maxdepth 7 -type f -name driver_imu.launch 2>/dev/null | head -n 1)"
if [[ -n "$_launch" ]]; then
    _pkg="$(dirname "$(dirname "$_launch")")"
    _parent="$(dirname "$_pkg")"
    if [[ "$(basename "$_parent")" == "src" ]]; then
        _ws="$(dirname "$_parent")"
    else
        _ws="$_parent"
    fi
    echo "[setup] found launch file: $_launch" >&2
    echo "[setup] but dashgo_driver is not in ROS_PACKAGE_PATH." >&2
    echo "[setup] run: source $_ws/devel/setup.bash" >&2
    _finish 1
fi

echo "[setup] ERROR: dashgo_driver not found." >&2
echo "[setup] Find it with: find ~ -name driver_imu.launch 2>/dev/null" >&2
echo "[setup] Then: source <driver_ws>/devel/setup.bash" >&2
_finish 1
