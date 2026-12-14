#!/usr/bin/env bash
# One-click start: roscore, dashgo driver, RealSense, auto logger, course node.
# Run from the workspace root or via: bash start_car.sh

cd "$(dirname "$0")" || exit 1
mkdir -p logs

# Source ROS + course + lab dashgo driver workspace. If the driver is not
# found, keep going so the other tabs can still be inspected.
source ./tools/source_all.sh || true

gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ./tools/source_all.sh || true; source /home/eaibot/dashgo_ws/devel/setup.bash 2>/dev/null || true; roslaunch --wait dashgo_driver driver_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ./devel/setup.bash; roslaunch --wait realsense2_camera rs_rgbd.launch; exec bash"' \
--tab -e 'bash -c "sleep 2; source ./devel/setup.bash; rosrun course_project auto_logger.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ./devel/setup.bash; roslaunch --wait course_project course.launch route:=2 show_gui:=true 2>&1 | tee logs/course_terminal.log; exec bash"'
