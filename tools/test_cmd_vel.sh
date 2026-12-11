#!/usr/bin/env bash
# Test the physical direction of /cmd_vel before changing code.
#
# Usage:
#   source /opt/ros/noetic/setup.bash
#   bash tools/test_cmd_vel.sh
#
# Put the car on blocks or clear the area. The script publishes for 2 s per
# step and asks you to confirm the observed direction.

set -euo pipefail

if ! command -v rostopic >/dev/null 2>&1; then
    echo "error: rostopic not found. source /opt/ros/noetic/setup.bash first." >&2
    exit 1
fi

if ! rostopic list >/dev/null 2>&1; then
    echo "error: ROS master is not reachable. Start roscore / the chassis first." >&2
    exit 1
fi

pub_twist() {
    # $1 = YAML for geometry_msgs/Twist
    timeout 2 rostopic pub -r 10 /cmd_vel geometry_msgs/Twist "$1" >/dev/null 2>&1 || true
}

pub_stop() {
    timeout 1 rostopic pub -1 /cmd_vel geometry_msgs/Twist \
        '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
        >/dev/null 2>&1 || true
}

cat <<'EOF'
This test publishes 4 short commands to /cmd_vel.
Put the car on blocks, or make sure the area is clear.
Note which way the car moves for each step.

EOF

read -r -p "Press Enter for +linear.x = 0.10 (expect: forward) ..." _
pub_twist '{linear: {x: 0.10}, angular: {z: 0.0}}'
pub_stop
read -r -p "Observed: forward / backward / nothing? " ans1
echo

read -r -p "Press Enter for -linear.x = -0.10 (expect: backward) ..." _
pub_twist '{linear: {x: -0.10}, angular: {z: 0.0}}'
pub_stop
read -r -p "Observed: forward / backward / nothing? " ans2
echo

read -r -p "Press Enter for +angular.z = 0.30 (expect: turn left / CCW) ..." _
pub_twist '{linear: {x: 0.0}, angular: {z: 0.30}}'
pub_stop
read -r -p "Observed: left / right / nothing? " ans3
echo

read -r -p "Press Enter for -angular.z = -0.30 (expect: turn right / CW) ..." _
pub_twist '{linear: {x: 0.0}, angular: {z: -0.30}}'
pub_stop
read -r -p "Observed: left / right / nothing? " ans4
echo

pub_stop
cat <<EOF

Results:
  +linear.x -> $ans1
  -linear.x -> $ans2
  +angular.z -> $ans3
  -angular.z -> $ans4

If +linear.x moved the car BACKWARD:
  set cmd_linear_sign: -1 in src/course_project/config/course.yaml
If +angular.z turned the car RIGHT:
  set cmd_angular_sign: -1 in src/course_project/config/course.yaml
If both are reversed, set both to -1.
If the car did not move at all, the chassis/emergency-stop/serial link is the
problem; do not change the signs yet.

After editing the yaml, restart only the course_project_node (no recompile).
EOF
