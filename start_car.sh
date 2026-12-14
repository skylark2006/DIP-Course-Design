###course project###
mkdir -p logs
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ./devel/setup.bash; roslaunch --wait dashgo_driver driver_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ./devel/setup.bash; roslaunch --wait realsense2_camera rs_rgbd.launch; exec bash"' \
--tab -e 'bash -c "sleep 2; source ./devel/setup.bash; rosrun course_project auto_logger.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ./devel/setup.bash; roslaunch --wait course_project course.launch route:=2 show_gui:=true 2>&1 | tee logs/course_terminal.log; exec bash"'
