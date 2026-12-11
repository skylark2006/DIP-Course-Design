###course project###
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ./devel/setup.bash; roslaunch dashgo_driver driver_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ./devel/setup.bash; roslaunch realsense2_camera rs_rgbd.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ./devel/setup.bash; roslaunch course_project course.launch route:=2 show_gui:=false; exec bash"'
