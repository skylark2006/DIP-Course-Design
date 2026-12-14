cmake_minimum_required(VERSION 3.0.2)
project(course_project)

add_compile_options(-std=c++11 -O2 -Wall)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  cv_bridge
)

find_package(OpenCV REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES course_core
  CATKIN_DEPENDS roscpp roslib std_msgs sensor_msgs geometry_msgs nav_msgs cv_bridge
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_library(course_core
  src/config.cpp
  src/types.cpp
  src/cone_detector.cpp
  src/lane_estimator.cpp
  src/digit_recognizer.cpp
  src/track_controller.cpp
  src/debug_draw.cpp
)
target_link_libraries(course_core ${OpenCV_LIBS})

add_executable(course_project_node src/ros_node.cpp)
target_link_libraries(course_project_node
  course_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)

add_executable(course_replay src/replay_main.cpp)
target_link_libraries(course_replay course_core ${OpenCV_LIBS})

add_executable(course_digit_test src/digit_test_main.cpp)
target_link_libraries(course_digit_test course_core ${OpenCV_LIBS})

add_executable(course_sim src/sim_main.cpp)
target_link_libraries(course_sim course_core ${OpenCV_LIBS})

install(TARGETS course_project_node course_replay course_digit_test course_sim
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config data launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

catkin_install_python(PROGRAMS scripts/auto_logger.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
