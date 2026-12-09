# 源代码

## 主功能包

- `course_project/`：课设主功能包。
  - `src/cone_detector.cpp`：锥桶 HSV 分割、形态学、碎片合并、形状过滤。
  - `src/lane_estimator.cpp`：左右边界配对、车道中心、障碍判定、掩膜兜底。
  - `src/digit_recognizer.cpp`：白纸四边形、透视校正、0/1/2 分类、时序投票。
  - `src/track_controller.cpp`：状态机、绕障、转弯、出赛道、搜索、跟踪。
  - `src/ros_node.cpp`：ROS 节点（相机/IMU/odom → `/cmd_vel`）。
  - `src/replay_main.cpp`：离线视频回放/标注。
  - `src/digit_test_main.cpp`：数字识别单测。
  - `src/sim_main.cpp`：闭环仿真（开发用，不作为实验结果）。
  - `config/course.yaml`：所有阈值、速度、话题。
  - `launch/course.launch`：启动文件。
  - `data/templates/`：0/1/2 模板。

## 老师实验基础代码

`exp1/`–`exp4/` 是老师提供的实验基础代码，保留用于对照和复用：

- `exp1`：直方图均衡化 + `car_demo` 底盘旋转。
- `exp2`：均值/高斯/锐化滤波、膨胀/腐蚀模板。
- `exp3`：Sobel 边缘 + 霍夫直线/圆（纯 OpenCV）。
- `exp4`：颜色分割与目标颜色识别（对应指导书“实验五”）。

主功能包不依赖这些包；`catkin_make` 会一起编译它们。若只想编译课设包：

```bash
catkin_make --pkg course_project
```

## 编译

```bash
cd ~/dip_ws
catkin_make
source devel/setup.bash
```
