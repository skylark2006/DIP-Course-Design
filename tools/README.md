# 调参工具

## 一键预检

```bash
source devel/setup.bash
bash tools/preflight.sh
```

检查 ROS、`course_project`、驱动、`gnome-terminal`、Python OpenCV 和当前话题。

## 底盘方向符号测试

先确认 `cmd_vel` 的正方向，再跑课设。把车架空或清空场地：

```bash
source /opt/ros/noetic/setup.bash
bash tools/test_cmd_vel.sh
```

按提示记录 4 个方向：

- `+linear.x` 应前进；若后退，把 `course.yaml` 的 `cmd_linear_sign` 改成 `-1`
- `+angular.z` 应左转；若右转，把 `cmd_angular_sign` 改成 `-1`

改完只重启 `course_project_node`，不需要重新编译。

## HSV 阈值

```bash
python3 hsv_tuner.py --video /path/to/track.mp4
# USB 摄像头
python3 hsv_tuner.py --camera 0
# ROS 实时话题（需要 source ROS 环境）
python3 hsv_tuner.py --ros-topic /camera/color/image_raw
```

- 拖动 Hmin/Hmax/Smin/Smax/Vmin/Vmax。
- 红色/橙色跨 0° 时，让 `Hmin > Hmax`，脚本会自动按两段处理。
- 按 `s` 保存到 `tools/hsv_tuned.yaml`，把对应值复制到
  `src/course_project/config/course.yaml` 的 `cone.*`。
- 现场光照变化大时，以实际赛道上的锥桶为准，不要照搬默认值。

## 建议流程

1. 先录一段机器人相机的原始视频（`/camera/color/image_raw`）。
2. 用 `--video` 打开，调到一个阈值能稳定框住远近锥桶、地板和背景不进来。
3. 记录当时的 H/S/V 范围。
4. 换到另一个光照位置再确认一次；取两组都能用的交集/折中值。
