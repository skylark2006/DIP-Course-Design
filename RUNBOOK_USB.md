# USB 离线运行包说明

> 版本：`usb-20261214`（2026-12-14）
> 对应仓库：<https://github.com/skylark2006/DIP-Course-Design>
>
> 这一版提供两个包，步骤通用：
>
> | 文件 | 内容 | 适合 |
> | --- | --- | --- |
> | `DIP-Course-Design_usb_20261214.zip` | 精简运行包：`course_project`、配置、模板、脚本、关键文档 | 只跑课设主流程 |
> | `DIP-Course-Design_full_20261214.zip` | 完整包：上面的全部 + 老师 `exp1`–`exp4` + `docs/` 里的实验讲义/流程图 + `progress.md` | 想测试完整仓库/全流程 |
>
> 两个包都不含报告、答辩视频、`build/`、`devel/`。完整包 `catkin_make` 会多编译老师实验包，第一次编译时间会长一点。
>
> 更细的逐条操作（每一步应该看到什么）：[docs/一步一步操作.md](docs/一步一步操作.md)。

---

## 0. 前提（包不会自动安装这些）

- Ubuntu 20.04 + ROS Noetic。
- dashgo 底盘驱动：`dashgo_driver`，本实验室路径为
  `/home/eaibot/dashgo_ws/src/dashgo/dashgo_driver`。
  - 工作空间根：`/home/eaibot/dashgo_ws`
  - 启动前 source：`source /home/eaibot/dashgo_ws/devel/setup.bash`
  - `start_car.sh` 会自动尝试 source；手动启动时必须自己 source。
- RealSense 驱动：`realsense2_camera`。
- 相机话题 `/camera/color/image_raw`。
- 小车桌面能打开 `gnome-terminal`（`start_car.sh` 用）。

如果这些没装好，先按老师实验环境配好；本包只负责课设节点。

> 完整包里的老师实验代码（`exp1`–`exp4`）是参考/对照用；课设主流程仍然用 `course_project`。

---

## 1. 解压与编译

把 zip 拷到小车，解压到 `~/`：

```bash
cd ~
unzip DIP-Course-Design_usb_20261214.zip      # 或 DIP-Course-Design_full_20261214.zip
cd ~/DIP-Course-Design
bash install_usb.sh
```

期望最后看到：

```text
Build finished.
Next:
  1) preflight ...
  2) chassis direction test ...
  3) start on the car desktop ...
```

如果是**从另一台电脑拷过来的旧工作区**，先清掉旧的 build：

```bash
bash install_usb.sh --clean
```

不要直接复用另一台电脑的 `build/` 和 `devel/`。

---

## 2. 预检

```bash
source devel/setup.bash
bash tools/preflight.sh
```

它会检查：

- ROS Noetic、`course_project` 是否找到；
- `cv_bridge`、`dashgo_driver`、`realsense2_camera` 是否存在；
- `gnome-terminal`、Python OpenCV 是否可用；
- 如果 `roscore` 已启动，还会检查 `/camera/color/image_raw`、`/cmd_vel`、`/imu/data`、`/odom` 是否在。

`[WARN]` 不一定是致命错误；`[FAIL]` 需要先解决。

---

## 3. 底盘方向测试（第一次必做）

把车**架空**或清空场地，只启动 `roscore` 和底盘：

```bash
bash tools/test_cmd_vel.sh
```

记录 4 个方向：

| 指令 | 期望 |
| --- | --- |
| `+linear.x` | 前进 |
| `-linear.x` | 后退 |
| `+angular.z` | 左转（逆时针） |
| `-angular.z` | 右转（顺时针） |

如果 `+linear.x` 实际后退，改 `src/course_project/config/course.yaml`：

```yaml
cmd_linear_sign: -1
```

如果 `+angular.z` 实际右转：

```yaml
cmd_angular_sign: -1
```

两个都反就都改 `-1`。改完只重启 `course_project_node`，不用重新编译。

> 如果方向测试正常，但课设节点一启动就后退：先查 `rostopic info /cmd_vel` 有没有第二个发布者，再查相机是不是装反。

---

## 4. 启动（有桌面）

在**小车电脑的 Ubuntu 桌面终端**执行，不是 SSH 窗口：

```bash
cd ~/DIP-Course-Design
source /opt/ros/noetic/setup.bash
bash start_car.sh
```

会打开一个含 5 个标签页的终端：

1. `roscore`
2. `dashgo_driver driver_imu.launch`
3. `realsense2_camera rs_rgbd.launch`
4. `auto_logger.py`（自动日志）
5. `course_project course.launch route:=2 show_gui:=true`

> 底盘驱动不在课设包里，路径是 `/home/eaibot/dashgo_ws`。  
> `start_car.sh` 会自动 source；手动启动时先：
> ```bash
> source /home/eaibot/dashgo_ws/devel/setup.bash
> rospack find dashgo_driver
> ```

默认蓝色 Route 2。要跑绿色 Route 1：

```bash
bash start_car.sh   # 脚本里把 route:=2 改成 route:=1
```

### 自动日志

`auto_logger` 会自己开 `rosbag`，记录：

- `/cmd_vel`、`/imu/data`、`/odom`、`/course_project/status`
- `course_project_log.csv`
- `course_debug.mp4`（带检测框的调试视频）
- 终端输出 `course_terminal.log`
- `course.yaml`、话题/节点/参数快照

课设节点停止后约 8 秒，自动打包到：

```text
~/DIP-Course-Design/logs/run_YYYYmmdd_HHMMSS.tar.gz
```

**不需要手动保存**；跑完把最新的 `run_*.tar.gz` 拷到 U 盘即可。

默认不录原始相机 bag（太大）。确实需要时：

```bash
rosrun course_project auto_logger.py _record_camera:=true
```

注意：每跑一次完整流程，重开一次 `start_car.sh`，会生成一个新的 `run_*` 目录。

### 结束顺序

1. 第 5 个标签页 `Ctrl+C` 停课设节点；
2. 等第 4 个标签页打印 `archive = ...`（约 8 秒）；
3. 停底盘驱动；
4. 停相机驱动；
5. 停 `roscore`。

---

## 5. 只有 SSH / 没有桌面

无头运行：

```bash
cd ~/DIP-Course-Design
source /opt/ros/noetic/setup.bash
roslaunch course_project course.launch route:=2 show_gui:=false
```

另开 SSH：

```bash
source /opt/ros/noetic/setup.bash
rostopic echo /course_project/status
rostopic echo /cmd_vel
rostopic info /cmd_vel
rosnode list
```

要看相机画面，录 bag 拷回本地：

```bash
rosbag record -O ~/debug.bag /camera/color/image_raw /cmd_vel /imu/data /odom
# Ctrl-C 后
scp <用户名>@<小车IP>:~/debug.bag .
```

本地用 `course_replay` 或 `rqt_bag` 看。

---

## 5.1 全流程测试建议

先按 [docs/现场调试清单.md](docs/现场调试清单.md) 做，顺序不要跳：

0. 编译 + 预检 + 底盘方向测试；
1. **只感知**：车不动，推车沿赛道走，看锥桶框/车道中心；
2. **直道低速**：`cruise_speed=0.10`，只跑第一段；
3. **绕第一个障碍**：确认路线指定侧；
4. **过弯**：不碰转角锥桶，重新捕获横向车道；
5. **出赛道 + 搜索**：自动停车/等待识别，无手动切换；
6. **数字跟踪**：0/1/2 分别测，前后左右移动，遮挡 2 s 恢复；
7. **完整联跑**：连续 3 次，记录成功率/用时/失败原因。

完整包里的老师实验代码（`exp1`–`exp4`）可以单独 `rosrun` 对照，但不要和课设主流程同时占用相机/底盘。

---

## 6. 常见问题

| 现象 | 先查什么 |
| --- | --- |
| `catkin_make` 找不到 `cv_bridge` | `sudo apt install ros-noetic-cv-bridge`，再 `bash install_usb.sh --clean` |
| `catkin_make` 路径错误 | 旧 `build/` 来自别的路径；`bash install_usb.sh --clean` |
| `rospack find dashgo_driver` 失败 | 底盘驱动工作空间没 source；先启动/安装 `dashgo_driver` |
| 相机没有图 | `rostopic hz /camera/color/image_raw`；重插 USB/重启相机 launch |
| 小车不动 | 急停、电池、底盘串口；`rostopic echo /cmd_vel` 是否有数据 |
| 小车倒着走 | 先跑 `tools/test_cmd_vel.sh`；`+linear.x` 后退就设 `cmd_linear_sign: -1` |
| 起步就 `FOLLOW_2` | 看终端 `mode -> ...` 日志；可能是障碍/转弯误触发，把日志发回来 |
| `start_car.sh` 报 `$'\r'` | 脚本被 Windows 换行破坏；`sed -i 's/\r$//' start_car.sh` |
| 图像窗口打不开 | 没有桌面/没有远程桌面；用 `show_gui:=false` 或录 bag |

---

## 7. 版本与校验

- 版本标签：`usb-20261214`
- 对应分支：`release/usb-20261214`
- 包内文件校验：

```bash
sha256sum DIP-Course-Design_usb_20261214.zip
sha256sum DIP-Course-Design_full_20261214.zip
```

完整 git 历史（可选）：

```bash
git clone DIP-Course-Design_usb_20261214.bundle DIP-Course-Design
```

如果 U 盘传输后校验值变化，重新拷贝。

---

## 8. 安全

- 第一次跑全程时，手放在急停/电源附近。
- 方向测试和只感知时，把车架空或隔离底盘输出。
- 数字跟踪时，人不要站在车正前方。
- 跑完先停课设节点，再停驱动和 `roscore`。
