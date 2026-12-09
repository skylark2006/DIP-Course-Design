# 数字图像处理课程设计 · L 形锥桶赛道与数字跟踪

哈尔滨工业大学（深圳）AUTO3003 数字图像处理课程设计。

小车沿 L 形锥桶赛道行驶，依次绕开两个障碍锥桶，驶出赛道后自动识别并跟随现场出示的数字纸张（0 / 1 / 2）。数字识别使用传统视觉方法，不使用深度学习；赛道段与跟踪段之间自动切换，不设手动模式开关。

> 本仓库是学生课程设计工程，不是老师的标准答案。`src/exp1`–`src/exp4` 是老师提供的实验基础代码，主功能在 `src/course_project`。

---

## 1. 平台与环境

| 项目 | 配置 |
| --- | --- |
| 系统 | Ubuntu 20.04 + ROS Noetic |
| 底盘 | dashgo，订阅 `/cmd_vel`（`geometry_msgs/Twist`） |
| 相机 | RealSense，彩色话题 `/camera/color/image_raw` |
| 语言 | C++11 + OpenCV 4.2（ROS Noetic 自带） |
| 构建 | catkin_make |

默认处理分辨率 640×480。如果相机是 16:9，把 `config/course.yaml` 里的 `process_width/process_height` 改成 640×360，保持原始宽高比。

---

## 2. 快速开始

### 2.1 拷贝到小车

推荐直接把仓库克隆/拷贝成 `~/dip_ws`：

```bash
git clone https://github.com/skylark2006/DIP-Course-Design.git ~/dip_ws
cd ~/dip_ws
catkin_make
source devel/setup.bash
```

有 SSH key 也可以用 `git clone git@github.com:skylark2006/DIP-Course-Design.git ~/dip_ws`。

如果小车上已经有老师的 `~/dip_ws`，也可以只覆盖功能包：

```bash
cp -r 课程设计/src/course_project ~/dip_ws/src/
cp 课程设计/src/CMakeLists.txt ~/dip_ws/src/CMakeLists.txt   # 若原来没有
cd ~/dip_ws
catkin_make
source devel/setup.bash
```

### 2.2 启动

开 3 个终端：

```bash
# A：底盘
roslaunch dashgo_driver driver_imu.launch

# B：RealSense
roslaunch realsense2_camera rs_rgbd.launch

# C：课设程序
source ~/dip_ws/devel/setup.bash
roslaunch course_project course.launch route:=2
```

- `route:=2`：蓝色 Route 2（第一个障碍从右侧绕，过弯第二个障碍从左侧过，默认）。
- `route:=1`：绿色 Route 1（镜像）。
- 不传 `route` 时使用 `config/course.yaml` 里的 `route`。

也可以直接：

```bash
rosrun course_project course_project_node \
  _config:=$(rospack find course_project)/config/course.yaml _route:=2
```

图像窗口按 `q` / `ESC` 退出；按 `s` 保存当前标注图 `course_snapshot.png`。程序退出时会发布零速度。

---

## 3. 离线工具

这些工具不需要底盘，在笔记本上就能跑。

```bash
source ~/dip_ws/devel/setup.bash
cd $(rospack find course_project)
```

### 3.1 视频回放 / 感知调试

```bash
rosrun course_project course_replay \
  --video /path/to/track.mp4 \
  --out /path/to/track_annotated.mp4 \
  --config config/course.yaml
```

输出带锥桶框、车道中心、状态、速度指令的标注视频。加 `--perception` 会每帧强制跑数字识别，适合检查数字检测；加 `--no-digit` 可关闭数字识别。

### 3.2 数字识别单测

```bash
rosrun course_project course_digit_test \
  --config config/course.yaml \
  --templates data/templates \
  /path/to/paper_0.png /path/to/paper_1.png /path/to/paper_2.png
```

会在每张图旁边生成 `*.result.png`，打印 `digit` / `confidence` / `box`。

### 3.3 闭环仿真（开发用）

```bash
cd $(rospack find course_project)
rosrun course_project course_sim --digit 1 --out /tmp/sim_digit1.mp4 --config config/course.yaml
```

仿真渲染 L 形赛道，跑同一套检测/状态机/控制代码。**仿真结果只用于开发，不作为实验报告里的真实结果。**

### 3.4 HSV 阈值调参

在机器人或笔记本上（有图形界面）：

```bash
python3 tools/hsv_tuner.py --video /path/to/track.mp4
# 或 USB 摄像头：python3 tools/hsv_tuner.py --camera 0
```

拖动 H/S/V 滑块，按 `s` 把当前阈值写入 `tools/hsv_tuned.yaml`，复制到 `config/course.yaml` 对应项。

---

## 4. 算法与状态机

```
相机 RGB → 锥桶检测（HSV + 形态学 + 轮廓/碎片合并）
        → 车道估计（左右边界配对 / 锥桶掩膜兜底）
        → 障碍判定（车道内最近的锥桶）
        → 状态机（直道 → 绕障 → 过弯 → 出赛道）
        → /cmd_vel

出赛道 → 数字纸张检测（白纸四边形 + 透视校正）
       → 二值化 + 0/1/2 分类（孔洞/长宽比/底部横笔画/模板 + 多帧投票）
       → 视觉伺服跟踪（左右居中 + 前后保持距离）
```

状态机：

| 状态 | 作用 |
| --- | --- |
| `FOLLOW_1` | 第一段直道，车道居中 |
| `PASS_1` | 按路线从指定一侧绕第一个障碍 |
| `APPROACH_TURN` | 找转角障碍，向指定一侧偏移 |
| `TURN_LEFT` | 低速左转，IMU 航向闭环到约 90° |
| `FOLLOW_2` | 横向车道居中 |
| `STOP` | 出赛道/异常停车（出赛道停 0.8 s） |
| `SEARCH` | 原地扫描数字纸张 |
| `TRACK` | 跟随数字纸张（左右 + 前后） |

关键安全逻辑：

- 相机断流 >1 s → 发布零速度并告警。
- 目标丢失 >0.5 s → 停车；>3 s → 朝最后方向搜索；搜索超时 → 停车。
- 出赛道：前方无锥桶连续 25 帧 + 再向前多走 1 m，避免最后一对锥桶出画后提前停车。
- 数字纸张颜色门限：纸张区域饱和度不能太高、数字周围必须是白/灰纸面，防止把橙色锥桶误认成数字。

---

## 5. 目录结构

```
课程设计/                      # 仓库根目录 = catkin 工作空间
├─ src/
│  ├─ CMakeLists.txt           # catkin toplevel
│  ├─ course_project/          # ★ 课设主功能包
│  │  ├─ include/course_project/
│  │  ├─ src/                  # 检测、车道、数字、状态机、ROS 节点、replay、sim
│  │  ├─ config/course.yaml    # 所有阈值/速度/话题
│  │  ├─ launch/course.launch
│  │  ├─ data/templates/       # 0/1/2 模板
│  │  └─ tools/                # HSV 调参
│  ├─ exp1/ … exp4/            # 老师实验基础代码（参考）
│  └─ README.md
├─ docs/
│  ├─ 课设要求.md
│  ├─ 课程设计实施方案.md
│  └─ 现场调试清单.md
├─ tools/                      # HSV 调参脚本
├─ submission/                 # 报告/答辩视频占位（个人材料不进公开仓库）
└─ README.md
```

---

## 6. 配置说明

所有可调参数在 `src/course_project/config/course.yaml`，常用项：

| 参数 | 说明 |
| --- | --- |
| `route` | 1 = 绿色，2 = 蓝色 |
| `camera_topic` / `cmd_vel_topic` | 话题名 |
| `process_width` / `process_height` | 处理分辨率，保持相机宽高比 |
| `cone.h_*` / `cone.s_min` / `cone.v_min` | 锥桶 HSV 阈值 |
| `cone.min_area` / `max_area_ratio` / `max_extent` | 锥桶形状过滤 |
| `control.cruise_speed` / `slow_speed` / `turn_speed` | 直道/绕障/转弯速度 |
| `control.turn_angle_deg` / `turn_rate` | 转弯角度/角速度 |
| `control.exit_no_cone_frames` / `exit_extra_distance` | 出赛道判定 |
| `track.target_size` / `kp_ang` / `kp_lin` | 数字跟踪距离/增益 |

修改 yaml 后重新运行节点即可，不需要重新编译。

---

## 7. 现场调试顺序

1. **只感知**：车不动，推车沿赛道走，看锥桶框/车道中心是否稳定。
2. **直道低速**：`cruise_speed=0.10`，只跑第一段直道。
3. **绕第一个障碍**：确认从路线指定侧通过。
4. **过弯**：确认不碰转角锥桶，能重新捕获横向车道。
5. **出赛道 + 搜索**：确认自动停车/扫描，不手动切换。
6. **数字跟踪**：0/1/2 分别测试；前后左右移动；遮挡 2 s 后恢复。
7. **完整联跑**：连续 3 次，记录成功率、用时、失败原因。

详细命令、测量项和记录表见 [docs/现场调试清单.md](docs/现场调试清单.md)。

---

## 8. 当前状态与已知限制

- 代码已在 Ubuntu 20.04 + ROS Noetic + OpenCV 4.2 的 WSL 环境编译通过。
- 数字识别在老师课件的 0/1/2 纸面测试图上通过（置信度约 0.88–0.94）；真实打印纸需要现场复测。
- 闭环仿真已能跑完 L 形赛道、绕障、左转、横向车道和出赛道；真实相机阈值/速度仍需现场标定。
- **尚未在真实小车上完成验收**。仓库里的参数是保守初值，不是最终比赛参数。
- 如果相机不是 4:3，请修改 `process_width/process_height`；如果话题名不同，修改 `camera_topic`。
- 没有 `/imu/data` 时，转弯退化为定时；没有 `/odom` 时，出赛道退化为计时。建议保留 IMU/odom。

---

## 9. 提交材料

`submission/` 只保留占位说明。课程报告、答辩视频、组员信息属于个人材料，**不要提交到公开仓库**；按老师要求单独打包提交。
