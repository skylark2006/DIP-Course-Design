# 数字图像处理课程设计 · L 形锥桶赛道与数字跟踪

哈尔滨工业大学（深圳）AUTO3003 数字图像处理课程设计。

小车沿 L 形锥桶赛道行驶，依次绕开两个障碍锥桶，驶出赛道后自动识别并跟随现场出示的数字纸张（0 / 1 / 2）。数字识别使用传统视觉方法，不使用深度学习；赛道段与跟踪段之间自动切换，不设手动模式开关。

> 本仓库是学生课程设计工程，不是老师的标准答案。`src/exp1`–`src/exp4` 是老师提供的实验基础代码，主功能在 `src/course_project`。

- 仓库：<https://github.com/skylark2006/DIP-Course-Design>
- 当前参数表：[docs/参数表.md](docs/参数表.md)（参数版本 v1，2026-12-14）
- 实车远程调试：[docs/远程调试指南.md](docs/远程调试指南.md)
- 最近更新：2026-12-14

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

底盘驱动不在课设包里，本实验室路径：

```text
/home/eaibot/dashgo_ws/src/dashgo/dashgo_driver
```

手动启动底盘前先：

```bash
source /home/eaibot/dashgo_ws/devel/setup.bash
rospack find dashgo_driver
roslaunch dashgo_driver driver_imu.launch
```

---

## 2. 快速开始

### 2.1 拷贝到小车

> 本团队实车工作区路径是 `~/DIP-Course-Design`（见[远程调试指南](docs/远程调试指南.md)）；下面命令里的 `~/dip_ws` 可按同样结构替换。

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
# A：底盘（驱动在 ~/dashgo_ws，需要先 source）
source /home/eaibot/dashgo_ws/devel/setup.bash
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

也可以在小车桌面直接用一键脚本（一个窗口五个标签页，含自动日志，默认 Route 2、显示调试窗口）：

```bash
cd ~/DIP-Course-Design
source /opt/ros/noetic/setup.bash
bash start_car.sh
```

### 2.3 自动日志

`start_car.sh` 的第 4 个标签页会自动启动 `auto_logger.py`。课设节点停止后约 8 秒，自动打包到：

```text
~/DIP-Course-Design/logs/run_YYYYmmdd_HHMMSS.tar.gz
```

包含：

- `run.bag`：`/cmd_vel`、`/imu/data`、`/odom`、`/course_project/status`
- `course_project_log.csv`
- `course_debug.mp4`（带检测框的调试视频）
- `course_terminal.log`
- `course.yaml`、话题/节点/参数快照

不需要手动保存；跑完把最新的 `run_*.tar.gz` 拷走即可。  
默认不录原始相机 bag（太大）；需要时用 `_record_camera:=true`。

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

### 3.5 底盘方向符号测试

实车第一次跑之前，先确认 `/cmd_vel` 的正方向：

```bash
source /opt/ros/noetic/setup.bash
bash tools/test_cmd_vel.sh
```

- `+linear.x` 应前进；若后退，把 `config/course.yaml` 的 `cmd_linear_sign` 改成 `-1`。
- `+angular.z` 应左转；若右转，把 `cmd_angular_sign` 改成 `-1`。
- 改完只重启 `course_project_node`，不需要重新编译。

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
| `STOP` | 出赛道/异常停车（出赛道停 0.5 s） |
| `SEARCH` | 停车等待/识别数字纸张（默认不转；纸举在正前方） |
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
│  │  └─ data/templates/       # 0/1/2 模板
│  ├─ exp1/ … exp4/            # 老师实验基础代码（参考）
│  └─ README.md
├─ docs/
│  ├─ 课设要求.md
│  ├─ 课程设计实施方案.md
│  ├─ 参数表.md                # ★ 当前参数总表
│  ├─ 一步一步操作.md          # ★ 从 U 盘到全流程的分步指令
│  ├─ 现场调试清单.md
│  ├─ 故障排查.md              # 按现象查问题
│  └─ 远程调试指南.md          # SSH / 实车桌面调试
├─ tools/                      # HSV 调参、cmd_vel 方向测试、预检
├─ start_car.sh                # 实车一键启动
├─ install_usb.sh              # USB 离线包一键编译
├─ RUNBOOK_USB.md              # USB 包运行说明
├─ progress.md                 # 团队进度记录
├─ submission/                 # 报告/答辩视频占位（个人材料不进公开仓库）
└─ README.md
```

---

## 6. 参数表

完整参数表（60+ 项，含单位、含义、调参建议、预留项和修改记录）：

**→ [docs/参数表.md](docs/参数表.md)**

当前关键参数（2026-12-10，参数版本 v1）：

| 参数 | 当前值 | 说明 |
| --- | --- | --- |
| `route` | `2` | 蓝色 Route 2；绿色改 `1` |
| `cmd_linear_sign` / `cmd_angular_sign` | `1` / `1` | 底盘方向符号；方向反了改 `-1` |
| `process_width × process_height` | `640 × 480` | 处理分辨率，保持相机宽高比 |
| `cone.h_min1`–`cone.h_max2` | `0–20` ∪ `165–180` | 橙红色 HSV 双区间 |
| `cone.s_min` / `cone.v_min` | `120` / `55` | 饱和度/亮度下限 |
| `cone.min_area` / `max_area_ratio` | `220` / `0.12` | 锥桶面积过滤 |
| `cone.max_extent` / `close_h` | `0.72` / `9` | 形状过滤/白带连接 |
| `lane.side_deadband_ratio` | `0.02` | 左右边界判定死区 |
| `lane.mask_close_h` | `35` | 车道掩膜兜底闭运算 |
| `control.cruise_speed` | `0.18` | 直道巡航（m/s） |
| `control.slow_speed` | `0.10` | 绕障/接近转角（m/s） |
| `control.turn_speed` | `0.05` | 转弯前进（m/s） |
| `control.turn_rate` | `0.50` | 转弯角速度（rad/s） |
| `control.turn_angle_deg` | `88.0` | IMU 目标转角（deg） |
| `control.obstacle_pass_offset_ratio` | `0.30` | 绕障横移 / 车道宽 |
| `control.obstacle_trigger_y_ratio` | `0.52` | 触发绕障的 base y 比例 |
| `control.exit_no_cone_frames` | `25` | 连续无锥桶帧数 |
| `control.exit_y_ratio` | `0.95` | 前方锥桶判定比例 |
| `control.exit_extra_distance` | `1.0` | 无锥桶后多走距离（m） |
| `track.target_size` | `0.35` | 跟踪纸高 / 图像高 |
| `track.kp_ang` / `kp_lin` | `1.20` / `0.80` | 跟踪左右/前后增益 |
| `digit.vote_min` / `min_confidence` | `6` / `0.45` | 数字锁定票数/置信度 |

修改 yaml 后重新运行节点即可，不需要重新编译。

---

## 7. 现场调试顺序

0. **底盘方向**：先跑 `tools/test_cmd_vel.sh`，确认 `+linear.x` 前进、`+angular.z` 左转；不对就改 `cmd_linear_sign` / `cmd_angular_sign`。
1. **只感知**：车不动，推车沿赛道走，看锥桶框/车道中心是否稳定。
2. **直道低速**：`cruise_speed=0.10`，只跑第一段直道。
3. **绕第一个障碍**：确认从路线指定侧通过。
4. **过弯**：确认不碰转角锥桶，能重新捕获横向车道。
5. **出赛道 + 搜索**：确认自动停车/等待识别，不手动切换。
6. **数字跟踪**：0/1/2 分别测试；前后左右移动；遮挡 2 s 后恢复。
7. **完整联跑**：连续 3 次，记录成功率、用时、失败原因。

详细命令、测量项和记录表见 [docs/现场调试清单.md](docs/现场调试清单.md)。

---

## 8. 当前状态与已知限制

### 8.1 当前状态（2026-12-14）

| 项目 | 状态 |
| --- | --- |
| 代码仓库 | 已上传 public：<https://github.com/skylark2006/DIP-Course-Design> |
| 参数版本 | v1（见 [docs/参数表.md](docs/参数表.md)） |
| WSL ROS Noetic 编译 | 通过（`catkin_make`） |
| 数字 0/1/2 模板测试 | 通过，置信度约 0.94 / 0.92 / 0.92 |
| 闭环仿真 | L 赛道、绕障、左转、横向车道、出赛道已跑通；跟踪段继续调 |
| 真实小车 | 已上电联调；启动后出现“倒着走”，正在确认底盘方向符号/相机朝向 |
| 真实相机阈值 | 待现场用 `tools/hsv_tuner.py` 标定 |
| 自动日志 | 已集成 `auto_logger.py`；`start_car.sh` 第 4 个标签页自动记录并打包 |

### 8.2 最近更新

- **2026-12-14**：新增 `src/course_project/scripts/auto_logger.py`；`start_car.sh` 变为 5 个标签页，自动记录 bag/CSV/调试视频/终端日志并打包到 `logs/run_*.tar.gz`。
- **2026-12-11**：新增 `cmd_linear_sign` / `cmd_angular_sign` 底盘方向符号配置；新增 `tools/test_cmd_vel.sh` 方向测试脚本；参数表同步。
- **2026-12-11**：合并队友的 `start_car.sh`、`car.launch`、`docs/远程调试指南.md`、流程图和实验讲义。
- **2026-12-10**：新增 `docs/参数表.md`（60+ 项，含单位/调参建议/预留项/修改记录）。
- **2026-12-10**：`lane.side_deadband_ratio` 统一为 `0.02` 并接入代码；参数表与 yaml 对齐。
- 更早：清理调试视频/截图约 33.8 MB；移除老师“实验五完成版”源码，仅保留 `exp1`–`exp4` 基础模板。

### 8.3 已知限制

- 数字识别在老师课件的 0/1/2 纸面测试图上通过；**真实打印纸需要现场复测**。
- **尚未在真实小车上完成验收**。仓库里的参数是保守初值，不是最终比赛参数。
- 如果相机不是 4:3，请修改 `process_width/process_height`；如果话题名不同，修改 `camera_topic`。
- 没有 `/imu/data` 时，转弯退化为定时；没有 `/odom` 时，出赛道退化为计时。建议保留 IMU/odom。
- `course_sim` 只用于开发验证，不能作为课程报告里的真实实验结果。
- 以下配置项目前为**预留**，代码未使用：`control.follow2_min_time`、`control.digit_lock_frames`、`digit.classify_every`。

---

## 9. USB 离线包

现场不能上网时，用 `release/` 下的运行包，不依赖 GitHub：

```text
release/DIP-Course-Design_usb_20261214.zip       # 精简运行包
release/DIP-Course-Design_full_20261214.zip      # 完整包（含 exp1–exp4、讲义 PDF）
release/DIP-Course-Design_usb_20261214.bundle    # 可选：完整 git 历史
```

- 精简包：`course_project` + 配置 + 模板 + 脚本 + 关键文档。
- 完整包：精简包 + 老师 `exp1`–`exp4` + `docs/` 讲义/流程图 + `progress.md`，适合测试全流程。
- 两个 zip 都不含报告、`build/devel`。
- 详细步骤见 [RUNBOOK_USB.md](RUNBOOK_USB.md)；更细的逐条操作见 [docs/一步一步操作.md](docs/一步一步操作.md)。
- 一次性命令：

```bash
unzip DIP-Course-Design_usb_20261214.zip -d ~/
# 或 unzip DIP-Course-Design_full_20261214.zip -d ~/
cd ~/DIP-Course-Design
bash install_usb.sh
source devel/setup.bash
bash tools/preflight.sh
```

- 也可以把 `release/` 下的 `.bundle` 拷到 U 盘，在离线电脑上 `git clone DIP-Course-Design_usb_20261214.bundle`，得到完整仓库历史。
- 版本标签：`usb-20261214`；分支：`release/usb-20261214`。

---

## 10. 提交材料

`submission/` 只保留占位说明。课程报告、答辩视频、组员信息属于个人材料，**不要提交到公开仓库**；按老师要求单独打包提交。

