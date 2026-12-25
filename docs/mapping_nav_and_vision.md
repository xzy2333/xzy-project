# 建图导航与视觉学习总结

> 用途：把 ROS1 小车建图导航和 `vision_lab` 视觉部分分成两块串清楚。
> 每块按“一句话 -> 流程 -> 数字 -> 坑/边界 -> 复现命令”整理；数字都标注口径，不同实验的数字不混用。

---

# 第一部分：ROS1 小车建图与导航

## 一句话

在 Gazebo 里用 TurtleBot3 建来自建世界的地图（gmapping），再用地图做定位和路径规划（map_server + AMCL + move_base），让小车能自己从 A 点走到 B 点。

## 1. 平台与自建世界

- 世界：`worlds/xzy_lab.world`，手写 SDF，**8 × 6 m**。
  - 四面外墙（0.15 m 厚）+ 中间隔断墙，隔断在 y≈0 处留 **1.2 m 门洞**，分成东西两间。
  - 障碍刻意不对称：西间长凳 + 两根立柱，东间柜子、货箱、垃圾桶。
- 机器人：TurtleBot3 `waffle_pi`，出生点 `(-2.0, -0.5)`，`odom` 原点 = 世界原点。
- 关键传感器/话题：激光 `/scan`、里程计 `/odom`。
  - Gazebo 实时激光：**360 束、量程 3.5 m**。
  - 注意：离线 `m1_slam_sim` 用的是 **181 束 / 2° / 8 m**，两套口径不能混用。
- 坐标系链：`map -> odom -> base_footprint -> base_link -> 传感器`。
  - `odom -> base_footprint`：Gazebo 里程计/模型状态提供。
  - `map -> odom`：建图时由 gmapping 发布，导航时由 AMCL 发布。

## 2. 建图：gmapping

### 流程

1. 起自建世界 `xzy_lab.world`；
2. 起 `mapping.launch`：它内部带 `robot_state_publisher`，再启动 `slam_gmapping`；
3. 让车走遍两个房间：`drive_lab.py` 固定路线约 85 s（速度 0.25 m/s、转向 0.7 rad/s，不撞障碍）或键盘遥控；
4. 用 `map_saver` 保存地图为 `maps/xzy_lab.pgm` + `maps/xzy_lab.yaml`；
5. 用 `scripts/map_quality.py` 从 world 文件渲染真值占据栅格，和地图比 IoU。

### 关键文件

- 仿真：`launch/simulation_world.launch`（`world_file:=` 可换世界）
- 建图：`launch/mapping.launch`（默认加载 `launch/gmapping_params_E_fine.yaml`）
- 固定路线：`scripts/drive_lab.py`
- 存图：`launch/save_map.launch` 或 `rosrun map_server map_saver -f ~/xzy-project/maps/xzy_lab`
- 地图质量：`scripts/map_quality.py`
- 参数对照脚本：`scripts/gmapping_param_sweep.sh`

### 实测结果

**现有自建地图 `maps/xzy_lab.*`**（口径：384×384 @ 0.05 m，origin (-10,-10)，真值栅格由 world 文件渲染）：

| 指标 | 数值 |
|---|---|
| 地图尺寸/分辨率 | 384×384 @ 0.05 m |
| 实测占据格 / 真值占据格 | 1892 / 3473 |
| 实测占据范围 | **8.0 × 6.0 m**（真值 8.2 × 6.1 m） |
| 原始 IoU（逐格） | 0.239 |
| 双侧容差 2 格 IoU | **0.665** |

> 口径提醒：逐格 IoU 对墙厚很敏感；结论以“双侧容差 2 格”为主。原始 IoU 低不代表地图崩了，实测占据范围和面积与真值吻合。

**A–E 参数对照**（另一组实验：同一世界、同一 85 s 固定路线、每组独立跑一次，和上面的 `xzy_lab` 不是同一次数据）：

| 组 | 相对改动 | 更新帧 | 原始 IoU | 双侧容差 2 格 IoU | 覆盖范围 | 占据格 |
|---|---|---|---|---|---|---|
| A 官方默认 | 无 | 169 | 0.139 | 0.432 | 7.5×6.0 m | 1012 |
| B 细更新 | `linearUpdate 1.0→0.4`、`angularUpdate 0.2→0.1` | 200 | 0.139 | 0.426 | 7.3×6.0 m | 1042 |
| C 宽容匹配 | `minimumScore 50→30`、`maxUrange 3.0→3.5` | 171 | 0.160 | **0.452** | **8.0×6.0 m** | 1096 |
| D 运动触发 | C + `temporalUpdate 0.5→2.0` | 73 | 0.117 | 0.420 | 7.9×6.0 m | 956 |
| E 细阈值+运动触发 | D + `linearUpdate 0.4`、`angularUpdate 0.1` | 108 | 0.148 | **0.452** | 7.9×5.9 m | 1020 |

结论：
- C 组放宽匹配门槛、用满量程，地图覆盖补齐，收益最大；
- B 组没收益是因为 `temporalUpdate=0.5` 让几乎每帧都触发更新，把细阈值的效果“掩盖”了；
- D 把 `temporalUpdate` 放到 2.0 s 后，更新真正由运动触发（169→73 帧），此时细阈值（E）立刻见效（0.420→0.452）；
- **默认推荐 E**：和 C 同质量，更新少约 1/3；若希望车静止时地图也持续刷新，则用 C。

### 坑

- **裸 `rosrun gmapping` 会 100% 丢帧**：缺 `robot_state_publisher`，激光坐标系不在 TF 树里；必须走 `mapping.launch`。
- 同一时刻只能有一个 Gazebo / 一个 roscore；重复启动会 `Spawn service failed`。
- `maps/xzy_lab.yaml` 里 `image: xzy_lab.pgm` **用相对路径**（map_server 按 yaml 所在目录解析）。
- 存新图换文件名，不要覆盖旧地图。

## 3. 导航：map_server + AMCL + move_base

### 各组件分工

| 组件 | 作用 |
|---|---|
| `map_server` | 加载 `map.yaml` 和 `.pgm`，发布静态地图 `/map` |
| AMCL | 用激光 + 地图做粒子滤波定位，发布 `map -> odom` |
| `move_base` | 全局规划 + 局部规划，输出 `/cmd_vel` |
| 全局/局部代价地图 | 把障碍膨胀成代价区域，规划时绕开 |
| `nav_goal_test.py` | 发目标点并自动统计是否到达/耗时 |

### 启动参数与初始位姿

`navigation.launch` 拼装了 `robot_state_publisher`、`map_server`、`amcl`、`move_base`、RViz，并把 `initial_pose_x/y/a` 透传给 AMCL。

- AMCL 默认初始位姿是 `(0,0,0)`，和车实际 spawn 的 `(-2.0,-0.5)` 差约 2.1 m；
- 不传初始位姿时，RViz 里像“车在地图中心”，激光和墙对不上；
- 所以启动时显式传：`initial_pose_x:=-2.0 initial_pose_y:=-0.5 initial_pose_a:=0.0`。

### 实测结果

`scripts/nav_goal_test.py` 依次发 3 个目标（map 坐标），等 `/move_base/result`，状态 3 = 成功：

| 目标点 | 位置 | 结果 | 耗时 |
|---|---|---|---|
| (-1.0, 1.5) | 西侧房间北侧 | 到达 | 13.0 s |
| (2.0, 0.5) | 东侧房间（穿过 1.2 m 门洞） | 到达 | 18.0 s |
| (-3.2, -2.2) | 西侧房间南侧 | 到达 | 33.6 s |

结果：**3/3 个目标到达**。

**绕障测试**：中途用 `rosrun gazebo_ros spawn_model` 在 (-2.1,-0.4) 插入一个 0.8 m 见方的未知箱子：

1. 全局代价地图在箱子附近出现 **233 个致命格（cost=100）**，说明障碍被感知；
2. 先把车开回 (-3.2,-2.2)（24.6 s），再发回 (-1.0,1.5)，**27.1 s 到达**；无箱子基线 27.0 s。
3. 耗时几乎不变是因为 move_base 膨胀半径 1.0 m，路径本来就离障碍较远，插入箱子后路径只是略微外移。

### 坑

- 建图和导航不要同时开：两边都会起 `robot_state_publisher`；先停 `mapping.launch`（Ctrl+C），再起 `navigation.launch`。
- 存图与加载地图用同一套文件；默认 `navigation.launch` 的 `map_file` 指向 `maps/map.yaml`（官方世界地图），跑自建世界要显式传 `map_file:=$HOME/xzy-project/maps/xzy_lab.yaml`。
- 停进程只用 `Ctrl+C` 或按 PID / `pkill -x` 精确匹配，别用 `pkill -f`。
- 导航发目标点后若一直不到，检查 `/amcl_pose`、`/move_base/status`、以及 `map -> odom` 是否发布。

### 复现命令

```bash
# 终端 1：自建世界
roslaunch ~/xzy-project/launch/simulation_world.launch \
  world_file:=$HOME/xzy-project/worlds/xzy_lab.world

# 终端 2：建图
roslaunch ~/xzy-project/launch/mapping.launch

# 终端 3：固定路线（约 85 s）
python3 ~/xzy-project/scripts/drive_lab.py

# 存图（停掉 drive_lab 后）
roslaunch ~/xzy-project/launch/save_map.launch file:=$HOME/xzy-project/maps/xzy_lab
# 或：rosrun map_server map_saver -f ~/xzy-project/maps/xzy_lab

# 停掉建图（Ctrl+C 终端 2）后，终端 4：导航
roslaunch ~/xzy-project/launch/navigation.launch \
  map_file:=$HOME/xzy-project/maps/xzy_lab.yaml \
  initial_pose_x:=-2.0 initial_pose_y:=-0.5 initial_pose_a:=0.0

# 终端 5：批量验收
python3 ~/xzy-project/scripts/nav_goal_test.py

# 地图质量评估
python3 ~/xzy-project/scripts/map_quality.py \
  ~/xzy-project/maps/xzy_lab.pgm ~/xzy-project/maps/xzy_lab.yaml \
  ~/xzy-project/worlds/xzy_lab.world
```

## 4. 和视觉部分的连接关系

- 共用：同一个世界 `xzy_lab.world`、同一个 TurtleBot3 模型、同一套 TF、同一个 `/cmd_vel`。
- 分工：**导航负责“粗移动”**（从起点走到目标附近），**视觉负责“精对准”**（识别目标、算相对位姿、闭环停在 0.8 m）。
- 当前状态：两部分是**两套独立 launch**，各自跑通；**还没有做“导航到附近 + 视觉接管对准”的联合演示**。
- 下一步可做：导航到标记前约 1.5~2 m 过渡点 -> 停 `move_base` -> 启动 `aruco_target.py` + `vision_follow.py` -> 验收最终停车误差。

## 5. 和纯 Python 模块的区别（别混）

目录 `m1_slam_sim`、`m2_waypoint_control`、`m3_path_planning`、`m4_swarm` 是**纯 Python 数值练习**，不接 ROS，产物在各自 `output/`：

- `m1_slam_sim`：手写 2D 栅格 SLAM（log-odds + 扫描匹配），用于理解原理；
- `m2`：LOS + PID 航点控制；`m3`：洋流 A* 路径规划；`m4`：领航-跟随编队。
- ROS1 主线用的是 gmapping / map_server / AMCL / move_base，和手写 m1 不是同一个实现，数字不能混用。

---

# 第二部分：vision_lab 视觉学习

## 一句话

在 ROS1 小车上补“眼睛”：从相机标定开始，先做红靶标定位和视觉伺服，再做 YOLO 模型 CPU 部署，最后用 ArUco + PnP 做精确 3D 位姿并接回控制闭环。

## 1. 公共前提：仿真相机

- 话题：`/camera/rgb/image_raw`（约 29~30 Hz）、`/camera/rgb/camera_info`。
- 分辨率 640×480，水平视场约 1.0856 rad。
- 内参来自 `camera_info`：**fx=fy=530.47, cx=320.5, cy=240.5, D=0**。
- 需要 `robot_state_publisher` 发布 `base_link -> camera_rgb_optical_frame` 的 TF；`vision_sim.launch` 已带 `turtlebot3_remote.launch`。
- **两套内参不能混用**：笔记本相机一套（fx≈635.38/636.10 等），Gazebo 仿真相机另一套（fx=fy≈530.47，D=0）。

## 2. 第 1 步：笔记本摄像头内参标定

- 工具：`calibrate_camera.py` + `assets/chessboard_9x6_25mm.png`（9×6 内角点，格 25 mm）。
- 输入：手机/打印棋盘格，不同位置角度采 16 帧；剔除异常帧后保留 12 帧。
- 方法：`cv2.calibrateCamera` 优化内参和畸变，最小化重投影误差。
- 输出：`output/camera_params.yaml`、`output/calibration_report.txt`。
- 数字：**RMS 0.1218 px**；K：fx=635.38、fy=636.10、cx=312.68、cy=236.87（仅适用笔记本 640×480）。
- 口径：这套内参只对应笔记本相机 640×480，不能套到 Gazebo 仿真相机。

## 3. 第 2 步：红靶标检测 + 地面投影

- 节点：`vision_target.py`，subscribe 相机图像和 `camera_info`，发布：
  - `/vision/target_ground`（`geometry_msgs/PointStamped`，`base_footprint` 系）
  - `/vision/debug_image`（画框 + 坐标）
- 方法：
  1. 图像转 HSV，红色两段阈值（H 0~10 和 170~179，S≥100，V≥50）；
  2. 轻度腐蚀 1 次 + 闭运算，取最大轮廓；
  3. `approxPolyDP` 取 4 角点，失败退化为 `minAreaRect`；
  4. 每角点按内参反投影：`d_cam = ((u-cx)/fx, (v-cy)/fy, 1)`；
  5. 用 TF 从相机系转到 `base_footprint`，和地面平面 `z=ground_z` 求交；
  6. 4 个地面交点取平均作为靶标中心。
- 输出：目标在 `base_footprint` 下的 `(x,y,z)`。
- 实测（`output/target_error_report.txt`，靶标 0.3×0.3 m，约 1.2 m 远，静态 30 帧，`ground_z=0.01`）：
  - mean **4.66 cm**、std 0.35 cm、max 5.95 cm；
  - 前向偏置 +4.52 cm，侧向 +1.11 cm。
- 关键坑：
  - 单目本身没有深度，靠“靶标在地面上”的先验；
  - 靶标厚 0.01 m，`ground_z` 要传 0.01；不传（按 0 算）误差 **16.69 cm**；
  - 掠射视角下 1 px 垂直误差约相当于 2.6 cm 距离误差；
  - HSV 不是通用检测器，只认红靶标。

## 4. 第 3 步：视觉伺服闭环

- 节点：`vision_follow.py`，订阅 `/vision/target_ground`，发布 `/cmd_vel`，默认 20 Hz。
- 控制律（`vision_follow.py` 顶部有完整参数）：
  - `dist = hypot(x,y)`，`bearing = atan2(y,x)`；
  - `|bearing| > 0.15 rad` 或 `x < 0.15`：先原地转向（线速度 0，角速度 `1.0 * bearing`，限幅 0.6）；
  - 否则：线速度 `0.4 * (dist - standoff)`，限幅 [-0.08, 0.15]；角速度 `1.0 * bearing`；
  - `|dist - 0.8| < 0.03 m` 且 `|bearing| < 0.08 rad` 持续 1 s 判收敛，发零速；
  - 目标丢失超过 1 s 自动停车；
  - `_stop_on_converge:=true` 时收敛后打印 `CONVERGED/STOP` 并退出。
- 实测（`output/visual_servo_report.txt`，standoff=0.8 m，单次实测）：

| 靶标世界坐标 | 实际停车距离 | 距离误差 | 方位残差 | 收敛仿真时间 |
|---|---|---|---|---|
| (-0.8, -0.3) | 0.8070 m | +0.70 cm | -1.52° | 8.05 s |
| (-0.7, -0.1) | 0.8113 m | +1.13 cm | -1.37° | 9.60 s |

- 坑：ROS 私有参数会残留（上次传过 `_stop_on_converge:=true`，下次不带也还是 true），换模式显式传参或 `rosparam delete /vision_follow`。

## 5. 第 4 步：YOLO11n ONNX CPU 检测与 ROS 节点

### 离线脚本 `yolo_detect.py`

- 模型：`models/yolo11n_op19.onnx`。
  - 来源 ultralytics v8.3.0 的 `yolo11n.onnx`，原始 IR 10 / opset 22；
  - 本机 `onnxruntime==1.16.3` 最高支持 IR 9 / opset 19，所以改元数据存成 op19 版，ONNX checker 通过、ORT 可加载；
  - 真实精度/与 PyTorch 对拍尚未做。
- 模型 IO：输入 `[1,3,640,640]`（letterbox + /255 + CHW），输出 `[1,84,N]`（4 个框参数 + 80 类分数，没有 objectness 分支）。
- 后处理：置信度阈值 0.35，按类别 NMS（IoU 0.45），坐标映射回原图。
- 输出：`output/yolo_result.jpg`；摄像头模式另存 `output/yolo_input.jpg`。
- 实测（`output/yolo_cpu_report.txt`）：
  - 口径 A 纯推理（随机输入，20 次）：mean **20.5 ms**，约 48.8 FPS；
  - 口径 B 笔记本摄像头单帧端到端（10 次）：mean **28.5 ms**，约 35 FPS；pre 3.5 / infer 23.6 / post 1.4 ms；
  - 示例检出：`person 0.909`、右边缘误检 `toilet 0.615`；
  - **COCO 预训练模型不认识红色靶标**（实测把红块判成 `airplane 0.44`）；未测 mAP。

### ROS 节点 `yolo_ros.py`

- 订阅：`~image_topic`，默认 `/camera/rgb/image_raw`。
- 发布：
  - `/vision/yolo_detections`（`std_msgs/String` JSON：`stamp/frame_id/width/height/detections[{class,conf,box}]`）
  - `/vision/yolo_debug_image`（画框调试图；`_publish_debug:=false` 可关）
- 私有参数：`_conf`、`_iou`、`_model`、`_publish_debug`、`_image_topic`、`_detection_topic`、`_debug_topic`、`_log_interval`。
- 实测（`output/yolo_ros_report.txt`）：
  - Gazebo 相机 28.6 Hz -> 检测输出 **28.8 Hz**、调试图 27.7 Hz，单帧平均 **32.4 ms**（pre 5.9 / infer 24.5 / post 2.0 ms）；
  - `xzy_lab` 场景没有 COCO 物体，`detections=[]` 属正常；
  - 无 Gazebo 重放验证（`image_publisher` 默认 10 Hz 发 `output/yolo_input.jpg`）：收到 `person 0.9093`、`toilet 0.6251`，单帧约 34~35 ms。

## 6. 第 5 步：ArUco + PnP 位姿

- 标记：`DICT_4X4_50`，id=0，生成图 `assets/aruco_4x4_50_id0.png`。
- **`--marker-size` 是黑色方块实际边长，不是含白边的整图宽**（整图 280 px、黑块 200 px）。
- 脚本：
  - 笔记本离线：`aruco_pnp.py`，读 `output/camera_params.yaml`，调用 `estimatePoseSingleMarkers`，输出 `t_cam`（相机光学系：右 x / 下 y / 前 z）和 `rvec`。
    - 保存帧 `t_cam=(+0.0117,+0.0963,+0.6095) m`，深度 z=**0.6095 m**；
    - 若实际距离 0.60 m，深度误差约 **+0.95 cm**（单帧，不是统计口径）；
    - 更早 55/60 cm 两次记录与 PnP 深度一正一负不一致，已作废，以复测保存帧为准。
  - Gazebo 节点：`aruco_target.py`，订阅 `/camera/rgb/image_raw` + `/camera/rgb/camera_info`，PnP 后用 TF 转到 `base_footprint`，发同一个 `/vision/target_ground`（还可发 `/vision/aruco_debug_image`），所以能直接复用 `vision_follow.py`。
- Gazebo 模型 `gazebo_models/aruco_board`：
  - 整板 0.28 m（含白边），**黑色方块边长 0.20 m**；
  - spawn 在 (-0.8,-0.3,0.15)、yaw=0.165 rad。
- 实测（`output/aruco_gazebo_report.txt`、`output/aruco_error_report.txt`）：
  - Gazebo 静态 30 帧：真值 (-0.800,-0.300)，估计均值 (-0.8031,-0.2977)，mean **0.39 cm**、std 0.00、max 0.40 cm、bias dx=-0.31 / dy=+0.23 cm（口径：odom 平面 xy）；
  - 接 `vision_follow.py` 闭环：收敛仿真时间 **7.95 s**，实际停车距离 **0.8292 m**（相对 0.8 误差 **+2.92 cm**），方位残差 **-1.88°**（单次实测）；
  - 相比红靶标：PnP 直接给 3D 位姿，**不再依赖 `ground_z` 地面假设**。
- 坑：
  - 标记尺寸给错，深度会按比例错；
  - `rvec` 接近 ±2.2 不是错：标记坐标系 z 轴朝外，正对镜头时法向约 `(0,0,-1)`；
  - 单标记 PnP 有姿态二义性，当前只测了单标记、单场景，没有多距离/多角度系统评估。

## 7. 视觉部分当前边界

- 没有海康工业相机；用笔记本相机 + Gazebo 仿真相机替代。
- YOLO 是 COCO 预训练模型，**没有自己训练、没有测 mAP**，只证明能在 CPU 部署并实时出结果。
- ArUco 只验证了单个标记的静态定位和一次闭环；没有做多标记、多角度统计。
- 建图导航和视觉目前是两套独立 launch，共用世界/机器人/TF/`/cmd_vel`，但**尚未做联合演示**。
- ROS2/Nav2 尚未迁移。

## 8. 视觉复现命令速查

```bash
cd ~/xzy-project/vision_lab

# 标定复算（不用摄像头）
python3 calibrate_camera.py --captures output/captures/corners.npz

# YOLO 离线单帧
python3 yolo_detect.py --source output/yolo_input.jpg

# ArUco 笔记本单帧
python3 aruco_pnp.py --source output/aruco_input.jpg --marker-size 0.105

# 红靶标 + 视觉伺服
roslaunch ~/xzy-project/vision_lab/launch/vision_sim.launch gui:=false
python3 ~/xzy-project/vision_lab/vision_target.py _ground_z:=0.01
python3 ~/xzy-project/vision_lab/vision_follow.py _stop_on_converge:=true _standoff:=0.8

# ArUco + Gazebo
export GAZEBO_MODEL_PATH=$HOME/xzy-project/vision_lab/gazebo_models:$GAZEBO_MODEL_PATH
roslaunch ~/xzy-project/vision_lab/launch/aruco_sim.launch gui:=false
python3 ~/xzy-project/vision_lab/aruco_target.py _marker_size:=0.20
python3 ~/xzy-project/vision_lab/eval_target_error.py \
  --gt-x -0.8 --gt-y -0.3 --samples 30 --timeout 20 \
  --report ~/xzy-project/vision_lab/output/aruco_error_report.txt
python3 ~/xzy-project/vision_lab/vision_follow.py _stop_on_converge:=true _standoff:=0.8

# YOLO ROS 节点无 Gazebo 重放验证
roscore
rosrun image_publisher image_publisher ~/xzy-project/vision_lab/output/yolo_input.jpg __name:=img_pub
python3 ~/xzy-project/vision_lab/yolo_ros.py _image_topic:=/img_pub/image_raw
rostopic echo -n1 /vision/yolo_detections
```

---

## 相关文件

- 建图导航：
  - `launch/simulation_world.launch`、`launch/mapping.launch`、`launch/navigation.launch`、`launch/save_map.launch`
  - `worlds/xzy_lab.world`、`maps/xzy_lab.*`、`maps/lab_{A..E}_*`
  - `scripts/drive_lab.py`、`scripts/map_quality.py`、`scripts/nav_goal_test.py`、`scripts/gmapping_param_sweep.sh`
  - `docs/gmapping_param_sweep.md`、`docs/ros_test_checklist.md`、`blog/01_gazebo_slam_navigation.md`
- 视觉：
  - `vision_lab/README.md`、`vision_lab/COMMANDS.md`
  - `vision_lab/output/*report.txt`
  - `vision_lab/aruco_pnp.py`、`aruco_target.py`、`yolo_detect.py`、`yolo_ros.py`
  - `vision_lab/vision_target.py`、`vision_follow.py`、`eval_target_error.py`
